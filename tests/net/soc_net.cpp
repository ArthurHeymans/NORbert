// Runs soc_net_top with its RMII pins on a TAP device.
//
// usage: soc_net TAP FAULT_PERCENT +firmware=FILE +webui=FILE [+card=FILE]
//
// FAULT_PERCENT of the frames in each direction are lost, as many are sent
// twice, and as many are overtaken by the next one. Unless it is 0, the board
// gets every TCP connection request twice.
//
// CLK_HZ and UART_DIVISOR are those of soc_net_top. The simulation does not run
// faster than CLK_HZ, so the firmware's timers match those of the programs it
// talks to.

#include "Vsoc_net_top.h"
#include "verilated.h"
#include <chrono>
#include <csignal>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <linux/if_tun.h>
#include <net/if.h>
#include <random>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <vector>

using Frame = std::vector<uint8_t>;

static volatile sig_atomic_t stopped = 0;

static uint32_t crc32(const uint8_t *data, size_t size) {
    uint32_t crc = ~0u;
    for (size_t i = 0; i < size; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) crc = crc >> 1 ^ (crc & 1 ? 0xedb88320 : 0);
    }
    return ~crc;
}

[[noreturn]] static void fail(const char *what) {
    perror(what);
    exit(1);
}

class Tap {
    int fd;

public:
    explicit Tap(const char *name) : fd(open("/dev/net/tun", O_RDWR | O_NONBLOCK)) {
        if (fd < 0) fail("/dev/net/tun");
        ifreq request{};
        request.ifr_flags = IFF_TAP | IFF_NO_PI;
        strncpy(request.ifr_name, name, IFNAMSIZ - 1);
        if (ioctl(fd, TUNSETIFF, &request) < 0) fail(name);
    }
    bool receive(Frame &frame) {
        frame.resize(2048);
        ssize_t size = read(fd, frame.data(), frame.size());
        frame.resize(size > 0 ? size : 0);
        return size > 0;
    }
    void send(const Frame &frame) {
        // A full queue loses frames, like any other switch.
        if (write(fd, frame.data(), frame.size()) < 0 && errno != EAGAIN) fail("write to TAP");
    }
};

// A direction of the cable.
class Wire {
    std::mt19937 random;
    unsigned percent;
    Frame held;
    bool hit() { return random() % 100 < percent; }

public:
    std::deque<Frame> out;
    Wire(unsigned seed, unsigned percent) : random(seed), percent(percent) {}
    void put(Frame frame) {
        bool tcp_syn = frame.size() >= 54 && frame[12] == 8 && frame[13] == 0 && frame[23] == 6 && (frame[47] & 0x12) == 2;
        if (percent && tcp_syn) { out.insert(out.end(), 2, frame); return; }
        if (hit()) return;
        if (hit()) out.push_back(frame);
        if (held.empty() && hit()) { held = std::move(frame); return; }
        out.push_back(std::move(frame));
        if (!held.empty()) { out.push_back(std::move(held)); held.clear(); }
    }
};

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s TAP FAULT_PERCENT +firmware=FILE +webui=FILE [+card=FILE]\n", argv[0]); return 2; }
    setvbuf(stdout, nullptr, _IOLBF, 0);
    signal(SIGTERM, [](int) { stopped = 1; });
    Verilated::commandArgs(argc, argv);
    Vsoc_net_top top;
    Tap tap(argv[1]);
    unsigned percent = atoi(argv[2]);
    Wire to_board(1, percent), to_host(2, percent);

    // One step is half a period of the reference clock, one period of clk.
    Frame sending, receiving;
    size_t dibit = 0, gap = 0, received = 0;
    uint8_t octet = 0;
    bool was_sending = false, preamble = true;
    unsigned bad_crc = 0;
    unsigned uart_count = 0, uart_bit = 0, uart_byte = 0;
    top.reset = 1;
    top.eth_ref_clk = 0;

    const double hz = CLK_HZ;
    const auto begun = std::chrono::steady_clock::now();
    auto start = begun;
    uint64_t step = 0;
    for (; !stopped && !Verilated::gotFinish(); step++) {
        if (step == 64) top.reset = 0;
        if (step % 1024 == 0) {
            Frame frame;
            while (to_board.out.size() < 64 && tap.receive(frame)) to_board.put(std::move(frame));
            while (!to_host.out.empty()) { tap.send(to_host.out.front()); to_host.out.pop_front(); }
            auto due = start + std::chrono::duration<double>(step / hz);
            auto now = std::chrono::steady_clock::now();
            if (due > now) std::this_thread::sleep_until(due);
            else if (now - due > std::chrono::milliseconds(100))   // Too slow: do not catch up later
                start += std::chrono::duration_cast<std::chrono::steady_clock::duration>(now - due);
        }

        top.clk = 1;
        top.eval();
        top.clk = 0;
        top.eth_ref_clk = !top.eth_ref_clk;
        if (!top.eth_ref_clk) {
            // The PHY changes its outputs away from the rising edge.
            if (sending.empty() && gap == 0 && !to_board.out.empty()) {
                Frame &frame = to_board.out.front();
                if (frame.size() < 60) frame.resize(60);
                uint32_t crc = crc32(frame.data(), frame.size());
                sending.assign(7, 0x55);
                sending.push_back(0xd5);
                sending.insert(sending.end(), frame.begin(), frame.end());
                for (int i = 0; i < 4; i++) sending.push_back(crc >> 8 * i);
                to_board.out.pop_front();
                dibit = 0;
            }
            top.eth_crs_dv = !sending.empty();
            top.eth_rxd = sending.empty() ? 0 : sending[dibit / 4] >> dibit % 4 * 2 & 3;
            if (!sending.empty() && ++dibit == sending.size() * 4) { sending.clear(); gap = 48; }
            else if (gap) gap--;
        }
        top.eval();
        if (top.eth_ref_clk) {
            if (top.eth_tx_en) {
                octet = octet >> 2 | top.eth_txd << 6;
                if (!was_sending) { preamble = true; receiving.clear(); received = 0; }
                if (preamble) preamble = octet != 0xd5;
                else if (++received % 4 == 0) receiving.push_back(octet);
            } else if (was_sending) {
                size_t size = receiving.size();
                uint32_t sent;
                if (size < 64 || (memcpy(&sent, &receiving[size - 4], 4), sent != crc32(receiving.data(), size - 4))) {
                    printf("FAIL: the board sent a bad frame of %zu bytes\n", size);
                    bad_crc++;
                } else {
                    receiving.resize(size - 4);
                    to_host.put(receiving);
                }
            }
            was_sending = top.eth_tx_en;
        }

        // Console: 8N1, sampled in the middle of each bit
        if (uart_count == 0) {
            if (!top.uart_tx && !top.reset) { uart_count = UART_DIVISOR * 3 / 2; uart_bit = 0; }
        } else if (--uart_count == 0) {
            if (uart_bit < 8) {
                uart_byte = uart_byte >> 1 | top.uart_tx << 7;
                uart_bit++;
                uart_count = UART_DIVISOR;
            } else if (uart_byte != '\r') putchar(uart_byte);
        }
    }
    auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count();
    printf("%.1f million clocks, %.1f per second\n", step / 1e6, step / 1e6 / seconds);
    top.final();
    return bad_crc != 0;
}
