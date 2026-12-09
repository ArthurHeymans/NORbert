#include "Vwrapper.h"
#include "verilated.h"
#include <algorithm>
#include <arpa/inet.h>
#include <cstdint>
#include <iostream>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

// Byte-level stdin protocol; stdout contains exactly one hex response per line.
// Optionally also a remote bitbang pin server (see README.md) on TCP.
// No command recognition or protection logic lives here: those belong to RTL.
class Bridge {
    Vwrapper dut;
    std::vector<uint8_t> memory = std::vector<uint8_t>(64 * 1024 * 1024, 0xff);
    std::vector<uint8_t> host_output;
    bool prev_read = false, prev_post = false, prev_pair = false, fill_b = false;
    unsigned busy_ticks = 0;
    // IO0-IO3 lanes the host drives and their levels.
    uint8_t host_oe = 1, host_val = 0;
    uint32_t contention = 0, faults = 0;
    // SCK rising edges since CS# fell, for fault reports.
    unsigned clocks = 0;

    // Each line carries the host's level, else the flash's, else its pull-up.
    void lines() {
        const uint8_t flash = dut.io_oe & ~host_oe;
        dut.io_in = ((host_val & host_oe) | (dut.io_out & flash) | ~(host_oe | dut.io_oe)) & 15;
    }
    void check() {
        const uint8_t both = host_oe & dut.io_oe & 15;
        if (both && !contention++)
            std::cerr << "bridge: host and flash both drive IO mask " << int(both)
                      << " after " << clocks << " clocks, SCK " << int(dut.sck) << '\n';
    }

    uint64_t load(size_t addr) const {
        uint64_t value = 0;
        for (unsigned i = 0; i < 8; ++i) value |= uint64_t(memory.at(addr + i)) << (8 * i);
        return value;
    }
    void fill(uint32_t burst) {
        const uint64_t data = load(size_t(burst) * 8);
        if (fill_b) { dut.ram_b = data; dut.valid_b = 1; dut.beats_b = 0xf; }
        else { dut.ram_a = data; dut.valid_a = 1; dut.beats_a = 0xf; }
        fill_b = !fill_b;
    }
    void prefetch() {
        if (dut.cs) {
            prev_read = dut.ram_read;
            prev_post = dut.ram_post_toggle;
            prev_pair = dut.ram_pair;
            fill_b = false;
            dut.valid_a = dut.valid_b = 0;
            dut.beats_a = dut.beats_b = 0;
        } else {
            // A post-toggle edge may accompany a read rising edge: one fill only.
            if (dut.ram_read && (!prev_read || dut.ram_post_toggle != prev_post))
                fill(dut.ram_addr);
            // The controller fetches the pair burst right behind the first.
            if (dut.ram_pair && !prev_pair) fill(dut.ram_addr2);
            prev_read = dut.ram_read;
            prev_post = dut.ram_post_toggle;
            prev_pair = dut.ram_pair;
        }
        dut.eval();
    }
public:
    Bridge() {
        dut.cs = 1;
        lines();
        dut.reset = 1;
        ticks(16);
        dut.reset = 0;
        ticks(512); // Page-buffer initialization must finish before START.
        host_output.clear();
    }
    void ticks(unsigned count) {
        for (unsigned i = 0; i < count; ++i) {
            lines();
            dut.clk = 0;
            dut.access_accept = 0;
            dut.cmd_busy = busy_ticks != 0;
            dut.read_busy = busy_ticks != 0;
            dut.eval();
            if (!busy_ticks && dut.access_cmd) {
                const size_t addr = size_t(dut.access_addr >> 2) * 8;
                if (dut.access_cmd == 1) dut.read_data = load(addr);
                if (dut.access_cmd == 2)
                    for (unsigned b = 0; b < 8; ++b) memory.at(addr + b) = dut.write_data >> (8 * b);
                dut.access_accept = 1;
                // Deliberate read latency lets spi_program capture all 8 page bytes.
                busy_ticks = 12;
            } else if (busy_ticks) --busy_ticks;
            dut.eval();
            dut.clk = 1;
            dut.eval();
            if (dut.host_tx_strobe) host_output.push_back(dut.host_tx_data);
            prefetch();
        }
    }
    std::vector<uint8_t> host(const std::vector<uint8_t>& data) {
        host_output.clear();
        for (uint8_t b : data) {
            dut.host_data = b; dut.host_strobe = 1; ticks(1);
            dut.host_strobe = 0; ticks(15);
        }
        ticks(128);
        if (!data.empty() && (data[0] == 0x35 || data[0] == 0x34)) {
            // Control ACKs can wait for accepted array work or page scrub.
            unsigned waited = 0;
            while (host_output.empty() && waited++ < 2000000) ticks(1);
            if (host_output.empty()) throw std::runtime_error("control ACK timeout");
        }
        return host_output;
    }
    // Plain SPI over the pin path, so byte requests get the same bus checks
    // as pin clients; any fault fails the request.
    std::vector<uint8_t> spi(const std::vector<uint8_t>& data, bool finish = true) {
        const uint32_t seen = contention + faults;
        // Byte requests own the bus as plain SPI; a pin client re-declares
        // its lanes only on a change, so do not interleave the two.
        drive(1);
        std::vector<uint8_t> output;
        for (uint8_t b : data) {
            uint8_t r = 0;
            for (int bit = 7; bit >= 0; --bit) {
                const uint8_t io0 = uint8_t(((b >> bit) & 1) << 2);
                pins(io0);
                pins(io0 | 1);
                r = uint8_t((r << 1) | ((sample() >> 1) & 1));
            }
            output.push_back(r);
        }
        fail_on_faults(seen);
        if (finish) release();
        return output;
    }
    void release() {
        const uint32_t seen = contention + faults;
        pins(2);
        fail_on_faults(seen);
    }
    void fail_on_faults(uint32_t seen) const {
        if (contention + faults != seen) throw std::runtime_error("bus fault in SPI request");
    }
    // Remote bitbang pin byte: bit 0 SCK, bit 1 CS#, bits 2-5 IO0-IO3.
    void pins(uint8_t value) {
        const bool cs = value & 2, cs_edge = cs != bool(dut.cs);
        if (!cs && !dut.running) throw std::runtime_error("SPI transfer while STOPPED");
        host_val = (value >> 2) & 15;
        if (cs_edge) clocks = 0;
        else if ((value & 1) && !dut.sck) ++clocks;
        dut.cs = cs; dut.sck = value & 1;
        lines(); dut.eval(); prefetch();
        ticks(cs_edge ? 32 : 12);
        check();
        if (cs_edge && cs && dut.io_oe && !faults++)
            std::cerr << "bridge: flash still drives IO after CS high\n";
    }
    void drive(uint8_t lanes) {
        host_oe = lanes & 15;
        lines(); dut.eval();
        check();
    }
    uint8_t sample() {
        lines();
        return dut.io_in & 15;
    }
    // Contention and post-CS drive events since the last call.
    std::vector<uint8_t> errors() {
        std::vector<uint8_t> out;
        for (uint32_t v : {contention, faults})
            for (int s = 24; s >= 0; s -= 8) out.push_back(uint8_t(v >> s));
        contention = faults = 0;
        return out;
    }
    void delay(uint64_t us) {
        // Simulation time is not analog flash time. Always provide at least 512
        // controller ticks; cap huge flash delays, relying on real WIP polling.
        ticks(unsigned(std::min<uint64_t>(std::max<uint64_t>(us * 120, 512), 200000)));
    }
    void seed(size_t address, const std::vector<uint8_t>& bytes) {
        if (address > memory.size() || bytes.size() > memory.size() - address)
            throw std::runtime_error("seed outside 64MiB memory");
        std::copy(bytes.begin(), bytes.end(), memory.begin() + address);
    }
    std::vector<uint8_t> inspect(size_t address, size_t length) const {
        if (address > memory.size() || length > memory.size() - address)
            throw std::runtime_error("inspection outside 64MiB memory");
        return {memory.begin() + address, memory.begin() + address + length};
    }
};
static std::vector<uint8_t> unhex(const std::string& text) {
    if (text.size() % 2) throw std::runtime_error("odd hex length");
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i < text.size(); i += 2) {
        const auto pair = text.substr(i, 2);
        if (pair.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
            throw std::runtime_error("invalid hex");
        bytes.push_back(std::stoul(pair, nullptr, 16));
    }
    return bytes;
}
static void printhex(const std::vector<uint8_t>& bytes) {
    static const char* digits = "0123456789abcdef";
    for (uint8_t b : bytes) std::cout << digits[b >> 4] << digits[b & 15];
    std::cout << '\n' << std::flush;
}
// One remote bitbang client at a time; flash state persists across clients.
class PinServer {
    Bridge& bridge;
    int listener = -1, client = -1;
    unsigned delay_bytes = 0;
    uint32_t delay_us = 0;
public:
    explicit PinServer(Bridge& b) : bridge(b) {}
    uint16_t listen() {
        if (listener >= 0) throw std::runtime_error("pin server already listening");
        listener = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t len = sizeof addr;
        if (listener < 0 || bind(listener, (sockaddr*)&addr, len) || ::listen(listener, 1) ||
            getsockname(listener, (sockaddr*)&addr, &len))
            throw std::runtime_error("pin server socket");
        return ntohs(addr.sin_port);
    }
    // Fills the poll set; returns the client's index or -1.
    int arm(std::vector<pollfd>& fds) const {
        if (client >= 0) { fds.push_back({client, POLLIN, 0}); return int(fds.size()) - 1; }
        if (listener >= 0) fds.push_back({listener, POLLIN, 0});
        return -1;
    }
    void accept_client() {
        client = accept(listener, nullptr, nullptr);
        const int one = 1;
        if (client < 0 || setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one))
            throw std::runtime_error("pin server accept");
    }
    void serve() {
        uint8_t buf[4096];
        const ssize_t n = read(client, buf, sizeof buf);
        if (n <= 0) {
            // A vanished client must not leave the flash selected.
            close(client); client = -1; delay_bytes = 0;
            bridge.pins(2); bridge.drive(1);
            return;
        }
        std::vector<uint8_t> reply;
        for (ssize_t i = 0; i < n; ++i) {
            const uint8_t b = buf[i];
            if (delay_bytes) {
                delay_us |= uint32_t(b) << (8 * (4 - delay_bytes));
                if (!--delay_bytes) bridge.delay(delay_us);
            } else if (b < 0x40) bridge.pins(b);
            else if (b < 0x50) bridge.drive(b & 15);
            else if (b == 0x50) reply.push_back(bridge.sample());
            else if (b == 0x51) { delay_bytes = 4; delay_us = 0; }
            else throw std::runtime_error("unknown pin command");
        }
        if (!reply.empty() && write(client, reply.data(), reply.size()) != ssize_t(reply.size()))
            throw std::runtime_error("pin server write");
    }
};
// One stdin request; prints exactly one hex response line.
static void control(Bridge& bridge, PinServer& server, const std::string& line) {
    std::istringstream in(line);
    char command; std::string hex; uint64_t value, length;
    in >> command;
    switch (command) {
    case 'H': in >> hex; printhex(bridge.host(unhex(hex))); break;
    case 'S': in >> hex; printhex(bridge.spi(unhex(hex))); break;
    case 'B': in >> hex; printhex(bridge.spi(unhex(hex), false)); break;
    case 'C': bridge.release(); printhex({}); break;
    case 'D': if (!(in >> value)) throw std::runtime_error("missing delay"); bridge.delay(value); printhex({}); break;
    case 'M': if (!(in >> value >> hex)) throw std::runtime_error("missing seed"); bridge.seed(value, unhex(hex)); printhex({}); break;
    case 'R': if (!(in >> value >> length)) throw std::runtime_error("missing range"); printhex(bridge.inspect(value, length)); break;
    case 'L': { const uint16_t port = server.listen(); printhex({uint8_t(port >> 8), uint8_t(port)}); break; }
    case 'E': printhex(bridge.errors()); break;
    default: throw std::runtime_error("unknown bridge command");
    }
}
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    try {
        Bridge bridge;
        PinServer server(bridge);
        std::string pending;
        for (;;) {
            std::vector<pollfd> fds{{0, POLLIN, 0}};
            const int client = server.arm(fds);
            if (poll(fds.data(), fds.size(), -1) < 0) throw std::runtime_error("poll");
            // Pin traffic first: a control line written after a client finished
            // must see everything that client sent.
            if (fds.size() > 1 && fds[1].revents) {
                if (client >= 0) server.serve(); else server.accept_client();
                continue;
            }
            char chunk[4096];
            const ssize_t n = read(0, chunk, sizeof chunk);
            if (n <= 0) break;
            pending.append(chunk, size_t(n));
            for (size_t end; (end = pending.find('\n')) != std::string::npos; pending.erase(0, end + 1))
                control(bridge, server, pending.substr(0, end));
        }
    } catch (const std::exception& e) { std::cerr << "bridge: " << e.what() << '\n'; return 1; }
}
