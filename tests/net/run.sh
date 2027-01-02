#!/usr/bin/env bash
# The Tang Primer 20K's firmware on the simulated SoC, on a virtual network with
# a real DHCP server, ping, curl, a WebSocket client and spi-flash-tool. Once on
# a good network, and once on one that loses, repeats and reorders frames.
#
# Needs no root: the network lives in its own user and network namespace.
set -euo pipefail

if [[ ${1-} != inside ]]; then
    cd "$(dirname "$0")/../.."
    work=$(mktemp -d)
    trap 'rm -rf "$work"' EXIT

    clk_hz=4000000 uart_divisor=16
    verilator --cc --exe --build -O3 -j 4 --Mdir "$work/sim" -o soc_net --top-module soc_net_top \
        "-GCLK_HZ=$clk_hz" "-GUART_DIVISOR=$uart_divisor" \
        -CFLAGS "-O2 -std=c++20 -DCLK_HZ=$clk_hz -DUART_DIVISOR=$uart_divisor" \
        -Isrc -Wno-CASEINCOMPLETE -Wno-PINMISSING -Wno-TIMESCALEMOD \
        src/{rv32_cpu,spi_xip_icache,rmii_nic,eth_p9_bridge,tf_spi,soc_top,uart,fifo,util}.v \
        src/{glue,host_bus,host_regs,toctou,spi_program,dram_arb}.v \
        tests/soc_models.sv tests/net/soc_net_top.sv "$PWD/tests/net/soc_net.cpp" >"$work/build.log" 2>&1 ||
        { cat "$work/build.log"; exit 1; }
    # Not optimized: the chip database alone takes minutes otherwise.
    cargo build --locked --manifest-path tool/Cargo.toml --target-dir "${CARGO_TARGET_DIR:-tool/target}"
    cp "${CARGO_TARGET_DIR:-tool/target}/debug/spi-flash-tool" "$work/"

    # Something to serve: the page itself, and a file that takes many segments.
    mkdir "$work/site"
    cp web/index.html web/style.css "$work/site/"
    head -c 200000 /dev/urandom >"$work/site/large.bin"
    python3 web/pack.py "$work/site" "$work/webui.nrbw"
    cp fw/target/norbert20k-fw.bin "$work/"

    # A TF card with what to emulate at power-on, and another image to save on it.
    for image in first second; do head -c 50000 /dev/urandom >"$work/$image"; done
    "$work/spi-flash-tool" boot pack --chip W25X05 --image "$work/first" --output "$work/BOOT.NRB"
    truncate -s 32M "$work/card"
    echo 'start=63, type=06' | sfdisk --quiet "$work/card"
    mkfs.fat -F 16 -s 8 --offset 63 "$work/card" 32736 >/dev/null
    mcopy -i "$work/card@@32256" "$work/BOOT.NRB" ::

    unshare --user --map-root-user --net --pid --fork --kill-child "$0" inside "$work"
    exit
fi

work=$2
host=192.168.7.1 board=192.168.7.50
fail() {
    echo "FAIL: $*"
    echo "--- board console"
    tail -n 40 "$work/console"
    echo "--- DHCP server"
    tail -n 10 "$work/dhcp.log"
    exit 1
}
step() { printf '%-5s %s\n' "$(($(date +%s) - began))s" "$*"; }
began=$(date +%s)

ip link set lo up
ip tuntap add sim0 mode tap
ip address add "$host/24" dev sim0
ip link set sim0 up
# --no-daemon also keeps it from changing its user, which needs real root.
dnsmasq --no-daemon --conf-file=/dev/null --port=0 --no-ping --interface=sim0 --bind-interfaces \
    --dhcp-range="$board,$board,1h" --dhcp-leasefile="$work/leases" >"$work/dhcp.log" 2>&1 &

board_up() { # FAULT_PERCENT
    : >"$work/leases"
    : >"$work/console" # Not that of the board before, in the loop below
    "$work/sim/soc_net" sim0 "$1" "+firmware=$work/norbert20k-fw.bin" "+webui=$work/webui.nrbw" "+card=$work/card" >>"$work/console" 2>&1 &
    sim=$!
    for _ in {1..120}; do
        grep -qF "BOUND IP = $board" "$work/console" && return
        kill -0 $sim || fail "the simulation ended"
        sleep 0.5
    done
    fail "no address by DHCP"
}
board_down() {
    kill $sim || fail "the simulation ended"
    wait $sim || fail "the simulation ended with status $?"
}
tool() { timeout 120 "$work/spi-flash-tool" --eth "$board" "$@" >"$work/tool.log" 2>&1 || { cat "$work/tool.log"; fail "spi-flash-tool $*"; }; }
served() { # FILE: what the board serves is what was packed
    rm -f "$work/got"
    timeout 120 curl -sSf --compressed "http://$board/$1" -o "$work/got" || fail "curl $1"
    cmp "$work/site/$1" "$work/got" || fail "$1 differs"
}
emulates() { # IMAGE: what came from the card is there, and running
    for _ in {1..120}; do
        tool boot status
        grep -q "busy" "$work/tool.log" || break
        sleep 0.5
    done
    grep -q "^done" "$work/tool.log" || { cat "$work/tool.log"; fail "the TF card"; }
    tool status
    grep -q "running" "$work/tool.log" || fail "not running"
    rm -f "$work/back"
    tool dump "$work/back" --address 0 --length 65536
    { cat "$work/$1"; head -c $((65536 - 50000)) /dev/zero | tr '\0' '\377'; } | cmp - "$work/back" || fail "not the $1 image"
}
memory() { # BYTES: written and read back
    head -c "$1" /dev/urandom >"$work/image"
    tool stop
    tool load "$work/image" --address 0x12340
    rm -f "$work/back"
    tool stop
    tool dump "$work/back" --address 0x12340 --length "$1"
    cmp "$work/image" "$work/back" || fail "memory differs"
}

echo "== good network"
board_up 0
step "address by DHCP"
# The board has to ask who the sender of the first one is, and smoltcp drops its answer.
for _ in {1..10}; do ping -q -c 1 -W 2 "$board" >/dev/null && break; done
# One at a time: ping waits for only two round trips once it has had an answer.
for _ in {1..5}; do ping -q -c 1 -W 15 "$board" >/dev/null || fail "ping"; done
step "ping"
tool version
grep -q "Protocol version: 11" "$work/tool.log" || fail "version"
emulates first
step "TF card at power-on"
memory 200000
step "memory over UDP"
tool configure --chip W25Q128.V
tool start
tool status
grep -q "running" "$work/tool.log" || fail "not running"
step "configure and start"
served index.html
served style.css
served large.bin
step "files over HTTP"
# More at once than the board has sockets. It may refuse some, but not for good. Saying no
# takes it 400,000 clocks, so do not ask all the time.
downloads=()
for i in {1..6}; do
    timeout 120 curl -s --compressed --retry 30 --retry-all-errors --retry-delay 3 "http://$board/style.css" -o "$work/many.$i" &
    downloads+=($!)
done
for pid in "${downloads[@]}"; do wait "$pid" || fail "one of six downloads at once"; done
for i in {1..6}; do cmp "$work/site/style.css" "$work/many.$i" || fail "one of six downloads differs"; done
step "six downloads at once"

# Play the TF card, and read the identification register while that begins. Every answer
# has to come, although the firmware uses the same port of the bus.
requests='\xb1\x01\x01\x00\x18\x00\x00\x10\x00\x00\x00\x00\x00\x00\x00\x00' answers=b201000000000000
for _ in {1..40}; do
    requests+='\xb0\x01\x01\x00\x00\x00\x00\x10'
    answers+=0b01100062524f4eb201000000000000
done
reply=$(printf "$requests" | timeout 60 websocat --binary --no-close "ws://$board/ws" 2>"$work/ws.log" |
    head -c $((${#answers} / 2)) | od -An -v -tx1 | tr -d ' \n') || true
[[ $reply == "$answers" ]] || { cat "$work/ws.log"; fail "WebSocket answered '$reply'"; }
step "WebSocket"
# The browser is gone, so UDP has the bus again.
for _ in {1..20}; do timeout 5 "$work/spi-flash-tool" --eth "$board" version >/dev/null 2>&1 && break; sleep 0.5; done
tool version
tool boot save --chip W25X05 --image "$work/second"
emulates second
step "saved to the TF card"
# A host that stops emulation gets its way.
tool start
"$work/spi-flash-tool" --eth "$board" boot play >"$work/play.log" 2>&1 &
play=$!
for _ in {1..40}; do tool boot status; grep -q "busy: [1-9]" "$work/tool.log" && break; done
memory 5000
if wait $play; then fail "the TF card was played to the end"; fi
grep -q "interrupted" "$work/play.log" || { cat "$work/play.log"; fail "the TF card was not interrupted"; }
step "TF card interrupted"
board_down

echo "== 4 % of the frames lost, 4 % repeated, 4 % overtaken, each way"
board_up 4
step "address by DHCP"
emulates second
step "TF card at power-on"
memory 200000
step "memory over UDP"
served index.html
served style.css
served large.bin
step "files over HTTP"
# Power goes while the first image is saved over the second.
"$work/spi-flash-tool" --eth "$board" boot save --chip W25X05 --image "$work/first" >"$work/save.log" 2>&1 &
save=$!
for _ in {1..200}; do grep -q "sectors to save" "$work/console" && break; sleep 0.1; done
for _ in {1..40}; do tool boot status; grep -q "busy: [1-9]" "$work/tool.log" && break; done
board_down
kill $save 2>/dev/null || true

echo "== after a power cut"
board_up 0
step "address by DHCP"
for _ in {1..40}; do tool boot status; grep -q "busy" "$work/tool.log" || break; done
grep -q "nothing is saved" "$work/tool.log" || { cat "$work/tool.log"; fail "half a recording was played"; }
tool status
grep -q "stopped" "$work/tool.log" || fail "half an image is being emulated"
step "nothing on the TF card"
board_down
echo "PASS: firmware on a virtual network"
