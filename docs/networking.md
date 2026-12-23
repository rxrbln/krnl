# Networking

`net-srv` (`net/net-srv/`) owns the network cards and serves the protocol stack as files below `/net`.
Nothing in it has a fixed size: interfaces, addresses, routes, neighbours and connections live in tables
that grow with their use.

| File | Contents |
|------|----------|
| `iface.cc` | interfaces, link state, addresses, neighbour table |
| `route.cc` | routing table and source address selection |
| `ip.cc` | IPv4 and IPv6 input, output, fragments, forwarding, ICMP |
| `ndp.cc`, `dhcp.cc` | neighbour discovery and SLAAC, DHCPv4 per interface |
| `tcp.cc`, `udp.cc` | transport protocols |
| `query.cc` | ping, DNS, NTP and TFTP requests |
| `files.cc` | the `/net` tree and its commands |
| `net/drivers/probe.cc` | finds the network cards |

## 1. Interfaces

Wired cards are named `eth0`, `eth1`, ... and wireless ones `wlan0`, ...; `lo` is the loopback. A command
also takes the PCI address of a card instead of its name.

At boot net-srv takes every supported card that no process serves: the platform device, PCI functions and
isolated drivers (`/dev/ether0`, `/dev/ether1`, ...). USB adapters (`docs/device-model.md`) follow, or come first
with `net=usb` (or `net=usb-ncm`, `net=usb-ecm`, `net=usb-rndis`, `net=usb-ax88179` for one driver only) on the kernel command
line. Adapters plugged in later get an interface within a second, and it goes away when they are unplugged.
`echo scan > /net/ctl` looks for all kinds again, also for cards that were detached.

Every interface starts with DHCP and SLAAC. `cat /net/interfaces` or `ifconfig` shows them all.

```
echo 'static' > /net/eth1/ctl              # stop DHCP
echo 'add 10.1.0.1/24' > /net/eth1/ctl     # also IPv6; "del" removes an address
echo 'dns 10.1.0.53' > /net/eth1/ctl
echo 'mtu 1400' > /net/eth1/ctl
echo 'down' > /net/eth1/ctl                # "up", "dhcp"
echo 'detach eth1' > /net/ctl              # hands the card back, for example to an isolated driver
ifconfig eth1 add 10.1.0.1/24              # the same commands through ifconfig
```

## 2. Routing

The longest matching prefix wins, then the lowest metric. Interfaces are numbered from metric 100 (wired)
and 600 (wireless), so a cable is preferred when both lead to the Internet. A route is used only while its
interface has a link. Routes from DHCP and router advertisements carry their origin and lifetime, and a
static route exists beside them.

```
cat /net/route
echo 'route add 10.9.0.0/16 via 10.1.0.254 metric 50' > /net/ctl
echo 'route add default via 10.1.0.254' > /net/ctl       # "default6" for IPv6
echo 'route del default via 10.1.0.254' > /net/ctl
echo 'forward on' > /net/ctl                             # route packets between interfaces
```

Forwarding is off by default. A router decrements the hop limit, answers with time exceeded and packet too
big, and fragments IPv4 without the DF bit. There is no NAT and no packet filter.

## 3. Files

| Path | Use |
|------|-----|
| `/net/interfaces`, `/net/<if>/status` | state, addresses, counters, interrupt statistics |
| `/net/<if>/capture` | binary packet stream, one queue per open (root only) |
| `/net/<if>/addr`, `/net/<if>/ctl` | hardware address, commands |
| `/net/route`, `/net/arp`, `/net/stats`, `/net/ctl` | routes, neighbours, IP counters, global commands |
| `/net/ip`, `/net/ip6`, `/net/mac`, `/net/dhcp` | summary of the interface with the default route |
| `/net/ping`, `/net/ping6`, `/net/dns`, `/net/ntp`, `/net/tftp` | write a request, read the answer |
| `/net/tcp/clone`, `/net/tcp/N/{ctl,data,listen,local,remote}` | TCP connections |
| `/net/udp/clone`, `/net/udp/N/*`, `/net/udp/datagram` | UDP conversations and datagram sockets |

`irq <line> wakeups <n> missed <m>` in the interface state: how often an interrupt ended a wait of `net-srv`, and how
often a wait of at least 50 ms timed out although a frame was there. After three missed ones without an interrupt between
them the card is polled every 10 ms, which `polled` behind the counters shows. The next interrupt that comes with a frame
ends that.

- `connect addr!port[!localport]` takes IPv4 and IPv6 (`[fd00::1]!80`). `announce port` listens on both.
  `nonblock` and `block` set how a connection waits.
- A read of no bytes from `data` or `listen` consumes nothing and answers 1 when there is something to read;
  a write of no bytes to `data` does the same for room to write. rivr builds `poll` on it, libc uses [kPoll](poll.md).
- These files have no size. `kStat` reports them as kind 4 (`include/abi/ring.h`), so that a reader does not
  stop at a size of 0.

### Packet capture

#### Architecture

```text
 Native tcpdump                  Upstream tcpdump
       |                                 |
       |                         libpcap (BPF)
       |                                 |
       +----------------+----------------+
                        |
             /net/<interface>/capture
                        |
                     net-srv
          RX, TX and loopback capture
              per-open record queues
                        |
        +---------------+----------------+
        |                                |
  Built-in NIC                       ether-ipc
        |                                |
        |                     /dev/etherN/{data,ctl}
        |                                |
        |                         Isolated driver
        |                                |
     Hardware                         Hardware
```

Capture runs in `net-srv` at the point where all network drivers exchange frames
with the stack. Ethernet interfaces report received and transmitted frames.
Loopback reports each IP packet once, without an Ethernet header. The kernel
already provides file operations, polling and last-close notifications.

Each root-only open gets a 128 KiB circular queue, its own snapshot length and
a cumulative drop counter. The server allows eight readers across all interfaces
to bound memory and copying work. A full queue drops the incoming record for
that reader only. With no readers, the interface skips the capture copy.

Each record starts with the 24-byte versioned [CaptureHeader](../include/abi/capture.h)
in native byte order, followed by the captured bytes. It carries a monotonic
timestamp, original and captured lengths, drop count, link type and direction.
Clients handle partial reads and convert records to PCAP. Upstream libpcap
runs BPF in the client before truncating to the requested snapshot length.

The data path and receive controls are separate. Built-in drivers change their
receive filter through `NicDev::set_promisc`. For isolated drivers, `ether-ipc`
uses `data` for frames and forwards filter changes through `ctl`. Both paths use
the same hardware callback. See the receive mode details below for how readers
share the filter and how the driver recovers on close.

#### Native tcpdump

The native `tcpdump` utility on the standard ext2 image reads live traffic as root and replays classic
PCAP files. It defaults to `eth0`. Use `ifconfig` to list interfaces. Stop with Ctrl-C or
use `-c` to stop after the requested number of matching packets.

```sh
tcpdump -i eth0 -nn udp port 53
tcpdump -i lo -X tcp dst port 8080
tcpdump -i eth0 -e arp
```

To save and replay one ping in the QEMU shell, start capture in the background and wait for
the listening message before sending the ping.

```sh
tcpdump -i eth0 -c 2 -w /ext2/tmp/ping.pcap icmp &
ping 10.0.2.2
wait
tcpdump -r /ext2/tmp/ping.pcap
```

- Addresses and ports are always numeric (`-n`, `-nn`). Times are UTC when the guest clock is set.
  `-e` adds Ethernet addresses and type. `-X` prints the network packet in hex and ASCII.
- The filter accepts `arp`, or an optional `ip` or `ip6` followed by an optional `tcp`, `udp`,
  `icmp` or `icmp6`. For TCP and UDP, `port N`, `src port N` and `dst port N` select numeric ports.
  A port alone matches both transports. Terms can be joined with `and`. Filtering runs in the
  client on captured bytes, so a short snapshot can hide a port or other field needed to match.
- `-s N` sets the live snapshot length (`0` selects the full 65535 bytes). `-w FILE` saves
  matching packets with microsecond timestamps, replacing the file contents. New ext2 files
  request mode 0600. Store captures carefully as they may contain private data.
- `-r FILE` reads classic PCAP 2.4 in either byte order with microsecond or nanosecond timestamps,
  Ethernet or raw IP, and up to 262144 captured bytes per record. Use `-` for standard input
  or output. PCAPNG and the full libpcap filter language are outside this client's scope.

To test in a disposable x86_64 guest, run the following from the repository root. The script
uses QEMU, mke2fs and debugfs, and verifies the saved files with host tcpdump when installed.

```sh
make ARCH=x86_64 INTERACTIVE=1 build/x86_64-efi/krnl.bzImage \
    build/x86_64/user/ext2_{cat,kill,ping,sync,tcpdump}.elf
python3 scripts/test-tcpdump.py
```

#### Upstream tcpdump

The optional image uses [krnl-ports](../ports/README.md) to build upstream tcpdump and
libpcap. It installs the upstream program as `tcpdump` and keeps the native utility as
`tcpdump-lite`. The standard disk keeps the native utility as `tcpdump`.

With the ports submodule containing both ports, run these commands from the krnl root.
The test uses a temporary disk. The last command boots the packaged disk.

```sh
make ARCH=x86_64 INTERACTIVE=1 tcpdump-image
python3 scripts/test-tcpdump.py --upstream
qemu-system-x86_64 -machine pc -smp 2 -m 256M -nographic -no-reboot \
    -kernel build/x86_64-efi/krnl.bzImage -append root=/dev/blk0p2 \
    -drive file=build/x86_64/tcpdump.img,format=raw,if=none,id=hd0 \
    -device virtio-blk-pci,drive=hd0,disable-modern=on -netdev user,id=net0 \
    -device virtio-net-pci,netdev=net0,disable-modern=on
```

In the guest, list the interfaces and capture one reply from QEMU's gateway. Wait for
the listening message before running `ping`.

```sh
tcpdump -D
tcpdump -p -i eth0 -nn -Q in -c 1 "icmp and host 10.0.2.2" &
ping 10.0.2.2
wait
```

Live capture requires root. libpcap evaluates BPF in the client before applying `-s`, up to the capture
stream's 65535-byte limit. Filters do not reduce the load on the server queue. Read classic
PCAP or supported PCAPNG files with `-r` and write classic PCAP with `-w`. New files request
mode 0600. The port has no privilege switching (`-Z`), monitor mode or packet injection.

#### Promiscuous mode

Both tcpdump clients request promiscuous mode by default on Ethernet. Use `-p` to
receive only the interface's own unicast, multicast, broadcast and outgoing traffic.
The setting is per open, so another capture cannot broaden what a `-p` reader sees.
The IP stack continues to ignore unicast frames addressed to other machines.

The built-in e1000, e100, rtl8139, rtl8111, ne2k, pcnet32, via-rhine, 3c90x,
sky2, sungem, tg3 and sun8i-emac drivers implement receive mode changes.
virtio-net requires a control queue and RX controls. USB ECM, NCM and RNDIS
require device support for the packet filter. The clients can continue with
ordinary capture on unsupported devices, Wi-Fi and loopback. A NIC can only receive frames delivered to its port by the
switch or virtual network.

Isolated e1000, virtio-net, USB ECM, NCM and RNDIS drivers use the same
receive filters as their built-in counterparts. When attaching an isolated
NIC, `net-srv` opens `/dev/etherN/ctl` for exclusive write access and forwards
`promisc on` and `promisc off` to the driver. Only root can control the filter
or read raw frames from `/dev/etherN/data`. The driver restores normal reception
when the last copy of the control descriptor closes, including on process exit.
If the control endpoint is absent or busy, ordinary capture remains available.

A root client can open `/net/eth0/capture` read/write and write `promisc on` or
`promisc off` on the same descriptor. Repeated requests are idempotent. The first
request enables the NIC setting and the last release, close or detach restores
normal reception. Changes affect subsequent frames. `ifconfig eth0` shows
`promisc readers N` while active and `promisc reset pending` if the driver failed
to confirm restoration. The server retries on link polls. The per-reader filter
remains in force while a reset is pending.

The QEMU test above uses a local socket and a virtual hub to check two concurrent
promiscuous readers, one `-p` reader and restoration of the NIC receive filter.
Select the adapter with `--nic`. The PCI choices include `e1000`, `e1000e`,
`i82559er`, `ne2k_pci`, `pcnet` and `rtl8139`. The `usb-ecm`, `usb-ncm` and
`usb-rndis` tests build the USB adapter emulator and require g++, the
libusbredirparser development files and QEMU with usb-redir support.

```sh
python3 scripts/test-tcpdump.py --nic rtl8139
python3 scripts/test-tcpdump.py --upstream --nic usb-ncm
```

To test isolated drivers, build the image and the guest test helper. The test
detaches the built-in driver, starts the standalone driver and checks control
permissions and cleanup on process exit before running the capture tests.

```sh
make ARCH=x86_64 INTERACTIVE=1 tcpdump-image build/x86_64/user/ext2_capturetest.elf
python3 scripts/test-tcpdump.py --isolated --nic e1000
python3 scripts/test-tcpdump.py --isolated --upstream --nic usb-ecm
```

#### Capture stream

Open `/net/eth0/capture` for reading as UID 0 to start collecting frames. For a shorter snapshot,
open it read/write and write `snaplen 96` on the same descriptor. The limit is 1 to 65535 bytes
(default 65535) and applies to subsequent packets. Each independent open has its own queue and
snapshot length. The last close releases the queue.

Each record begins with a 24-byte [`abi::CaptureHeader`](../include/abi/capture.h) in native byte
order, followed by exactly `captured` bytes. Version 1 uses microseconds since boot, the full length
at the capture point, the captured length, the cumulative number of packets lost to this queue
before the record, the version, link type, direction and a zero byte. Read the header into an
aligned object. Reads may split a record or span several records, with no padding between them.
This is a live stream. A PCAP writer must convert the timestamps to wall time and add PCAP headers.

- Ethernet (1) records selected incoming frames before protocol checks, and outgoing
  frames after padding, just before submission to the driver. Directions are RX (0) and TX (1).
  TX records an attempt, without confirmation from the hardware. Wireless interfaces expose the
  Ethernet frames at this boundary. Opening a capture does not change the NIC's receive filter.
- On `/net/lo/capture`, each local packet appears once at delivery, with raw IP (101) and direction
  loopback (2). The first byte starts the IPv4 or IPv6 header.

An empty queue blocks a read or returns `EAGAIN` in nonblocking mode. Use `poll` for `POLLIN`.
Detaching a device signals `POLLHUP`. Queued bytes remain readable, followed by EOF even if the
name is reused. The server allows eight open captures in total. When a whole record cannot fit
in a reader's 128 KiB queue, the server skips it for that reader and increments its 32-bit drop
counter. It never waits for space.

The `capturetest` program on the `make test-rivr` disk checks loopback, queue overflow, permissions
and both directions of an ICMP exchange with QEMU's user network gateway.

## 4. TCP

Congestion control is NewReno (RFC 5681, 6582) with the retransmission timer of RFC 6298 and zero window
probes. Lost, duplicated and reordered segments are covered by the router test below.

## 5. Wi-Fi

The interface model has room for wireless cards, but **no wireless driver exists yet and this part is
untested**. A driver fills in `NicDev::wifi` (`WifiOps` in `net/drivers/nic.h`): `scan`, `bss`, `join`,
`leave`. `link_up` reports the association, so DHCP, SLAAC and the routes follow it like a cable.

```
echo 'scan' > /net/wlan0/ctl; cat /net/wlan0/scan
echo 'join <ssid> <passphrase>' > /net/wlan0/ctl          # "leave"
```

Still to be written with the first driver: firmware loading, 802.11 management frames and the WPA2/WPA3
handshake, unless the card does them in its firmware.

## 6. Tests

`scripts/test.sh` covers one interface per architecture, USB ECM on all four USB controllers, RNDIS on xHCI, emulated NCM, ECM
and RNDIS adapters on xHCI and EHCI, TFTP boot,
and three cards on three networks. Routing was tested by hand with three guests (a - router - b): IPv4 and
IPv6, a smaller MTU on the far link, and TCP transfers with up to 5 % lost, 2 % duplicated and 5 % reordered
frames.

## Broadcom BCM5709 copper Ethernet

The bnx2 driver discovers all BCM5709 copper ports at boot. It loads code
into volatile memory on the NIC each time the controller resets. This does
not flash the adapter. The firmware files come from linux-firmware (also
available in Debian's firmware-bnx2 package).

For a self-contained boot image, pass `BNX2_FIRMWARE_DIR=/path/to/bnx2` to
make. Use a directory containing all three uncompressed files below. The
build checks their SHA-256 digests and embeds them in net-srv so the ports
can start before the root filesystem mounts. No download is performed.

- `bnx2-mips-09-6.2.1b.fw`
- `bnx2-rv2p-09-6.0.17.fw`
- `bnx2-rv2p-09ax-6.0.17.fw` (A0 and A1 revisions)

By default net-srv reads the MIPS file and the matching RV2P file from
`/lib/firmware/bnx2/`. If the MIPS file is unavailable at boot, net-srv
checks every 500 ms for up to 30 seconds while serving other interfaces.
Use embedded firmware when the network is needed to mount the root.

Check `ifconfig` and `dmesg | grep bnx2` after boot. If you install firmware
later, run `echo scan > /dev/net/ctl` to retry discovery or use a PCI
address from `lspci` to retry one port, e.g. `echo scan 03:00.0 > /dev/net/ctl`.
