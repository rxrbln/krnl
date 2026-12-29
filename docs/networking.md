# Networking

`net-srv` (`net/net-srv/`) owns the network cards and serves the protocol stack as files below `/net`.
Nothing in it has a fixed size: interfaces, addresses, routes, neighbours and connections live in tables
that grow with their use.

| File | Contents |
|------|----------|
| `iface.cc` | interfaces, link state, addresses, neighbour table |
| `bond.cc` | Ethernet bond membership and active-backup selection |
| `lacp.cc` | LACP negotiation, aggregator selection and Marker responses |
| `route.cc` | routing table and source address selection |
| `ip.cc` | IPv4 and IPv6 input, output, fragments, forwarding, ICMP |
| `ndp.cc`, `dhcp.cc`, `dhcp6.cc` | neighbour discovery, SLAAC and RA server, DHCPv4 and DHCPv6 (IA_NA / IA_PD) per interface |
| `tcp.cc`, `udp.cc` | transport protocols |
| `query.cc` | ping, DNS, NTP and TFTP requests |
| `wg.cc`, `noise.cc` | WireGuard interfaces, and their protocol without I/O |
| `firewall.cc`, `conntrack.cc` | packet filter, and the connections it knows |
| `files.cc` | the `/net` tree and its commands |
| `net/drivers/probe.cc` | finds the network cards |

## 1. Interfaces

See also [Diagnosing Ethernet throughput](device-performance.md#ethernet).

Wired cards are named `eth0`, `eth1`, ... and wireless ones `wlan0`, ...; `lo` is the loopback. A command
also takes the PCI address of a card instead of its name.

At boot net-srv takes every supported card that no process serves: the platform device, PCI functions and
isolated drivers (`/dev/ether0`, `/dev/ether1`, ...). USB adapters (`docs/device-model.md`) follow, or come first
with `net=usb` (or `net=usb-ncm`, `net=usb-ecm`, `net=usb-rndis`, `net=usb-ax88179`, `net=usb-smsc95xx`,
`net=usb-lan78xx` for one driver only) on the kernel command line. Adapters plugged in later get an interface within a second, and it goes away when they are unplugged.
`echo scan > /net/ctl` looks for all kinds again, also for cards that were detached.

Every interface starts with DHCP and SLAAC. `cat /dev/net/interfaces` or `ifconfig` shows them all.

```
echo 'static' > /net/eth1/ctl              # stop DHCP
echo 'add 10.1.0.1/24' > /net/eth1/ctl     # also IPv6; "del" removes an address
echo 'dns 10.1.0.53' > /net/eth1/ctl
echo 'mtu 1400' > /net/eth1/ctl
echo 'down' > /net/eth1/ctl                # "up", "dhcp"
echo 'detach eth1' > /net/ctl              # hands the card back, for example to an isolated driver
ifconfig eth1 add 10.1.0.1/24              # the same commands through ifconfig
```

### Active-backup bonding

Connect two wired ports to the same LAN on ordinary switch ports. Leave switch-side aggregation
disabled. One port carries traffic at a time. Adding a port stops its independent IP configuration
and releases its DHCP lease, so use a local console when changing the interface used for remote access.

```
echo 'bond create bond0 active-backup' > /net/ctl
echo 'addport eth0' > /net/bond0/ctl
echo 'addport eth1' > /net/bond0/ctl
echo 'up' > /net/bond0/ctl
cat /net/bond0/status
```

Bonds start down with DHCP enabled. For static addressing use the usual `static` and `add` commands
on the bond before bringing it up. The first member supplies the basis for a locally administered
MAC that stays with the bond until destruction. The active port keeps its role until it loses carrier
or leaves. Carrier is polled every 500 ms. If another port has link, the bond retains its addresses
and routes and sends gratuitous ARP and IPv6 multicast listener reports through that port. A failure
beyond the local link that leaves carrier up does not trigger failover.

A physical interface can belong to one bond or bridge at a time. Close any Ethernet
station ports and detach the interface from its bridge before adding it to a bond.
Bond interfaces and their members do not expose station ports.

Members must support a 1500-byte MTU, carrier reporting and either a programmable MAC (e1000 or bnx2)
or promiscuous reception with software destination filtering. Isolated drivers currently expose
device presence only and cannot join. Physical capture streams show traffic on each port.
The bond capture shows traffic through the selected port.

```
echo 'delport eth1' > /net/bond0/ctl
echo 'bond destroy bond0' > /net/ctl
```

Removing a port restores its receive filter and previous administrative state. Destruction releases
all remaining ports. A port that used DHCP requests a lease again when it comes up.

To run the two-port failover test with QEMU on x86_64, use a fresh interactive build.

```
make ARCH=x86_64 INTERACTIVE=1 build/x86_64-efi/krnl.bzImage build/x86_64/user/ext2_cat.elf build/x86_64/user/ext2_ping.elf
python3 scripts/test-bond.py
```

### 802.3ad bonding

Configure both switch ports in the same dynamic LAG, then create the bond on the host.
The ports must report negotiated speed and full duplex. The in-process e1000, bnx2 (BCM5709 copper), tg3 and atl1c drivers
provide this information. Adding a port releases its standalone DHCP lease.

```
echo 'bond create bond0 802.3ad' > /net/ctl
echo 'addport eth0' > /net/bond0/ctl
echo 'addport eth1' > /net/bond0/ctl
echo 'lacp active' > /net/bond0/ctl
echo 'lacprate fast' > /net/bond0/ctl
echo 'hash layer2+3' > /net/bond0/ctl
echo 'minlinks 1' > /net/bond0/ctl
echo 'up' > /net/bond0/ctl
cat /net/bond0/status
```

Set activity and timeout while the bond is down. Active and fast are the defaults.
Passive waits for an active peer. Fast requests one-second partner transmissions and
expires after three seconds of silence. Slow requests 30-second transmissions and
expires after 90 seconds. The partner's timeout request controls our transmit interval.

Only ports of equal speed with the same partner system and key can join one aggregator.
Status shows each partner port, synchronization and the collecting and distributing flags.
Data reception requires synchronization and a matching partner view of our port. Transmission
also requires the partner to be collecting. Set `minlinks` while down to require a minimum number
of distributing ports before the bond reports carrier (default 1). Falling below this threshold
stops data traffic while negotiation continues. Status lists eligible transmit ports after `tx`
and per-member data frames and bytes since joining. Physical counters and captures also include
slow protocol frames.

Choose a transmit policy while the bond is down. The switch chooses the inbound link independently.

| Command | Fields used for selection |
|---------|---------------------------|
| `hash layer2` | Source and destination MAC addresses |
| `hash layer2+3` (default) | MAC addresses and IPv4 or IPv6 addresses |
| `hash layer3+4` | IP addresses, plus protocol and ports for locally generated TCP and UDP |

Non-IP frames use the MAC pair. For locally generated traffic, `layer3+4` computes the flow
hash before IP fragmentation and keeps it with every fragment, including packets queued during
neighbour resolution. The member is chosen at transmission so a failed port can be replaced.
Forwarded traffic always uses the IP pair under this policy because a router can receive later
fragments before the transport header. Forwarded flows between the same two addresses share
one member. IPv6 hop-by-hop, routing and destination options are skipped when locating ports.
Other extension headers use addresses only.

Rendezvous hashing assigns each flow to one distributing member. Losing a member moves only
its flows while the remaining members stay eligible. A single TCP connection normally uses
one link. Use multiple flows to exercise aggregate bandwidth.

Use `delport` and `bond destroy` as for active-backup. Removing a synchronized
member or bringing down or destroying its bond sends a final LACPDU on each
affected live port with synchronization, collecting and distributing cleared.
If the frame is lost, the peer may keep forwarding until its timeout expires.

After the interactive build above,
build the guest UDP sender and run the scripted peer and host parsing tests.

```
make ARCH=x86_64 INTERACTIVE=1 build/x86_64/user/ext2_bondsend.elf
python3 scripts/test-lacp.py
g++ -std=c++20 -Iinclude -Inet scripts/test-bond-hash.cc -o build/test-bond-hash
build/test-bond-hash
```

On a Linux x86_64 host with KVM, TAP, bonding and iproute2, build the extra UDP
test utility and run the Linux peer test from the repository root.

```
make ARCH=x86_64 INTERACTIVE=1 build/x86_64/user/ext2_nc.elf
scripts/test-bond-linux.sh
```

The test exercises IPv4 UDP with libc `sendto` and `recvfrom`, Rivr datagram sockets and
the disk version of `nc -u` in both sender and listener modes. It verifies a single TCP
connection across successive cable pulls and checks IPv6 after a complete outage.
It reports the median of three samples for each throughput measurement.
It uses sudo to configure a temporary network namespace and drops
privileges before starting QEMU. The Linux peer uses `layer2+3` to spread ICMP traffic from
16 source addresses. Each TAP is limited to 10 Mbit/s toward the guest. The test measures
confirmed ICMP payload and checks ordered UDP delivery in the unrestricted reverse direction,
first with one port and then with two. It leaves both ports active until the guest exits.

## 2. Routing

The longest matching prefix wins, then the lowest metric. Interfaces are numbered from metric 100 (wired)
and 600 (wireless), so a cable is preferred when both lead to the Internet; tunnels start at 50. A route is used only while its
interface has a link. Routes from DHCP and router advertisements carry their origin and lifetime, and a
static route exists beside them.

```
cat /dev/net/route
echo 'route add 10.9.0.0/16 via 10.1.0.254 metric 50' > /net/ctl
echo 'route add default via 10.1.0.254' > /net/ctl       # "default6" for IPv6
echo 'route del default via 10.1.0.254' > /net/ctl
echo 'forward on' > /net/ctl                             # route packets between interfaces
```

Forwarding is off by default. A router decrements the hop limit, answers with time exceeded and packet too
big, and fragments IPv4 without the DF bit. Rules for what may pass are described in section 7; stateful NAT
(SNAT, MASQUERADE, DNAT) is configured via `/net/nat`.

### IPv6 DHCPv6, Prefix Delegation (IA_PD) and Router Advertisements

An Ethernet interface can run the RFC 8415 DHCPv6 client (`IA_NA`, `IA_PD`, Rapid Commit, DNS servers, and
stateless `INFORMATION-REQUEST`), accept upstream Router Advertisements while forwarding, carve `/64` subnets
from a delegated prefix for downstream LAN interfaces, and advertise those prefixes via downstream Router
Advertisements (including RDNSS and RFC 7084 loop-prevention unreachable routes for unassigned sub-prefixes).

```sh
echo 'forward on' > /net/ctl
echo 'dhcp6 na pd /56' > /net/eth0/ctl     # WAN: request IA_NA + /56 prefix delegation (accepts upstream RA)
echo 'accept_ra on' > /net/eth0/ctl        # explicit override (auto accepts RA when !forward or dhcp6 is active)
echo 'pd from eth0' > /net/eth1/ctl        # LAN0: auto subnet id 0 -> <prefix>:0::1/64
echo 'pd from eth0 id 1' > /net/eth2/ctl   # LAN1: explicit subnet id 1 -> <prefix>:1::1/64 (add "eui64" for EUI-64)
echo 'ra on' > /net/eth1/ctl               # advertise delegated /64 + upstream DNS via Router Advertisements
cat /net/dhcp6
```

Other interface commands: `dhcp6` (`IA_NA` only), `dhcp6 pd [/<len>] [prefix <ip6/len>]`, `dhcp6 auto`
(RA M/O-flag driven), `dhcp6 info` (stateless DNS), `dhcp6 off`, `pd off`, `accept_ra on|off|auto`,
`ra on [lifetime <sec>] [interval <sec>] [managed] [other] [dns <ip6> ...]`, and `ra off`.

## 3. Files

| Path | Use |
|------|-----|
| `/net/interfaces`, `/net/<if>/status` | state, addresses, counters, interrupt statistics |
| `/net/<if>/capture` | binary packet stream, one queue per open (root only) |
| `/net/<if>/port` | Ethernet frames of a station that shares a wired interface (root only) |
| `/net/wgN/peers` | keys, peers and counters of a WireGuard interface |
| `/net/<if>/addr`, `/net/<if>/ctl` | hardware address, commands |
| `/net/route`, `/net/arp`, `/net/stats`, `/net/ctl` | routes, neighbours, IP counters, global commands |
| `/net/firewall` | rules of the packet filter with their counters; root replaces them with one write |
| `/net/connections` | connections that the packet filter knows (root only) |
| `/net/ip`, `/net/ip6`, `/net/mac`, `/net/dhcp`, `/net/dhcp6` | summary of the interface with the default route (and DHCPv6 leases/prefixes) |
| `/net/ping`, `/net/ping6`, `/net/dns`, `/net/ntp`, `/net/tftp` | write a request, read the answer |
| `/net/tcp/clone`, `/net/tcp/N/{ctl,data,listen,local,remote}` | TCP connections |
| `/net/udp/clone`, `/net/udp/N/*`, `/net/udp/datagram`, `/net/udp/datagram6` | UDP conversations and datagram sockets |

`ping HOST` asks `/net/ping`, `ping -6 HOST` asks `/net/ping6`, which looks up the IPv6 address of a name and refuses an
IPv4 address. Without a host both ask the gateway. The exit status is 0 only after an answer.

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

### POSIX sockets

Libc supports `AF_INET` and `AF_INET6` for TCP and UDP. IPv6 sockets are IPv6-only.
Bind separate sockets to listen on both families on the same port. TCP uses
`announce addr!port single-family` and can select a source with `connect addr!port!localport local addr`.
Use `inet_pton` and `inet_ntop` for numeric addresses. `getifaddrs` returns both families.

`sendmsg` gathers the vectors into one UDP datagram. `recvmsg` scatters one datagram,
discards excess bytes and sets `MSG_TRUNC` if the buffers were too short. Passing
`MSG_TRUNC` as an input flag returns the original length. Both calls support
`MSG_DONTWAIT`. TCP calls can return a partial byte count. Ancillary messages,
`MSG_PEEK`, mapped IPv4 destinations, nonzero scope IDs and flow information are unsupported.

UDP records start with 4 address bytes on `datagram` or 16 on `datagram6`, followed by
a two-byte port. Read or write just these fields to query or bind the local endpoint.
Data records append a two-byte length and the payload. All fields use network byte order.

Run the loopback tests from the repository root with QEMU and e2fsprogs installed.

```sh
make ARCH=x86_64 INTERACTIVE=1 build/x86_64-efi/krnl.bzImage build/x86_64/user/ext2_sockettest.elf
python3 scripts/test-sockets.py
```

### Ethernet ports and bridges

Each open of `/net/<if>/port` is a station of its own on a wired interface or a bridge, as the network card of a virtual
machine (what a tap device is elsewhere). Reads return whole records as many as fit and writes take them, each a
[NetPortFrame](../include/abi/net_port.h) and the frame; 512 KiB wait for a reader, more is dropped.

`net-srv` is the bridge between the ports, the host's stack and the wire. It learns from the source address of each frame
where a station is (any number of them behind a port or a wire, as a guest with a bridge of its own has), sends a frame for
a known address only there and one for a group or an unknown address everywhere else; an address without a frame for 5
minutes is forgotten (IEEE 802.1D). A wired interface with ports receives in promiscuous mode meanwhile, and the stack
does not use checksum and segmentation offloads of the card on it.

A bridge is also an interface of its own, with an address of the computer's own choice:

```sh
echo 'bridge add br0' > /net/ctl           # br0 .. br65535
echo 'add 10.7.0.1/24' > /net/br0/ctl      # the host's address on it: guests on /net/br0/port reach it and each other
echo 'master br0' > /net/eth0/ctl          # eth0 becomes a wire of the bridge; "master none" takes it out
echo dhcp > /net/br0/ctl                   # the host is then a station of that network by the bridge
echo 'bridge del br0' > /net/ctl
```

A wire carries frames only: it gives its DHCP address back, and the addresses of the host belong on the bridge. Without a
wire the bridge is a network of this computer alone, which `forward on` and routes connect to others. `status` of a
bridge tells its ports, stations and wires. There is no spanning tree: two wires of one bridge must not reach the same
network. Wireless interfaces cannot be wires, as an access point takes only the address that associated.

### IEEE 802.1Q VLANs

Use a wired trunk and configure the switch to carry the same tagged VLANs.
The parent continues to handle untagged traffic. A VLAN interface shares its
parent's MAC and carrier, starts down with DHCP off, and has its own addresses,
neighbours, routes, firewall interface name, packet capture and counters.

```sh
echo 'vlan create eth0.100 eth0 100' > /net/ctl
echo 'add 192.0.2.1/24' > /net/eth0.100/ctl
echo 'add 2001:db8:1::1/64' > /net/eth0.100/ctl
echo up > /net/eth0.100/ctl
echo 'vlan create eth0.200 eth0 200' > /net/ctl
echo dhcp > /net/eth0.200/ctl
echo up > /net/eth0.200/ctl
cat /net/eth0.200/status
echo 'vlan destroy eth0.100' > /net/ctl
```

Use the exact name `parent.VID` (up to 15 characters), with a decimal VID
from 1 through 4094. IPv6 router discovery runs on link-up. Use the child
name in routes and firewall rules, for example `in drop iif eth0.200`.
Sockets use the normal routing table. Use distinct subnets for distinct VLANs.
Forwarding between them requires IP forwarding and is subject to the firewall.
Removing the parent also removes its VLANs.

The parent capture includes the tag. The child capture shows ordinary Ethernet
frames. Priority-only frames (VID 0) go to the parent. Unknown VIDs, stacked
tags and frames for a down VLAN are discarded. Egress uses PCP and DEI zero.
Ethernet drivers declaring room for the tag retain up to a 1500-byte IP MTU.
Other drivers reserve four bytes from the parent MTU. Bridged interfaces and
interfaces with open station ports cannot be used as VLAN parents.

Run the Linux interoperability test on a KVM host with QEMU, iproute2, dnsmasq,
ping, e2fsprogs and passwordless sudo for namespace setup. The test creates
disposable TAP devices and runs the guest as the invoking user.

```sh
make ARCH=x86_64 INTERACTIVE=1 build/x86_64-efi/krnl.bzImage build/x86_64/user/ext2_{cat,ping,vlanprobe}.elf
scripts/test-vlan.sh wired
```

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
Loopback reports each IP packet once, without an Ethernet header. WireGuard interfaces
report the packets inside the tunnel, also without one. The kernel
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

### At boot

Interfaces use DHCP. Other settings come from `/etc/network` on the root volume: in each line an interface and a
command as its `ctl` file takes it, `#` starts a comment. init applies a line as soon as the interface exists, again
after a restart of `net-srv`, and logs only the number of a line that is refused.

```
wlan0 connect sec=wpa key=<passphrase> ssid=<name of the network>
```

The file holds the passphrase: `chmod 600 /etc/network`.

## 5. Wi-Fi

See [Wi-Fi bring-up and performance troubleshooting](wifi-bringup.md) for
probe failures, connection diagnostics and throughput tests.

```
echo 'connect sec=wpa key=<passphrase> ssid=<name>' > /dev/net/wlan0/ctl
echo disconnect > /dev/net/wlan0/ctl
```

After a failed or lost connection the station looks for the network again, after 2 s and then at intervals that double
up to a minute, until `disconnect`; `auto_reconnect off` stops that.

### Intel PRO/Wireless 2915ABG

The 2915ABG and 2200BG use the ipw2200 driver and station firmware
`ipw2200-bss.fw`. For an x86 or x86-64 PXE image, pass
`IPW2200_FW=/absolute/path/to/ipw2200-bss.fw` to make. This embeds the
file under `/boot` so the card can start before network storage is available.
Omitting the option on a subsequent build removes the embedded firmware.
The Latitude D800 test used the unmodified file from Debian's
`firmware-ipw2x00` package, version 20250410-2.

Check `/dev/net/wlan0/status` after issuing a scan. In `hw_diag`, `geo`
is the EEPROM channel plan, `cq` gives the command read/write positions,
`rq` gives the receive read/write positions and `fwerr` counts fatal and
parity errors. The two command positions should agree after scan completion.

On the D800 the 2915ABG reports some missed-beacon counts twice in
the low bytes, followed by status bytes. The driver decodes these
reports before applying the 24-beacon threshold. Firmware loss of
association still triggers reconnect. Use the receive counters in
section 5 to distinguish group traffic from unicast and replay drops.

### Atheros AR9280

`ath9k` drives the PCI Express card `168c:002a` without firmware, at 2.4 and 5 GHz, with the rates of 802.11a/b/g/n.
Each channel starts with a full reset, the board values and transmit power of the EEPROM; a card whose EEPROM has a
wrong checksum is refused. The noise floor is measured again every 30 seconds, the I/Q and ADC mismatch of the receiver
once enough frames have arrived and again every 20 minutes. The adaptive noise immunity is not implemented.

802.11n needs an open or a WPA2 network with CCMP. The driver uses 40 MHz if the access point offers it, two streams if
the board has two chains, and the short guard interval at 40 MHz: up to 130 Mb/s at 20 MHz and 300 Mb/s at 40 MHz. An
802.11ac access point is joined the same way. Under a Block Ack agreement up to eight frames go out as one aggregate.
Those that the access point did not get are sent again, after ten times it is told not to wait for them. The driver
keeps the share of frames that arrive for each rate and tries another one every 50 ms.

`hw_diag` in the status file starts with the mode, such as `HT40 nss=2`, the state of the agreements (`ba=TR`), the
aggregates sent and answered. Then come the frames received and dropped (checksum, PHY and other errors), frames sent,
acknowledged, sent again and failed, resets, and the noise floor of both chains in dBm. It also says when the radio
switch is off.

`tests/host/ath9k-test` compares the registers after a channel change and after the calibration, and the transmit
descriptors, with those of Linux 7.3. It also runs the rings on a model of the DMA engines with an access point that
loses frames. `linux_ref.sh` there renews the comparison from a Linux source tree.

### Intel Centrino Ultimate-N 6300

The 6300 (`8086:4238` and `8086:422b`) uses `iwldvm`. The x86-64 image includes
`/boot/iwlwifi-6000-4.ucode`, version 9.221.4.1 from Debian's `firmware-iwlwifi`
20250410-2, and the [Intel redistribution notice](../lib/firmware/LICENCE.iwlwifi_firmware)
at `/boot/LICENCE.iwlwifi_firmware`. The driver searches `/nfs/firmware`,
`/lib/firmware`, `/ext2/lib/firmware` and `/boot` in that order.
The driver reads the crystal trim from EEPROM, calibrates with the INIT image
and restores the results after starting the runtime image. Scans listen for
beacons on 2.4 and 5 GHz. Use the Wi-Fi commands above to join a visible network.

The 6300 prefers 5 GHz and supports 802.11n with up to two spatial streams.
It uses 40 MHz only for channel pairs allowed by EEPROM and negotiated with
the access point. The driver adapts the transmit rate using Block Ack feedback.
It uses the shared software receive reorder window and A-MSDU packing, with
a dedicated DVM scheduler queue for best-effort A-MPDU traffic. The transmit
queue applies backpressure at 44 pending aggregate frames or the negotiated
window if smaller. The regular queue keeps a 16-frame threshold.

The 6300 offloads pairwise CCMP in both directions. The station supplies the
transmit packet number and checks receive replay counters after reordering.
The driver requires a valid station, key, decryption result and MIC before
accepting firmware plaintext. Group keys stay in software. The DVM counters
`ccmp_tx` and `ccmp_rx` count submitted and verified hardware frames.
`reject` counts failed hardware receive checks.

In `/dev/net/wlan0/status`, `hw_diag` shows the channel width, stream count
and Block Ack state (`ba=TR` for both directions). The DVM `tx` fields count
all submissions, successful single-frame responses and failed single-frame
responses. The separate `ba_tx` fields count aggregate attempts and frames
acknowledged by compressed Block Ack reports. Retries can contribute more
than once. The `q` fields show regular and aggregate queue occupancy.

### Intel Wireless-AC 8265

The Intel Wireless-AC 8265 (`8086:24fd`, `iwlmvm`) uses API 36 firmware.
The Intel Dual Band Wireless-AC 7260 (`8086:08b1`, `8086:08b2`) looks for
`iwlwifi-7260-17.ucode` first, then tries APIs 16 through 14. The 8265
uses `iwlwifi-8265-36.ucode`. For each filename the driver
checks `/nfs/firmware`, `/lib/firmware`, `/ext2/lib/firmware` and `/boot` in order.
The x86-64 boot images include Intel 7260 API 17 firmware in `/boot`, so the
7260 can start from a standalone PXE boot. The unmodified firmware is version
17.bfb58538.0 from [linux-firmware 20251125](https://kernel.googlesource.com/pub/scm/linux/kernel/git/firmware/linux-firmware.git/+/refs/tags/20251125/intel/iwlwifi/iwlwifi-7260-17.ucode).
The image carries the [Intel redistribution notice](../lib/firmware/LICENCE.iwlwifi_firmware)
at `/boot/LICENCE.iwlwifi_firmware`.

The 7260 boots its INIT image to read the MAC address and channel table
and collect calibration data. After a reset the driver loads the regular
image and restores calibration. Look for `7260 ALIVE INIT` and
`7260 ALIVE REGULAR` in `dmesg`.

With API 17 the 7260 encrypts and authenticates pairwise CCMP traffic in
hardware. The station checks packet numbers after reordering and validates
group traffic in software. Earlier firmware versions use software CCMP.
In `hw_diag`, `ccmp_tx` counts submissions and `ccmp_rx` counts frames
verified by hardware. The `bad` and `sw` counters track rejected frames
and pairwise frames passed to software for authentication.

If the firmware becomes available after the initial probe, rescan the
adapter using its slot from `/dev/pci` (here `08:00.0`). Check that the
interface appears before starting a wireless scan.

```
echo scan 08:00.0 > /dev/net/ctl
cat /dev/net/interfaces
echo scan > /dev/net/wlan0/ctl
cat /dev/net/wlan0/scan
cat /dev/net/wlan0/status
```

The driver scans passively on channels allowed by the regulatory NVM.
When choosing between matching networks, it adds 6 dB to the score of a
5 GHz AP at −67 dBm or better, increasing to 15 dB at −50 dBm or better.
The reported signal strength is unchanged.

On open and WPA2-CCMP networks with WMM, the 7260 and 8265 support HT20/40
and, on 5 GHz, VHT20/40/80. The AP's operation elements and the card's
channel permissions limit the width. Two streams require both antenna
chains, compatible MCS maps and disabled spatial multiplexing power save
at the AP. The 7260 uses one stream on 2.4 GHz because sustained two-stream
transfers stalled in testing. On 5 GHz it can use both streams.
Other connections can use one stream or legacy OFDM.

Transmit rate selection uses long guard intervals and starts at one
stream, MCS 0–7. It then probes two streams at MCS 4–7 per stream,
up to 270 Mb/s at 40 MHz and 585 Mb/s at 80 MHz. The 8265 also
advertises short guard interval reception at 80 MHz.
Eight clean completions trigger a faster probe. A failed probe or
repeated retries lower the rate. Management uses the lowest common OFDM rate.

The 7260 and 8265 request immediate Block Ack for best-effort traffic
(TID 0). The transmit window is capped at 48 frames on the 7260 and
16 on the 8265. Both reorder up to 16 received frames and skip missing
sequence numbers after 50 ms. On the 7260 the driver supplies the association
ID and beacon timing to firmware so it can aggregate on a separate transmit
queue. Management and unaggregated packets use the original queue.
Firmware can combine multiple MPDUs from a transmit batch. If the AP
accepts the A-MSDU bit in the transmit Block Ack agreement, the station
can also combine unicast Ethernet frames of at least 1024 bytes within
each MPDU. Smaller packets, including TCP ACKs, stay independent on this
queue. Without a transmit agreement the stack can combine up to eight
unicast Ethernet packets in a single A-MSDU of at most 3839 bytes.

In the status file, `tx_rate` is the selected PHY rate in whole Mb/s.
`VHT80 nss=2` describes the negotiated limits. The latest firmware
reports appear as `txphy` and `rxphy`. For example, `V80x2/7` means
VHT, 80 MHz, two streams and MCS 7 per stream. H denotes HT. For
aggregates the transmit report gives the initial rate. `rx80` counts
80 MHz unicast data frames from the AP since association.
`ba=TR` means both transmit and receive agreements are active.
`ampdu` counts multi-frame transmit completions, `ack` counts firmware
Block Ack notifications, and `reorder` counts frames entering the receive
window. A single ping at a time may leave both `ampdu` and `ack` at zero.
`tx_amsdu` and `rx_amsdu` count assembled and received A-MSDUs.

For the 7260 and 8265, `ctl` in the hardware diagnostics counts short
CTS and ACK frames that passed the hardware CRC and overrun checks.
These frames do not contribute to `rxerr`. Truncated or damaged frames
still count as errors.

When `rx_crypto_err` is nonzero, the software station reports accepted
protected group frames in `rx_group_ok`. The `rx_replay_group` and
`replay_unicast` counters count frames rejected by packet-number checks.
`invalid_group` and `invalid_unicast` count failures to open protected
data frames. Handshake errors also contribute to the total.

### Realtek RTL8822CE

The PCIe driver supports 10ec:c822 cut D with RF front end 1. It scans
2.4 GHz channels 1–11 and non-DFS 5 GHz channels 36–48 and 149–165.
It prefers a strong 5 GHz signal and negotiates up to 80 MHz on that
band. It uses 20 MHz on 2.4 GHz. Wi-Fi has priority over Bluetooth
while the interface is active.

The RTL8822CE encrypts outgoing CCMP frames and checks incoming
pairwise and group CCMP frames. The station still runs the WPA handshake,
assigns transmit packet numbers and checks receive replay counters.

The station negotiates transmit and receive Block Ack windows up to 64
frames on TID 0. A dedicated best-effort queue lets the MAC aggregate
QoS frames into A-MPDUs. When the peer allows it, the station can also
pack several Ethernet packets into one MPDU using A-MSDU.

Firmware selects HT and VHT data rates up to MCS 7 on two streams.
VHT uses LDPC and 80 MHz short guard intervals when supported by the peer.
Management frames use a basic rate. If the firmware mailbox is unavailable,
the driver uses an explicit initial data rate with hardware retry fallback.

In wlan status, `tx_rate` is the nominal PHY rate in Mbps. The initial
estimate is replaced when the firmware reports a rate. In `hw_diag`,
`ra` indicates firmware rate control, `reports` counts valid rate reports
and `changes` tracks changes in rate code or speed. `ba=TR` indicates
both Block Ack agreements are active. `ampdu` counts multi-frame batches
submitted to the MAC, which can split or combine them. `ack` counts
compressed Block Acks from the peer and `multi_ack` counts those with
multiple sequence numbers acknowledged.

For a local build, set `RTL8822CE_FIRMWARE` to the path of linux-firmware's
`rtw88/rtw8822c_fw.bin` version 9.9.15. The build checks the image digest
and embeds it in net-srv. The firmware is omitted by default.

```sh
make ARCH=x86_64 INTERACTIVE=1 RTL8822CE_FIRMWARE=/usr/lib/firmware/rtw88/rtw8822c_fw.bin all
```

Check `dmesg` for the chip revision, firmware and IRQ, then use the scan
and connect commands above. The `hw_diag` counters include management
frames and count submissions to the TX ring before completion. `cam=1`
indicates an installed pairwise key. `aes_tx` counts hardware encryption
submissions, `aes_rx` and `aes_group` count hardware-verified unicast
and group frames before the station checks for replay. `rejected` counts
frames rejected by the driver's offload checks.

## 6. WireGuard

`wgN` interfaces join machines into one private network, and talk to every other implementation of
WireGuard. A peer is known by its public key. Its allowed IPs decide which peer a packet goes to (the longest
prefix wins), which source addresses are accepted from it, and are entered as routes of origin `peer`.

Three machines, of which the hub has a known address and passes packets on between the others:

```
wg genkey > /ext2/etc/wg.key; wg pubkey < /ext2/etc/wg.key     # on each machine

# hub, 192.0.2.1                                               # one (two likewise: 10.9.0.3, fd09::3)
echo 'wg add wg0' > /net/ctl                                   echo 'wg add wg0' > /net/ctl
wg set wg0 private-key /ext2/etc/wg.key listen-port 51820      wg set wg0 private-key /ext2/etc/wg.key
ifconfig wg0 add 10.9.0.1/24                                   ifconfig wg0 add 10.9.0.2/24
ifconfig wg0 add fd09::1/64                                    ifconfig wg0 add fd09::2/64
wg set wg0 peer <key of one> allowed-ips 10.9.0.2/32,fd09::2/128
wg set wg0 peer <key of two> allowed-ips 10.9.0.3/32,fd09::3/128
echo 'forward on' > /net/ctl
                                                               wg set wg0 peer <key of hub> endpoint 192.0.2.1:51820 \
                                                                   persistent-keepalive 25 allowed-ips 10.9.0.0/24,fd09::/64
```

`wg setconf wg0 <file>` does the same from a file in the format of `wg-quick` and adds the interface if it is
missing. It knows `PrivateKey`, `ListenPort`, `Address`, `MTU`, `DNS`, `PublicKey`,
`PresharedKey`, `Endpoint`, `AllowedIPs` and `PersistentKeepalive`. Unlike in `wg-quick` a line with anything else is
an error. `wg` or `wg show wg0` prints `/net/wgN/peers`. `wg genpsk` makes a preshared key. `echo 'wg del wg0' > /net/ctl`
removes an interface. An endpoint can be a name for `wg`, which looks it up once.

`wg` writes these commands to `/net/wgN/ctl`, besides `add`, `del`, `up`, `down`, `mtu` and `dns` of every interface:

```
private-key <key> | listen-port <port> | replace-peers         # together in one write if wanted
peer <key> [remove] [preshared-key <key>] [endpoint <ip>:<port>] [persistent-keepalive <seconds>|off]
           [allowed-ips <ip>/<bits>,...]                       # "+" before the list adds to the old one
```

- Only root can configure. Private and preshared keys are shown to nobody, root included: keep the files.
- Keys come from `/dev/random`, which waits until the kernel has collected 256 bits, from the CPU's generator or the
  timing of interrupts. No handshake begins before. Without a generator the boot CPU takes a timer interrupt every
  millisecond until then, for 10 s at most, which gives a seed about a second after boot. WPA connections wait for it
  as well, SMB mounts and Bluetooth LE pairing up to 3 s (`user/common/random.h`).
- The clock may not go back between boots: a peer ignores initiations with an older time than it has seen. A machine
  without a clock needs NTP outside the tunnel first.
- The MTU is 1420 unless changed. The endpoint is reached without the tunnels, so `0.0.0.0/0` is a usable
  allowed IP. For the same reason a tunnel inside another tunnel is not possible.
- After 250 ms of work on handshakes within a second, only senders that prove their address with a cookie are
  answered, up to 20 times a second each.
- The ECN bits are not carried between the inner and outer header. Up to 256 KiB per peer wait for a handshake.
- One thread does all packets and the encryption. The routing table is searched from its start for every packet, so
  thousands of peers cost throughput.

## 7. Packet filter

`fw load <file>` replaces all rules, `fw` or `fw show` prints them with their counters, `fw connections` lists the
connections and `fw flush` removes the rules. No rules are loaded at boot. Without rules nothing is filtered or tracked.

Every packet passes one chain: `in` for this machine, `out` from it, or `forward` through it. The first rule of the chain
that matches decides, and the policy if none does. A line holds one rule, and `#` begins a comment:

```
policy <chain> accept|drop                 # accept if not given
<chain> accept|drop|reject [<match>...]    # all matches have to hold

iif <interface>   oif <interface>          # where it came from (in, forward), where it goes (out, forward)
proto tcp|udp|icmp|icmp6|<number>
from <address>[/<bits>]   to <address>[/<bits>]
sport <port>[-<port>]     dport <port>[-<port>]        # with proto tcp or udp
type <number>                              # ICMP type, with proto icmp or icmp6
state new|established|related|invalid[,...]
```

A rule without addresses and ICMP covers IPv4 and IPv6. An interface need not exist yet, and WireGuard interfaces are used like
others: a packet in the tunnel has `wg0`, and its encrypted form the network card. `reject` answers TCP with a reset, UDP with port
unreachable and the rest with administratively prohibited; in the chain `out` the program gets that answer.

```
# A typical host: SSH from the own network, a web server for all
policy in drop
in accept state established,related
in accept proto icmp type 8
in accept proto icmp6 type 128
in accept proto tcp from 10.1.0.0/16 dport 22 state new
in accept proto tcp from fd01::/64 dport 22 state new
in accept proto tcp dport 80 state new
in reject proto tcp dport 113
```

```
# A typical router: the own network at eth0, the Internet at eth1, a tunnel, and a web server at 10.1.0.2
policy in drop
policy forward drop
in accept state established,related
in accept iif eth0
in accept iif eth1 proto udp dport 51820
in accept proto icmp type 8
in accept proto icmp6 type 128
forward accept state established,related
forward drop state invalid
forward accept iif eth0 oif eth1
forward accept iif wg0 oif eth0
forward accept iif eth1 oif eth0 proto tcp to 10.1.0.2 dport 80
forward accept iif eth1 oif eth0 proto tcp to fd01::2 dport 80
```

- **One write to `/net/firewall` is one rule set.** It replaces all rules, or none if a line is wrong; a read from the same open
  file then names the line, which `fw` prints. A write that does not begin at offset 0 or does not end with a line end is refused, so
  that half a file never counts. Use `fw load`, as `cat` may divide a long file. What `fw show` prints can be loaded again. The counters
  begin at 0, and connections stay as long as a rule asks for a state.
- **Exempt from all rules**: the loopback, ARP, and the control traffic of net-srv itself. That is its DHCP client, neighbour
  discovery (ICMPv6 133 to 136 with hop limit 255), multicast listener messages, and the answers of `reject`. An interface without a
  rule still gets its address and finds its neighbours. Router advertisements therefore cannot be filtered on a host.
- **States**: `new` begins a connection or has had no answer yet, `established` belongs to one that was answered, `related` is an ICMP
  error about a packet of a known connection, `invalid` is the rest. TCP begins with a SYN only. Connections of this machine that are
  older than the rules are taken over. Those that a router already forwards before it has rules with states are `invalid`.
- **Lifetime** after the last packet: 30 s unanswered or half-open, 180 s UDP and others, 60 s ICMP echo and closed TCP, 5 min
  half-closed TCP, 24 h open TCP.
- **Memory**: the table grows up to 1/64 of the RAM, 112 bytes for each connection and 8 to 16 for the hash table on 64-bit machines.
  When it is full, unanswered attempts go first, oldest first, as long as they have more than an eighth of the entries, then the
  connections that have been silent for longest. The hash is SipHash with a random key.
- **TCP sequence numbers** have to fit the window that the other side has offered, with its scaling. Not checked: selective
  acknowledgements, timestamps, checksums of forwarded packets, the sequence number that an ICMP error quotes, and all sequence
  numbers of connections that were taken over or send fragmented segments. A reset counts as the end only at the expected place.
- **Fragments**: packets for this machine are filtered after they are put together. A router lets the first fragment decide for all
  and keeps earlier ones back until it arrives. The first has to hold the whole transport header (20 bytes of TCP), and no other may
  overlap it. Only the first one is counted.
- **IPv6 extension headers** are read up to the transport protocol. Packets with incomplete headers or a source route of type 0
  are dropped.
- Users can read the rules, but not the connections.

Cost of a small packet in net-srv's IP layer on the build host (`objs/test-firewall --bench`): nothing measurable without rules, 5 to 8 ns
with one rule, about 1.2 ns for each further one that does not match, and 35 to 45 ns more with connection tracking.

## 8. Tests

`scripts/test-wifi.cc` checks the Wi-Fi station on the host (command in its header).

`scripts/test.sh` covers one interface per architecture, USB ECM on all four USB controllers, RNDIS on xHCI, emulated NCM, ECM
and RNDIS adapters on xHCI and EHCI, TFTP boot,
and three cards on three networks. Routing was tested by hand with three guests (a - router - b): IPv4 and
IPv6, a smaller MTU on the far link, and TCP transfers with up to 5 % lost, 2 % duplicated and 5 % reordered
frames.

`scripts/test-wireguard.cc` checks the cryptography against the vectors of the RFCs, and handshakes, replay window and
cookies on the host (command in its header). `scripts/test-wireguard.py` runs a hub and two peers in QEMU, or with
`--linux` two krnl guests and a Linux guest with the kernel and modules of that name:

```sh
make ARCH=x86_64 INTERACTIVE=1 build/x86_64-efi/krnl.bzImage \
    build/x86_64/user/ext2_{cat,ping,sync,tcpdump,ifconfig,wg,nettest}.elf
python3 scripts/test-wireguard.py
python3 scripts/test-wireguard.py --linux /boot/vmlinuz-<version> --modules /lib/modules/<version>
```

`scripts/test-firewall.cc` checks the packet filter on the host (command in its header): the rule parser with random input, states,
lifetimes, fragments, extension headers, a flood, TCP transfers with loss and reordering, and altered packets.
`scripts/test-firewall.py` loads the two examples of section 7 in three guests (a - router - b):

```sh
make ARCH=x86_64 INTERACTIVE=1 build/x86_64-efi/krnl.bzImage \
    build/x86_64/user/ext2_{cat,ping,sync,tcpdump,ifconfig,wg,nettest,fw}.elf
python3 scripts/test-firewall.py
```

## Broadcom BCM5709 copper Ethernet

The bnx2 driver discovers all BCM5709 copper ports at boot. It loads code
into volatile memory on the NIC each time the controller resets. This does
not flash the adapter. The ext2 disk image and `deploy-nfs` install the three
files and Broadcom notice in `/lib/firmware/bnx2/`. The copies in this tree
come from Debian's firmware-bnx2 20250410-2 (linux-firmware). Keep the
[notice](../lib/firmware/bnx2/LICENSE) with any redistributed firmware.

For a self-contained boot image, pass `BNX2_FIRMWARE_DIR=lib/firmware/bnx2` to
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
