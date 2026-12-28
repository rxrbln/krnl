# Wi-Fi bring-up and performance troubleshooting

Start with the first stage that fails and save its evidence before resetting
the radio. A visible access point proves reception on one channel. A
successful association still leaves key installation, data delivery and IP
configuration to test.

## First capture

Keep a local console or independent management link. Restarting `net-srv`
can take down Ethernet too. Record the kernel and rivr revisions, boot
method, PCI or USB IDs, device revision, firmware filename and version,
antenna configuration and access point (AP) settings. Record whether the
failure follows a cold boot, warm boot, reconnect or S3.

Run these on krnl. Substitute the actual interface name. Skip the wireless
status file if the interface is missing.

```sh
cat /dev/drivers
cat /dev/pci
cat /dev/usb
cat /dev/iommu
cat /dev/net/interfaces
cat /dev/net/wlan0/status
cat /dev/net/route
cat /dev/net/stats
dmesg
```

Save copies off the target at idle, immediately after joining, during
traffic and at the first failure. Record timestamps and compare counter
deltas within one association. A firmware reload can reset counters.
Remove credentials, SSIDs, MAC addresses and identifying network details
before sharing logs. Never log key material.

## Find the first broken stage

| Observation | Next check |
|---|---|
| No device on the bus | Check firmware setup, slot power and upstream bridge or USB enumeration. Compare with a known working boot on the same machine. |
| Device present, no wireless interface | Match the ID in [driver probing](../net/drivers/probe.cc). Check firmware lookup, hardware revision, calibration, DMA allocation, firmware startup and the first failing command in `dmesg`. |
| Interface exists, scan empty | Check `radio`, the physical switch, allowed channel list, antenna chains and RX queue progress. Compare with a known nearby AP on an allowed channel. |
| AP visible, `auth` or `assoc` stalls | Compare `tx_mgmt` and `rx_mgmt` deltas with the AP log. Check BSSID selection, response status, supported rates and advertised capabilities. |
| `handshake` stalls | Record the last handshake stage, `error`, key installation result and firmware command completion. Check AP security settings and randomness availability. |
| `connected`, no useful traffic | Separate protected unicast, broadcast, ARP, DHCP, routing and DNS. Test the gateway by address before a hostname. Check both directions. |
| Works briefly, then times out | Identify the earliest firmware error, stalled queue, beacon loss or lost interrupt. Subsequent command timeouts may be consequences. |
| Fast after joining, slow after wake | Compare firmware state, association, key counters, negotiated width and first successful I/O before and after wake. See [S3 checks](power-management.md#checking-drivers-after-s3). |

The [status formatter](../net/net-srv/files.cc) defines the common fields.
The radio supplies `hw_diag`. Decode it with the matching driver revision.
The [station](../net/wifi/wifi.cc) drives frames directly on some cards and
delegates joining to firmware on others. Check `WifiRadio` and `fullmac`
in [wifi.h](../net/wifi/wifi.h) before deciding where to instrument.

## Probe, scan and join

**Device discovery and AP scanning are separate operations.** If firmware
became available after probe, the [Intel example](networking.md#intel-wireless-ac-8265)
shows how to rescan a PCI function. Use its actual address. A network-mounted
firmware file is unavailable at boot if the missing radio is the only route
to that mount.

For example, the Intel 7260 loads INIT firmware, reads NVM and collects
calibration before loading regular firmware. Look for both `7260 ALIVE INIT`
and `7260 ALIVE REGULAR`. If only the first appears, inspect the reset,
second firmware load and calibration handoff. Check the actual loaded API
against [firmware parsing](../net/drivers/intel-wifi/fw.cc) and
[PCIe transport](../net/drivers/intel-wifi/trans_pcie.cc). Other families
have different startup sequences. The AR9280 uses EEPROM configuration
without a firmware image.

On a disconnected interface with its radio enabled, request a scan.

```sh
echo scan > /dev/net/wlan0/ctl
cat /dev/net/wlan0/status
cat /dev/net/wlan0/scan
```

Repeat the reads after `scanning` ends. In `WifiSta::start_scan` an already
connected station returns success without starting a new scan. A successful
write can therefore leave old results in place. Avoid disconnecting the
only management path. Use the [connection commands](networking.md#5-wi-fi)
locally and keep credentials out of transcripts.

For a missing 5 GHz network, compare the AP's primary channel with the
card's regulatory channel list. Passive scanning needs time to hear a
beacon. For a dual-band SSID, record the selected BSSID privately and
check `freq`, `channel`, `band` and `rssi` after each join. A different
AP on the same SSID can invalidate a comparison. Respect the board's
channel and transmit-power limits.

**Band and generation are independent.** A Dell with an Intel 2915ABG
moved from 20.52 to 23.21 Mbit/s download when switched from 2.4 GHz to
5 GHz channel 149. All six 16 MiB transfers completed. It joined using
802.11a. A search for VHT or aggregation on that hardware would have
missed the actual limit.

## Check encryption and the receive filter

`cipher=ccmp` describes the negotiated cipher. To establish hardware use,
compare driver submission and verification counters during a known
bidirectional transfer. Check the first protected frames after joining
and repeat after reconnect. Record group and unicast results separately.

- For the 7260 with API 17, inspect `ccmp_tx`, `ccmp_rx`, `bad` and
  `sw`. Earlier APIs use software CCMP. Group traffic can legitimately
  take a different path from pairwise traffic.
- When `rx_crypto_err` is nonzero, compare `rx_replay_group`,
  `replay_unicast`, `invalid_group`, `invalid_unicast` and `rx_group_ok`.
  The total can also include handshake errors. Compare changes during
  idle, local unicast and unrelated traffic on the same AP.
- Trace `install_key`, `handle_data` and receive reordering. Check the
  driver's reported length, decryption result and which headers or
  trailers firmware removed. Preserve integrity and replay checks.
  Diagnose failures with counters and metadata.

**Intel 7260 case.** While the laptop was idle, another station's transfer
triggered 791 rejected unicast frames addressed to other devices, then a
firmware error (`0x82000000`). RX stopped before commands timed out.
The useful control was to keep the test station idle and vary traffic
from the other station. Inspect [receive filter transitions](../net/drivers/intel-wifi/mvm_mld.cc)
during scan, association and normal data reception. A scan filter left
active after joining can admit unrelated traffic.

After the filter change, the laptop survived two rounds of competing
traffic, a disconnect and rejoin, and 16 transfer pairs. There were zero
invalid unicast frames and two group validation errors. The remaining
group errors were tracked separately. This interrupt value alone does
not identify a filter problem on another card.

## Separate link rate from delivered throughput

Use a wired peer on the AP's LAN. Keep the AP, location, power source,
MTU, payload, peer and stream count fixed. Verify the route in each
direction and check that the wireless interface counters move. A wired
management connection can accidentally carry the benchmark.

1. Record a short transfer immediately after joining, then several longer
   transfers in each direction. Label download and upload from the
   wireless station's perspective. Keep failed and partial runs.
2. Time delivery to the receiver. Calculate Mbit/s as
   `received_bytes * 8 / elapsed_seconds / 1000000`. Verify byte count,
   payload integrity and clean completion independently. Use memory-backed
   data to remove disk speed from the comparison.
3. Report the median and range with sample count. Record signal, width,
   spatial streams, rate changes, retries, aggregation, drops and busy CPU
   frequency over the same interval. Check [CPU scaling](power-management.md#cpu-speed)
   when several links plateau at similar rates.
4. If one stream stalls, try multiple streams with the same total bytes
   and verify the reassembled output. Repeat over Ethernet with the same
   peer. This helps isolate shared sender, network and TCP limitations.

**Intel 8265 case.** A roughly 33 MB image transferred at a median of
85 Mbit/s with one stream and 169 Mbit/s with four, including reassembly
and verification. Similar stalls appeared on USB Ethernet. This justified
investigating the shared path before changing radio settings. Report the
single-stream result even when parallel transfers are faster.

### Prove rate control and aggregation are active

- Check the association response, WMM, width and spatial stream limits.
  For the 7260 and 8265, `VHT80 nss=2` describes negotiated capability.
  Compare `tx_rate` with `txphy`, `rxphy` and `rx80` under load. A
  firmware report may describe the initial rate in a retry series.
- Separate A-MSDU (multiple payloads inside one MPDU) from A-MPDU
  (multiple MPDUs transmitted together). Check the Block Ack agreement
  for the traffic identifier and direction carrying the transfer.
- On these Intel drivers, `ba=TR` means both directions have agreements.
  During bulk upload look for increasing `ampdu` and `ack`. During
  download inspect `reorder` and RX progress. Track `tx_amsdu` and
  `rx_amsdu` separately. A few pings may never fill a batch.
- For stalls after enabling aggregation, compare the negotiated window,
  outstanding descriptors, completion bitmap, missing sequence numbers
  and reorder timeout. Check that management traffic and TCP ACKs still
  make progress. Trace `ba_receive`, `ba_advance` and `receive_amsdu`
  in the station and [Intel rate selection](../net/drivers/intel-wifi/rate_8265.h)
  where applicable.

**RTL8822CE case.** A test build on 5 GHz channel 149 negotiated VHT80
with two streams and reported up to 650 Mbit/s TX PHY. Firmware rate
reports changed during traffic and thousands of Block Ack reports
acknowledged multiple frames. Across ten verified 32 MiB transfers per
direction, median download was 294 Mbit/s and median upload was 186 Mbit/s.
Peak upload reached 266 Mbit/s. A single peak would have hidden the
variation.

A faster initial rate improved the first 4 MiB upload from 42 to 157
Mbit/s, while the median of five longer uploads fell from 204 to 159
Mbit/s. Keep startup and sustained performance separate. On builds with
this driver, compare `reports`, `changes` and `multi_ack` deltas with
`aes_tx`, `aes_rx` and `rejected`. These names are driver-specific.

## Recovery and regression checks

Before restarting a service, save the first failure, command and RX/TX
queue positions, service PID and firmware log. Compare an ordinary
disconnect and rejoin with a radio restart and a wake from S3. Record
time to association, DHCP and the first verified transfer separately.
An old IP address can remain visible while the link is down.

For drivers implementing restart, follow `WifiSta::recover_radio`.
Check that the transport stops DMA before reusing buffers, old aggregation
and key state are cleared, and a fresh join respects `auto_reconnect`.
Repeated failures can hit the station's three-attempt recovery window
of one minute. Avoid restarting the service while measuring that delay.

In a recovery experiment across AX200, 8265 and 7260 adapters, ten injected
faults and one genuine reassociation failure were followed by successful
transfers. Recovery typically took 6–8 seconds. These are historical
observations, not a timeout specification.

Run these tests on the **build host** from the source root. They cover the
shared station, Intel firmware parsing and IPW firmware notifications.

```sh
set -e
mkdir -p build
g++ -std=c++20 -O2 -Wall -Wextra -Werror -DKRNL_WIFI_HOST_TEST -Iinclude -Inet \
    scripts/test-wifi.cc net/wifi/crypto.cc net/wifi/wifi.cc -o build/test-wifi
build/test-wifi
for test in iwl-firmware ipw
do
    g++ -std=c++20 -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections \
        -Iinclude -Iuser -Inet "scripts/test-$test.cc" -o "build/test-$test"
    "build/test-$test"
done
```

On hardware, repeat with a fresh join, competing traffic, a second join
and an idle interval. Test both bands when supported. Include a sustained
upload and download after recovery. Record what remained untested.

### Handoff template

```text
Build, device ID and revision, radio driver, firmware API and boot path
AP configuration, band, primary channel, width, streams, signal and cipher
First failed stage, earliest error and counter deltas, before any restart
Peer path, payload bytes, stream count, direction, integrity and elapsed time
Short transfer, sustained range and median, rate reports and Block Ack deltas
One change, control result, reconnect and recovery results, remaining unknowns
Sanitized log and patch locations
```
