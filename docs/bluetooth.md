# Bluetooth bonds

Graphical and interactive boots start `bt-srv` when USB enumeration finds
a Bluetooth interface.

Run control commands as root. After pairing, check the bond list with
`cat /dev/bt/hci0/devices`. Use `echo unpair <address> > /dev/bt/hci0/ctl`
with the peer address substituted to remove its Classic and LE keys. Unpair
before replacing a lost Classic key on the other device.

The service saves up to 16 bonds per local adapter in
`/etc/bt-<adapter-address>.bonds`. The file contains the keys in plaintext.
Keep the directory under root control and the file owned by root with mode
0600. The service rejects symbolic links, extra hard links, invalid records
and files belonging to a different adapter. Check the kernel log for load
or write errors. A RAM root retains bonds across service restarts only.
Boot with a writable disk root to keep them across reboots.

The last selected bonded Classic profile can reconnect when its peer
initiates a connection. The adapter listens for pages without advertising
itself in inquiry results. The service accepts the selected peer and waits
for encryption before opening the profile. It does not repeatedly page
devices that are turned off. LE bonds are reused by the pair command on
an established LE connection. LE discovery and connection remain manual.
