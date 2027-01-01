# Remote Login (`rshd`) on Real Hardware

`rshd` serves password-protected telnet logins to the interactive `sh`. Design notes:
DESIGN.md §31.

## 1. Kernel command line

init starts rshd at boot, with the password `test` unless the boot loader passes another one. Set a password of your own,
or turn it off, on every network that others can reach:

```
rshd.password=<secret> [rshd.port=<port>] [rshd.login]
rshd.disable
```

- The default port is 2323. The password ends at the first space and must be shorter than 128 bytes.
- `rshd.login` asks for a user and that user's own password instead of the shared one, see section 4.
- With `rshd.disable` init does not start it.
- All architectures but mips64 pass a command line to `/proc/cmdline`. Outside x86 it is `bootargs` in `/chosen`; on x86:

| Boot path | How to pass it |
|-----------|----------------|
| UEFI shell | `fs0:\EFI\BOOT\BOOTX64.EFI rshd.password=secret` (the load options) |
| UEFI boot entry | `efibootmgr -c -d /dev/sdX -p 1 -L krnl -l '\EFI\BOOT\BOOTX64.EFI' -u 'rshd.password=secret'` |
| GRUB, x86_64 bzImage | `linux /krnl.bzImage rshd.password=secret` (32-bit Linux boot protocol) or `linux16` |
| GRUB, x86 (32-bit) | `multiboot /krnl.elf rshd.password=secret` |
| QEMU | `-kernel build/x86_64-efi/krnl.bzImage -append "rshd.password=secret"` |

The real-mode bzImage setup path (SeaBIOS/QEMU `-kernel`, GRUB `linux16`) copies at most 127
characters. The UEFI, boot-protocol and Multiboot paths take up to 255.

init starts `sshd` (port 22, `sshd.port=`) for `root` with `sshd.password=`, or else `rshd.password=`, or else the same password `test`.
If there is a file `/etc/ssh/authorized_keys` and no password is passed, only these keys log in. With `/etc/shadow` or `sshd.login`
every user has their own password. `sshd.disable` turns it off.

## 2. Network

- net-srv takes its address from DHCP (`cat /dev/net/ip` shows it). The board must be
  reachable from the client: same LAN, or a route through the gateway.
- Accepted connections answer the peer's MAC directly, so clients on the local segment work without
  going through the router.
- `/proc/svc` lists `rshd:#<pid>` while it runs.

## 3. Log in

```
$ telnet 192.168.1.50 2323
krnl - krnl 0.16 (planB multi-server microkernel)

Password:
krnl sh (type 'help' or 'exit')
$ ls
```

- `nc 192.168.1.50 2323` works as well. nc prints the 6 telnet negotiation bytes as noise, and the
  password is echoed locally.
- `exit` or `Ctrl-D` on an empty line ends the session. `Ctrl-C` interrupts the foreground program.
- Arrow keys, history and tab completion work as on the console.
- Three wrong passwords close the connection; each failure costs 2 s. An idle login prompt times out
  after 60 s.
- The console log shows `[rshd] login from <addr>!<port> pty=N sh=#PID`,
  `[rshd] login failed from ...` and the session end.

### Reaching other machines through ssh

`ssh -L 8080:intranet:80 user@server` passes connections to port 8080 of krnl on to port 80 of `intranet`, as the server
sees it, while the session runs; with `-N` there is no session. Only programs on krnl reach the port, `-L '*:8080:intranet:80'`
opens it to the network. `sshd` of krnl does not serve forwarding, so the server has to be another one.

## 4. Security

- Telnet is clear text: password and session can be read on the wire. Use it on trusted networks only.
- Only uid 0 can read the password from `/proc/cmdline`.
- With `rshd.login` on the kernel command line, `login` asks for a user of `/etc/passwd` and the password in `/etc/shadow`
  instead, and users other than root get no capabilities ([users.md](users.md)).
- A login shell with the shared password has the same capabilities as the console sh (`kCapSuper | kCapHwCtl | kCapSpawn | kCapBind`). A
  remote login is therefore equivalent to a shell of root on the console, also where the console asks for a user.
- `echo stop rshd > /proc/svc` turns remote login off until the next boot or `start rshd` and hangs up
  the open sessions.

## 5. Troubleshooting

- No banner: check `/proc/svc` for `rshd`, `cat /proc/cmdline` for the parameter, and the boot log for
  `[rshd] remote login on tcp port N`. `cannot announce tcp port` means another listener owns the port.
- Banner but no prompt after the password: the system ran out of tasks (32) or of fds in rshd
  (16, about 6 sessions). The client gets `rshd: cannot start sh` or a refused connection.
- A session that hangs on output: `cat /dev/net/tcp/N/ctl` shows the peer's window (`wnd`) and the bytes
  waiting (`queued`).

## 6. Host test

`scripts/rshd-e2e.cc` checks a running guest end to end. Boot QEMU with
`-append "rshd.password=s3cret-pw"` and `-netdev user,id=net0,hostfwd=tcp:127.0.0.1:2323-:2323`, then:

```
g++ -O2 -std=c++20 -o rshd-e2e scripts/rshd-e2e.cc
./rshd-e2e 2323 s3cret-pw
```
