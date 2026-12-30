# Detachable terminals

On a krnl disk image with Rivr tools, run `tmux new -s work` at an interactive
shell. Start a command, press **Ctrl-b**, release both keys, then press **d**.
The outer shell returns. The pane shells and their jobs keep running even if
you log out. Log in as the same user on another terminal and run
`tmux attach -t work` to resume.

| Command | Action |
| --- | --- |
| `tmux` | Start session `0` |
| `tmux new -d -s build` | Start a shell without attaching |
| `tmux ls` | Show this user's attached and detached sessions |
| `tmux a -t build` | Attach to `build` |
| `tmux kill-session -t build` | End the session, including remaining jobs |

Names are unique per UID. Use 1–63 UTF-8 bytes without spaces, controls or
slashes. The names `.` and `..` are reserved. The default target is `0`.
One client can attach at a time. A lost connection releases the client once
the terminal reports the hangup. Sessions live in memory until their last
pane exits, they are killed, or the machine shuts down.

After **Ctrl-b**, use **%** or **"** to split, **o** to select the next pane,
**c** to make a window, **n** or **p** to change windows, and **x** or **&**
to close the current pane or window. Press **Ctrl-b** twice to send a literal
Ctrl-b. Resizing relays the new dimensions to the panes and can crop the grid. Use
`-x cols -y rows` at creation to keep a fixed size.

For example, `tmux new -d -s run -- /bin/sh -c 'make; exec /bin/sh'` leaves
a shell open after the command finishes. Without that shell the session ends
when the command exits. With redirected input or output, creation without
`-d` retains the noninteractive screen snapshot mode.

## Direct serial TTYs

Like GNU `screen`, `tmux` can attach directly to a `/dev/` serial port without
an external bridge program:

```sh
tmux /dev/ttyUSB0                      # 115200 8N1 raw (default)
tmux /dev/ttyUSB0 9600                 # explicit baud rate
tmux /dev/ttyS0 38400,7e1              # baud + compact data/parity/stop
tmux /dev/ttyUSB0 115200,cs8,-parenb,-cstopb  # GNU screen style tokens
tmux new -s com -n dev0 /dev/ttyUSB0 115200   # detachable session with scrollback
```

Press **Ctrl-b**, then **B** to transmit a 250 ms serial break on the active
serial pane. Creating new windows (`Ctrl-b c`) or splits (`Ctrl-b %` / `"`)
alongside a serial pane opens a normal local shell.

## Scrollback

Press **Ctrl-b**, then **[** to browse the active pane. The status bar shows
the distance from live output and the number of saved lines. For example,
`[scroll 30/120]` means you are 30 lines above the bottom.

| Keys | Action |
| --- | --- |
| ↑ / ↓ or `k` / `j` | Move one line up or down |
| Page Up / Page Down or `b` / `f` | Move one page with one line of overlap |
| Home / End or `g` / `G` | Jump to the oldest or newest line |
| `q`, Enter or Ctrl-c | Return to live input |

Each pane keeps up to 2,000 lines plus the visible screen. Jobs keep running
while you browse. The view stays anchored until those lines expire. Detach
and reattach preserve the position. Saved lines retain their original width
and are clipped on narrower terminals. Closing a pane discards its history.

## Implementation and testing

The session server owns the pane masters and drains them while detached.
It uses `kForkSession` so that its exit also ends and reaps remaining
descendants. A nested session gets its own lifetime. The attaching client
handles raw mode, the alternate screen and window size changes.

The console server resolves named PTYs by the caller's UID. Opening
`/dev/pts/host/NAME` reserves the master and `/dev/pts/join/NAME` acquires
the exclusive raw slave. Closing the slave discards pending transport data.
The directory `/dev/pts/sessions` lists active names. Reads of
`/dev/pts/ctrl/NAME` return a native u32 connection generation (2 or higher),
1 while detached, 0 during shutdown, then EOF. Write `detach` to disconnect
the slave or `hangup` to stop the server.

Run `python3 scripts/test-tmux.py` from the krnl checkout with the matching
Rivr submodule, the x86-64 build tools, QEMU, OpenSSL and e2fsprogs. It builds
an interactive guest, uses a disposable disk and tests serial and Telnet
clients, UID separation, resize, redraw, scrollback, job progress and process cleanup.
