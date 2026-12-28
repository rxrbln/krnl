#!/boot/sh
# Run from a Rivr session with no disk tools on PATH. Never invoke power commands.
set -e
PATH=/boot
export PATH
for cmd in ps top uptime dmesg clear free mounts svc lsdrv ticks id whoami reboot poweroff halt shutdown; do
    command -v "$cmd" || exit 1
done
ps | grep init
case "$(top -b -n 1)" in *'Tasks: '[1-9]*) ;; *) exit 1 ;; esac
uptime | grep 'load average'
free | grep 'total_pages='
mounts | grep '/dev/tty '
svc | grep 'cons-srv'
id | grep 'uid='
whoami
ticks
lsdrv
echo 'PASS boot commands'
