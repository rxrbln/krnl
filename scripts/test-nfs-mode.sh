#!/boot/sh
# On a read-only test export, put three copies of krnl uptime in /bin
# named remotetime (0755), plain (0644) and zero (0000).
# Run with a Rivr shell that requests kStatMode.
set -e
PATH=/nfs/bin
export PATH
command -v remotetime || exit 1
remotetime
if command -v plain || command -v zero; then
    echo 'unexpected executable on NFS'
    exit 1
fi
echo 'PASS NFS command lookup'
