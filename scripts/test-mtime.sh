#!/boot/sh
# Run with Rivr stat built with kStatMtime. Pass the path to rm if it is outside PATH.
set -eu
file=/tmp/mtime-$$
remove=${1:-rm}
trap '"$remove" -f "$file"' EXIT
(echo first > "$file")
first=$(stat -c %Y "$file")
[ "$first" -gt 0 ]
[ "$(stat -c %Y /boot/sh)" -gt 0 ]
echo 'PASS file modification times'
