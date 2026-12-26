# Sourced from the top directory by the host test scripts.
# host_obj <source> <compiler> <flags...> sets host_o to the source's object in the shared cache and builds it with
# host_job when it is stale; host_wait then fails on a failed compile. The cache has two levels:
#   objs/host-common/<hash>/<source>.o and .d  hash: sha1 of the compiler (path and -v) and all flags, include
#       directories and defines too; current when no file of the .d is newer than the .d itself, which takes the time
#       its preprocessing started, so a header edited during a build or by another rig counts as changed
#   objs/host-common/pp/<sum>.o  sum: sha1 of compiler, flags without include directories and the preprocessed
#       text; hard linked into the first level, so rigs that differ only by shadow directories a source does not
#       use share its object
# A stale object is rebuilt under flock: preprocessed (cheap), linked from pp or compiled, then moved in by rename; a
# failed compile leaves no object. host_stale <object> is the plain -MD check of scripts without the cache.
#   sh scripts/host-objs.sh prune [days]   removes hash directories not used for days (default 14), pp objects no
#                                          hash directory links and not used for days, temporary files of aborts
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
command -v host_job > /dev/null 2>&1 || . scripts/host-jobs.sh
host_cache=objs/host-common
host_key_last="" host_cc="" host_used="" host_seq=0

host_stale() {
    if [ -f "$1" ] && [ -f "${1%.o}.d" ]; then
        for dep in $(sed -e 's/^[^:]*://' -e 's/\\$//' "${1%.o}.d"); do
            [ -f "$dep" ] && [ ! "$dep" -nt "$1" ] || { rm -f "$1" "${1%.o}.d"; return 0; }
        done
        return 1
    fi
    rm -f "$1" "${1%.o}.d"
}

host_fresh() {
    [ -f "$1" ] && [ -f "${1%.o}.d" ] || return 1
    for dep in $(sed -e 's/^[^:]*://' -e 's/\\$//' "${1%.o}.d"); do
        [ -f "$dep" ] && [ ! "$dep" -nt "${1%.o}.d" ] || return 1
    done
}

host_sum() { sha1sum | cut -c1-40; }

# the arguments without include directories, one per line
host_noinc() {
    skip=0
    for a do
        if [ $skip = 1 ]; then skip=0; continue; fi
        case $a in
        -I | -isystem | -iquote | -idirafter) skip=1 ;;
        -I* | -isystem* | -iquote* | -idirafter*) ;;
        *) printf '%s\n' "$a" ;;
        esac
    done
}

host_obj() {
    host_src=$1
    shift
    for a do
        shift
        case $a in -MD | -MMD) ;; *) set -- "$@" "$a" ;; esac
    done
    host_key=$(printf '%s\n' "$@")
    if [ "$host_key" != "$host_key_last" ]; then
        if [ "$1" != "$host_cc" ]; then
            host_cc=$1
            host_ccid="$(command -v "$1") $("$1" -v 2>&1)"
        fi
        host_h=$(printf '%s\n%s\n' "$host_ccid" "$host_key" | host_sum | cut -c1-16)
        host_pk=$({ printf '%s\n' "$host_ccid"; host_noinc "$@"; } | host_sum)
        host_key_last=$host_key
    fi
    case $host_src in
    /* | ../* | */../*) host_o=$host_cache/$host_h/_ext/$(echo "$host_src" | sed -e 's|\.\./|__/|g' -e 's|^/||').o ;;
    *) host_o=$host_cache/$host_h/$host_src.o ;;
    esac
    case " $host_used " in
    *" $host_h "*) ;;
    *)
        mkdir -p "$host_cache/pp" "$host_cache/$host_h" && touch "$host_cache/$host_h/.used" || { host_failed=1; return 1; }
        [ -f "$host_cache/$host_h/flags" ] || printf '%s\n' "$host_key" > "$host_cache/$host_h/flags"
        host_used="$host_used $host_h"
        ;;
    esac
    host_fresh "$host_o" && return 0
    mkdir -p "${host_o%/*}" || { host_failed=1; return 1; }
    host_seq=$((host_seq + 1))
    host_job host_build "$host_o" "$host_src" "$host_pk" "$host_seq" "$@"
}

host_lock() { # fd: waits for the lock of the file open on it, when flock exists
    command -v flock > /dev/null 2>&1 || return 0
    flock "$1"
}

# object source flag-sum sequence compiler flags...; runs as a host_job
host_build() { { host_lock 9 && host_build_locked "$@"; } 9> "$1.lock"; }
host_build_locked() {
    o=$1 src=$2 pk=$3 t=${1%.o}.$$-$4.tmp
    shift 4
    host_fresh "$o" && return 0
    r=1
    if touch "$t.stamp" && "$@" -E -MD -MF "$t.d" -MT "$o" "$src" -o "$t.i" 2> "$t.err"; then
        c=$({ echo "$pk"; cat "$t.i"; } | host_sum)
        host_pp "$host_cache/pp/$c.o" "$t" "$c" "$pk" "$src" "$@" && { [ "$t.o" -ef "$o" ] || mv -f "$t.o" "$o"; } &&
            touch -r "$t.stamp" "$t.d" && mv -f "$t.d" "${o%.o}.d" && r=0
    else
        cat "$t.err" >&2
    fi
    [ $r = 0 ] || rm -f "$o" "${o%.o}.d"
    rm -f "$t.stamp" "$t.i" "$t.d" "$t.err" "$t.o" "$t.c.o"
    return $r
}

# pp-object temp sum flag-sum source compiler flags...: links or compiles the object of the hashed text to temp.o
host_pp() { { host_lock 8 && host_pp_locked "$@"; } 8> "${1%.o}.lock"; }
host_pp_locked() {
    p=$1 c=$3
    shift 5
    if ln -f "$p" "$t.o" 2> /dev/null; then
        touch "$p"
        return 0
    fi
    "$@" -c "$src" -o "$t.c.o" || return 1
    # the source may have changed during the compile: only an object of the hashed text goes to pp
    if "$@" -E "$src" -o "$t.i" 2> /dev/null && [ "$({ echo "$pk"; cat "$t.i"; } | host_sum)" = "$c" ]; then
        mv -f "$t.c.o" "$p" && ln -f "$p" "$t.o"
    else
        mv -f "$t.c.o" "$t.o"
    fi
}

case $0 in
*host-objs.sh)
    cd "$(dirname "$0")/.." || exit 1
    [ "$1" = prune ] || { echo "usage: $0 prune [days]" >&2; exit 2; }
    days=${2:-14}
    for d in $host_cache/*/; do
        d=${d%/}
        [ -d "$d" ] && [ "${d##*/}" != pp ] || continue
        [ -n "$(find "$d/.used" -mtime -"$days" 2> /dev/null)" ] || rm -rf "$d"
    done
    [ -d $host_cache/pp ] || exit 0
    find $host_cache/pp -name '*.o' -links 1 -mtime +"$days" | while read -r p; do rm -f "$p" "${p%.o}.lock"; done
    find $host_cache/pp -name '*.lock' -mtime +"$days" | while read -r l; do [ -f "${l%.lock}.o" ] || rm -f "$l"; done
    find $host_cache -name '*.tmp.*' -mmin +60 -exec rm -f {} +
    ;;
esac
