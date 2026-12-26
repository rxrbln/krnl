#!/bin/sh
# Builds and runs the host test of the Adreno ir3 encoder/decoder: run_ir3_isa.sh [--mesa]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

# --mesa also builds Mesa's isaspec decoder (MESA=~/src/mesa) into objs/ir3/mesa and compares texts.
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p objs/ir3-test
. scripts/host-objs.sh
export IR3_FLAGS="-std=c++20 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -Iinclude -Iuser -Igpu -I."
srcs="gpu/drivers/qcom-adreno/ir3_isa.cc gpu/drivers/qcom-adreno/test/ir3_isa_test.cc"
objs=""
for f in $srcs; do
    host_obj "$f" ${CXX:-g++} $IR3_FLAGS
    objs="$objs $host_o"
done
host_wait || exit 1
bin=objs/ir3-test/ir3_isa_test
rm -f $bin
${CXX:-g++} -fsanitize=address,undefined $objs -o $bin || exit 1
# Golden words of Mesa's disassembler test, from a local Mesa tree only
G=${MESA:-$HOME/src/mesa}/src/freedreno/ir3/tests/disasm.c
if [ -f "$G" ]; then export IR3_GOLDEN=$G; else echo "no $G: golden words skipped"; fi
[ "$1" = "--mesa" ] || exec $bin

$bin || exit 1
# Mesa reference decoder, generated from its ISA XML into objs/ir3/mesa
M=${MESA:-$HOME/src/mesa}
O=objs/ir3/mesa
mkdir -p $O
if [ ! -x $O/mesa_disasm ] || [ -n "$(find $M/src/freedreno/isa $M/src/compiler/isaspec -newer $O/mesa_disasm -type f 2>/dev/null | head -n 1)" ] || [ "$0" -nt $O/mesa_disasm ]; then
    rm -f $O/*.o $O/mesa_disasm
    ( cd $M/src/freedreno/isa && python3 -I -c 'import sys, runpy; d = sys.argv[1]; sys.path.insert(0, d); sys.argv = ["decode.py"] + sys.argv[2:]; runpy.run_path(d + "/decode.py", run_name="__main__")' \
        $M/src/compiler/isaspec --xml ir3.xml --out-c "$OLDPWD/$O/ir3-isa.c" --out-h "$OLDPWD/$O/ir3-isa.h" ) || exit 1
    cat > $O/drv.c <<'EOT'
/* Reads "gpu_id hex64" lines, prints Mesa's disassembly of each word on one line */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "ir3-isa.h"

static void no_match(FILE *out, const BITSET_WORD *bitset, size_t size)
{
    (void)size;
    fprintf(out, "raw 0x%08X%08X", bitset[1], bitset[0]);
}

int main(void)
{
    unsigned gpu;
    uint64_t w;
    static char buf[4096];
    while (scanf("%u %" SCNx64, &gpu, &w) == 2) {
        uint32_t code[2] = {(uint32_t)w, (uint32_t)(w >> 32)};
        FILE *f = fmemopen(buf, sizeof(buf), "w");
        memset(buf, 0, sizeof(buf));
        struct isa_decode_options o = {.gpu_id = gpu, .show_errors = true, .no_match_cb = no_match};
        ir3_isa_disasm(code, 8, f, &o);
        fclose(f);
        size_t n = strlen(buf);
        while (n && (buf[n - 1] == '\n' || buf[n - 1] == ' '))
            buf[--n] = 0;
        for (char *p = buf; *p; p++)
            if (*p == '\n')
                *p = ' ';
        printf("%s\n", buf);
    }
    return 0;
}
EOT
    cat > $O/stubs.c <<'EOT'
/* Replaces u_cpu_detect.c and u_printf.c, which the decoder only needs for these symbols */
#include <stdarg.h>
#include <stdio.h>
#include "util/u_cpu_detect.h"
#include "util/u_printf.h"

struct _util_cpu_caps_state_t _util_cpu_caps_state = {.detect_done = 1};

void _util_cpu_detect_once(void)
{
}

size_t u_printf_length(const char *fmt, va_list untouched_args)
{
    va_list args;
    va_copy(args, untouched_args);
    int n = vsnprintf(NULL, 0, fmt, args);
    va_end(args);
    return n < 0 ? 0 : (size_t)n;
}
EOT
    MFLAGS="-O1 -w -DUTIL_ARCH_LITTLE_ENDIAN=1 -DUTIL_ARCH_BIG_ENDIAN=0 -DHAVE_PTHREAD=1 -DHAVE_ENDIAN_H -D_GNU_SOURCE -I$O -I$M/src -I$M/include -I$M/src/compiler/isaspec -I$M/src/freedreno/isa"
    for f in $O/ir3-isa.c $M/src/compiler/isaspec/isaspec.c $O/drv.c $O/stubs.c $M/src/util/half_float.c $M/src/util/hash_table.c $M/src/util/ralloc.c $M/src/util/softfloat.c; do
        ${CC:-gcc} $MFLAGS -c $f -o $O/$(basename $f .c).o || exit 1
    done
    ${CC:-gcc} $O/*.o -lm -o $O/mesa_disasm || exit 1
    rm -f $O/*.o $O/ir3-isa.c
fi
$bin --emit objs/ir3/words.txt && $O/mesa_disasm < objs/ir3/words.txt > objs/ir3/mesa.txt && $bin --compare objs/ir3/words.txt objs/ir3/mesa.txt
rc=$?
rm -f objs/ir3/words.txt objs/ir3/mesa.txt
exit $rc
