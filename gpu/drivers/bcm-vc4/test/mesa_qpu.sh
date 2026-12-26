# Sourced by the run scripts: builds the QPU encoder and validator of a Mesa tree for the comparison with ours
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
mesa=${MESA_DIR:-$HOME/src/mesa}
mesa_flags= mesa_objs=
if [ -f "$mesa/src/gallium/drivers/vc4/vc4_qpu.c" ]; then
    mkdir -p objs/bcm-vc4-mesa
    # What the three files need of the compiler context and of the log
    cat > objs/bcm-vc4-mesa/stub.h <<'STUB'
#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include "util/macros.h"
#include "util/ralloc.h"
struct vc4_compile { uint64_t *qpu_insts; uint32_t qpu_inst_count, qpu_inst_size; };
STUB
    cat > objs/bcm-vc4-mesa/stub.c <<'STUB'
#include <stdarg.h>
#include <stdio.h>
#include "util/log.h"
#include "util/ralloc.h"
struct log_stream *_mesa_log_stream_create(enum mesa_log_level level, const char *tag) { (void)level, (void)tag; return NULL; }
void mesa_log_stream_destroy(struct log_stream *s) { (void)s; }
void mesa_log_stream_printf(struct log_stream *s, const char *f, ...) { (void)s; va_list a; va_start(a, f); vfprintf(stderr, f, a); va_end(a); }
void mesa_log(enum mesa_log_level l, const char *t, const char *f, ...) { (void)l, (void)t; va_list a; va_start(a, f); vfprintf(stderr, f, a); va_end(a); }
void *reralloc_array_size(const void *c, void *p, size_t s, unsigned n) { (void)c; return realloc(p, s * n); }
STUB
    for f in $mesa/src/gallium/drivers/vc4/vc4_qpu.c $mesa/src/gallium/drivers/vc4/vc4_qpu_disasm.c \
        $mesa/src/gallium/drivers/vc4/vc4_qpu_validate.c objs/bcm-vc4-mesa/stub.c; do
        o=objs/bcm-vc4-mesa/$(basename $f .c).o
        ${CC:-gcc} -std=gnu11 -O1 -w -DVC4_QIR_H -DMESA_DEBUG=1 -DHAVE_STRUCT_TIMESPEC -DUTIL_ARCH_LITTLE_ENDIAN=1 -DUTIL_ARCH_BIG_ENDIAN=0 \
            -include objs/bcm-vc4-mesa/stub.h -I$mesa/src -I$mesa/include -c $f -o $o || exit 1
        mesa_objs="$mesa_objs $o"
    done
    mesa_flags="-DVC4_MESA_CHECK -DUTIL_ARCH_LITTLE_ENDIAN=1 -DUTIL_ARCH_BIG_ENDIAN=0 -isystem $mesa/src -isystem $mesa/include -isystem $mesa/src/gallium/drivers/vc4"
else
    echo "Mesa sources not found: Mesa comparison skipped"
fi
