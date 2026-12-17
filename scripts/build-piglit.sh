#!/usr/bin/env bash
# Cross-compile upstream Mesa Piglit (libpiglitutil_gl, shader_runner, and GL tests) for krnl.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KRNL_ROOT="${KRNL_ROOT:-$(cd "$SCRIPT_DIR/.." && pwd)}"
PIGLIT_SRC="${PIGLIT_SRC:-/home/ai/src/krnl/piglit.git}"
PIGLIT_GEN="${PIGLIT_GEN:-/home/ai/src/krnl/objs/piglit-gen}"
ARCH="${ARCH:-x86_64}"
PIGLIT_TARGET_SOURCE="${PIGLIT_TARGET_SOURCE:-/piglit/}"
OUT_DIR="${OUT_DIR:-$KRNL_ROOT/build/$ARCH/piglit}"
OBJ_DIR="$OUT_DIR/obj"
BIN_DIR="$OUT_DIR/bin"

mkdir -p "$OBJ_DIR/util" "$OBJ_DIR/tests" "$BIN_DIR" "$OUT_DIR/gen"

# Writes stdin to a generated file, which keeps its date when nothing changed
update() {
    cat > "$1.new"
    if cmp -s "$1.new" "$1"; then rm "$1.new"; else mv "$1.new" "$1"; fi
}

# Reference images of the raytrace tests (tests/shaders/CMakeLists.gl.txt)
for t in glsl-fs-raytrace-bug27060 glsl-vs-raytrace-bug26691; do
    python3 -I "$PIGLIT_SRC/tests/shaders/bin2h.py" "$PIGLIT_SRC/tests/shaders/$t.bin" pixel_data | update "$OUT_DIR/gen/$t.h"
done

# Generate config.h matching krnl libc capabilities
update "$OUT_DIR/gen/config.h" <<'EOF'
#define HAVE_ASPRINTF 1
#define HAVE_FFS 1
#define HAVE_STRCHRNUL 1
#define HAVE_SETRLIMIT 1
#define HAVE_STRNDUP 1
#define HAVE_HTOBE32 1
#define HAVE_HTOLE16 1
#define HAVE_HTOLE32 1
#define HAVE_HTOLE64 1
#define HAVE_FCNTL_H 1
#define HAVE_SYS_STAT_H 1
#define HAVE_SYS_TYPES_H 1
#define HAVE_SYS_TIME_H 1
#define HAVE_SYS_RESOURCE_H 1
#define HAVE_UNISTD_H 1
#define HAVE_ENDIAN_H 1
#define HAVE_LIBGEN_H 1
EOF

# Copy pre-generated dispatch/enum files if present, else generate via piglit-venv
if [[ ! -f "$PIGLIT_GEN/piglit-dispatch-gen.c" ]]; then
    VENV_PY="${PIGLIT_VENV:-/home/ai/src/krnl/objs/piglit-venv}/bin/python3"
    mkdir -p "$PIGLIT_GEN"
    "$VENV_PY" "$PIGLIT_SRC/tests/util/gen_dispatch.py" --out-dir "$PIGLIT_GEN" "$PIGLIT_SRC/registry/gl.xml"
fi

if [[ "$ARCH" == "x86_64" ]]; then
    TRIPLE="x86_64-unknown-none-elf"
    ARCH_FLAGS="-mno-red-zone -mcmodel=large"
    USER_LD="$KRNL_ROOT/user/user64.ld"
elif [[ "$ARCH" == "x86" ]]; then
    TRIPLE="i686-unknown-none-elf"
    ARCH_FLAGS="-march=i686 -mno-mmx -mno-sse -mno-sse2"
    USER_LD="$KRNL_ROOT/user/user32.ld"
else
    echo "Unsupported ARCH=$ARCH" >&2
    exit 1
fi

RES_INC="$(clang -print-resource-dir)/include"

COMMON_DEFS=(
    -DPIGLIT_USE_OPENGL
    -DPIGLIT_USE_GLUT
    -DPIGLIT_HAS_EGL
    -DPIGLIT_HAS_POSIX_CLOCK_MONOTONIC
    -DSOURCE_DIR="\"$PIGLIT_TARGET_SOURCE\""
    -D_GNU_SOURCE
)

COMMON_INCS=(
    -I"$OUT_DIR/gen"
    -I"$PIGLIT_GEN"
    -I"$PIGLIT_SRC/tests/util"
    -I"$PIGLIT_SRC/tests/util/piglit-framework-gl"
    -I"$PIGLIT_SRC/src"
    -I"$PIGLIT_SRC/tests/shaders"
    -isystem "$KRNL_ROOT/include/libc"
    -isystem "$KRNL_ROOT/include"
    -isystem "$RES_INC"
)

CFLAGS=(
    --target="$TRIPLE" $ARCH_FLAGS
    -ffreestanding -fno-pic -fno-pie -nostdinc -MD
    -std=gnu99 -O2 -ffunction-sections -fdata-sections
    -Wno-unused-parameter -Wno-unused-function -Wno-sign-compare
    -Wno-missing-field-initializers -Wno-deprecated-declarations
    "${COMMON_DEFS[@]}" "${COMMON_INCS[@]}"
)

CXXFLAGS=(
    --target="$TRIPLE" $ARCH_FLAGS
    -ffreestanding -fno-pic -fno-pie -nostdinc -nostdinc++ -MD
    -std=gnu++17 -O2 -fno-exceptions -fno-rtti -fno-threadsafe-statics
    -ffunction-sections -fdata-sections
    -Wno-unused-parameter -Wno-unused-function -Wno-sign-compare
    -isystem "$KRNL_ROOT/include/c++"
    "${COMMON_DEFS[@]}" "${COMMON_INCS[@]}"
)

LIBGL="$KRNL_ROOT/build/$ARCH/libGL.a"
LIBC="$KRNL_ROOT/build/$ARCH/libc.a"
LIBUSR="$KRNL_ROOT/build/$ARCH/libusr.a"
LIBCXX="$KRNL_ROOT/build/$ARCH/libcxx.a"

# True if the object is missing or older than one of the files it was made from (the compiler's .d file)
stale() {
    local f files deps="${1%.o}.d"
    [[ -f "$1" && -f "$deps" ]] || return 0
    while read -r -a files; do
        for f in "${files[@]}"; do
            [[ "$f" == *: || "$f" == \\ ]] || [[ -e "$f" && ! "$f" -nt "$1" ]] || return 0
        done
    done < <(sed 's/\\$//' "$deps")
    return 1
}

# Changed flags or defines rebuild everything
FLAGS_SUM="$(printf '%s\n' "${CFLAGS[@]}" "${CXXFLAGS[@]}" | sha1sum | cut -d' ' -f1)"
if [[ "$(cat "$OBJ_DIR/flags.sum" 2>/dev/null)" != "$FLAGS_SUM" ]]; then
    find "$OBJ_DIR" -name '*.o' -delete
    echo "$FLAGS_SUM" > "$OBJ_DIR/flags.sum"
fi

# Rebuild the krnl libraries first, piglit links them statically
make -C "$KRNL_ROOT" -j"$(nproc)" ARCH="$ARCH" "build/$ARCH/libGL.a" "build/$ARCH/libc.a" \
    "build/$ARCH/libusr.a" "build/$ARCH/libcxx.a" >/dev/null || { echo "krnl library build failed" >&2; exit 1; }

compile_c() {
    local src="$1"
    local obj="$2"
    if stale "$obj"; then
        echo "CC  $(basename "$src")"
        clang "${CFLAGS[@]}" -c "$src" -o "$obj"
    fi
}

compile_cxx() {
    local src="$1"
    local obj="$2"
    if stale "$obj"; then
        echo "CXX $(basename "$src")"
        clang++ "${CXXFLAGS[@]}" -c "$src" -o "$obj"
    fi
}

# GLUT framework with the context fallback
GLUT_FW="$OUT_DIR/gen/piglit_glut_framework.c"
patch -s -p1 -o - "$PIGLIT_SRC/tests/util/piglit-framework-gl/piglit_glut_framework.c" < "$SCRIPT_DIR/piglit-glut-context.patch" | update "$GLUT_FW"

UTIL_C_SRCS=(
    "$PIGLIT_SRC/tests/util/piglit-log.c"
    "$PIGLIT_SRC/tests/util/piglit-util.c"
    "$PIGLIT_SRC/tests/util/piglit-subprocess.c"
    "$PIGLIT_SRC/tests/util/fdo-bitmap.c"
    "$PIGLIT_SRC/tests/util/minmax-test.c"
    "$PIGLIT_SRC/tests/util/piglit-dispatch.c"
    "$PIGLIT_SRC/tests/util/piglit-dispatch-init.c"
    "$PIGLIT_SRC/tests/util/piglit-matrix.c"
    "$PIGLIT_SRC/tests/util/piglit-util-gl.c"
    "$PIGLIT_SRC/tests/util/piglit-util-png.c"
    "$PIGLIT_SRC/tests/util/piglit-framework-gl.c"
    "$PIGLIT_SRC/tests/util/piglit-framework-gl/piglit_gl_framework.c"
    "$GLUT_FW"
    "$PIGLIT_SRC/tests/util/piglit-shader.c"
    "$PIGLIT_SRC/tests/util/piglit-shader-test.c"
    "$PIGLIT_SRC/tests/util/piglit_ktx.c"
    "$PIGLIT_SRC/tests/util/rgb9e5.c"
    "$PIGLIT_SRC/tests/util/r11g11b10f.c"
    "$PIGLIT_SRC/tests/util/sized-internalformats.c"
    "$PIGLIT_GEN/piglit-util-gl-enum-gen.c"
)

UTIL_OBJS=()
for s in "${UTIL_C_SRCS[@]}"; do
    base="$(basename "$s" .c)"
    obj="$OBJ_DIR/util/${base}.o"
    compile_c "$s" "$obj"
    UTIL_OBJS+=("$obj")
done

if [[ -f "$LIBCXX" && -d "$KRNL_ROOT/include/c++" ]]; then
    UTIL_CXX_SRCS=(
        "$PIGLIT_SRC/tests/util/piglit-vbo.cpp"
        "$PIGLIT_SRC/tests/util/piglit-fbo.cpp"
        "$PIGLIT_SRC/tests/util/piglit-test-pattern.cpp"
    )
    for s in "${UTIL_CXX_SRCS[@]}"; do
        base="$(basename "$s" .cpp)"
        obj="$OBJ_DIR/util/${base}.o"
        compile_cxx "$s" "$obj"
        UTIL_OBJS+=("$obj")
    done
fi

LIBPIGLIT="$OUT_DIR/libpiglitutil_gl.a"
rm -f "$LIBPIGLIT" && llvm-ar rcs "$LIBPIGLIT" "${UTIL_OBJS[@]}"
echo "AR  $LIBPIGLIT"

link_test() {
    local name="$1"
    shift
    local objs=("$@")
    local libs=("$LIBPIGLIT" "$LIBGL")
    if [[ -f "$LIBCXX" ]]; then
        libs+=("$LIBCXX")
    fi
    libs+=("$LIBC" "$LIBUSR" "$LIBC")
    echo "LD  $name"
    ld.lld -T "$USER_LD" -z max-page-size=4096 --gc-sections -nostdlib \
        -o "$BIN_DIR/$name" "${objs[@]}" "${libs[@]}"
}

# Build GL 1.0 - 2.1 C tests (PIGLIT_SUITE=all|gl1|quick, default: all)
PIGLIT_SUITE="${PIGLIT_SUITE:-all}"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 8)}"

# Compiles one C or C++ test source, quietly
test_obj() {
    if [[ "$1" == *.cpp ]]; then clang++ "${CXXFLAGS[@]}" "-I$(dirname "$1")" -c "$1" -o "$2"
    else clang "${CFLAGS[@]}" "-I$(dirname "$1")" -c "$1" -o "$2"; fi
}

build_one_c_test() {
    local name="$1"
    local src="$2"
    local obj="$OBJ_DIR/tests/${name}.o"
    local log="$OBJ_DIR/tests/${name}.log"
    if stale "$obj"; then
        if ! test_obj "$src" "$obj" >"$log" 2>&1; then
            rm -f "$obj"
            echo "SKIP $name (compile)"
            return 0
        fi
    fi
    # Further sources of the test as its CMake file lists them, entries joined into one line each
    local objs=("$obj") more dir base
    dir="$(dirname "$src")" base="$(basename "$src")"
    local deps="$(sed -n 's/^set *(depends \(.*\)).*/\1/p' "$dir/CMakeLists.gl.txt" 2>/dev/null)"
    for more in $(cat "$dir/CMakeLists.gl.txt" 2>/dev/null | sed "s|\${depends}|$deps|" | tr '\n\t' '  ' | sed 's/piglit_add_executable *(/\n&/g' | \
                  sed -n 's/^piglit_add_executable *( *[^ ]* *\([^)]*\)).*/ \1 /p' | \
                  grep -F " $base " | head -1 | tr ' ' '\n' | grep -E '\.(c|cpp)$' | grep -vxF "$base"); do
        local mobj="$(basename "${more%.*}")"
        mobj="$OBJ_DIR/tests/${name}+$mobj.o"
        if stale "$mobj" && ! test_obj "$dir/$more" "$mobj" >>"$log" 2>&1; then
            rm -f "$mobj"
            echo "SKIP $name (compile $more)"
            return 0
        fi
        objs+=("$mobj")
    done
    local libs=("$LIBPIGLIT" "$LIBGL")
    if [[ -f "$LIBCXX" ]]; then
        libs+=("$LIBCXX")
    fi
    libs+=("$LIBC" "$LIBUSR" "$LIBC")
    local mainsym=() # freestanding C++ mangles main
    [[ "$src" != *.cpp ]] || mainsym=(--defsym=main=_Z4mainiPPc)
    if ! ld.lld -T "$USER_LD" -z max-page-size=4096 --gc-sections -nostdlib "${mainsym[@]}" \
        -o "$BIN_DIR/$name" "${objs[@]}" "${libs[@]}" >>"$log" 2>&1; then
        rm -f "$BIN_DIR/$name"
        echo "SKIP $name (link)"
        return 0
    fi
    rm -f "$log"
}

GL_C_TESTS=()
if [[ "$PIGLIT_SUITE" == "quick" ]]; then
    GL_C_TESTS=(
        "clear-accum:$PIGLIT_SRC/tests/general/clear-varray-2.0.c"
        "triangle-rasterization-overdraw:$PIGLIT_SRC/tests/general/linestipple.c"
        "gl-1.0-beginend-coverage:$PIGLIT_SRC/tests/spec/gl-1.0/beginend-coverage.c"
        "gl-1.0-blend-func:$PIGLIT_SRC/tests/spec/gl-1.0/blend.c"
        "gl-1.0-dlist-beginend:$PIGLIT_SRC/tests/spec/gl-1.0/dlist-beginend.c"
        "gl-1.0-edgeflag:$PIGLIT_SRC/tests/spec/gl-1.0/edgeflag.c"
        "gl-1.0-fpexceptions:$PIGLIT_SRC/tests/spec/gl-1.0/fpexceptions.c"
        "gl-1.0-front-invalidate-back:$PIGLIT_SRC/tests/spec/gl-1.0/front-invalidate-back.c"
        "gl-1.0-logicop:$PIGLIT_SRC/tests/spec/gl-1.0/logicop.c"
        "gl-1.0-ortho-pos:$PIGLIT_SRC/tests/spec/gl-1.0/ortho-pos.c"
        "gl-1.0-scissor-clear:$PIGLIT_SRC/tests/spec/gl-1.0/scissor-clear.c"
        "gl-1.0-scissor-copypixels:$PIGLIT_SRC/tests/spec/gl-1.0/scissor-copypixels.c"
        "gl-1.0-scissor-offscreen:$PIGLIT_SRC/tests/spec/gl-1.0/scissor-offscreen.c"
        "gl-1.0-simple-readbuffer:$PIGLIT_SRC/tests/spec/gl-1.0/simple-readbuffer.c"
        "gl-1.0-spot-light:$PIGLIT_SRC/tests/spec/gl-1.0/spot-light.c"
        "gl-2.0-vertex-program-two-side:$PIGLIT_SRC/tests/spec/gl-2.0/vertex-program-two-side.c"
    )
else
    SUITE_DIRS=(
        "gl-1.0:$PIGLIT_SRC/tests/spec/gl-1.0"
        "gl-1.1:$PIGLIT_SRC/tests/spec/gl-1.1"
        "gl-1.2:$PIGLIT_SRC/tests/spec/gl-1.2"
        "gl-1.3:$PIGLIT_SRC/tests/spec/gl-1.3"
        "gl-1.4:$PIGLIT_SRC/tests/spec/gl-1.4"
        "gl-1.5:$PIGLIT_SRC/tests/spec/gl-1.5"
        "general:$PIGLIT_SRC/tests/general"
    )
    if [[ "$PIGLIT_SUITE" == "all" ]]; then
        SUITE_DIRS+=(
            "gl-2.0:$PIGLIT_SRC/tests/spec/gl-2.0"
            "gl-2.1:$PIGLIT_SRC/tests/spec/gl-2.1"
            "gl-3.0:$PIGLIT_SRC/tests/spec/gl-3.0"
            "gl-3.0-api:$PIGLIT_SRC/tests/spec/gl-3.0/api"
            "glsl-1.30:$PIGLIT_SRC/tests/spec/glsl-1.30"
            "glsl-1.30-execution:$PIGLIT_SRC/tests/spec/glsl-1.30/execution"
            "glsl-1.30-clipping:$PIGLIT_SRC/tests/spec/glsl-1.30/execution/clipping"
            "glsl-1.30-linker-clipping:$PIGLIT_SRC/tests/spec/glsl-1.30/linker/clipping"
            "gl-3.1:$PIGLIT_SRC/tests/spec/gl-3.1"
            "glsl-1.40:$PIGLIT_SRC/tests/spec/glsl-1.40"
            "gl-3.2:$PIGLIT_SRC/tests/spec/gl-3.2"
            "gl-3.2-layered:$PIGLIT_SRC/tests/spec/gl-3.2/layered-rendering"
            "gl-3.3:$PIGLIT_SRC/tests/spec/gl-3.3"
            "glsl-1.50:$PIGLIT_SRC/tests/spec/glsl-1.50/execution"
            "glsl-1.50-geometry:$PIGLIT_SRC/tests/spec/glsl-1.50/execution/geometry"
            "glsl-1.50-compiler:$PIGLIT_SRC/tests/spec/glsl-1.50/compiler"
            "glsl-1.50-uniform-buffer:$PIGLIT_SRC/tests/spec/glsl-1.50/uniform_buffer"
            "texturing-shaders:$PIGLIT_SRC/tests/texturing/shaders"
            "texturing:$PIGLIT_SRC/tests/texturing"
            "fbo:$PIGLIT_SRC/tests/fbo"
            "shaders:$PIGLIT_SRC/tests/shaders"
        )
        # Extensions libGL advertises (gpu/gl/gl_ext.cc)
        for ext in arb_color_buffer_float arb_copy_buffer arb_depth_clamp arb_draw_buffers arb_draw_buffers_blend arb_fragment_program arb_framebuffer_object arb_framebuffer_srgb arb_instanced_arrays arb_map_buffer_range \
                   arb_occlusion_query arb_point_parameters arb_point_sprite arb_provoking_vertex arb_shader_objects \
                   arb_texture_compression arb_texture_cube_map arb_texture_float arb_texture_rectangle arb_texture_rg arb_vertex_array_object \
                   arb_vertex_buffer_object arb_vertex_program ext_draw_instanced ext_framebuffer_blit ext_framebuffer_object \
                   ext_packed_depth_stencil ext_packed_float ext_texture_swizzle arb_sampler_objects arb_texture_storage \
                   ext_framebuffer_multisample arb_texture_multisample arb_texture_storage_multisample \
                   arb_seamless_cube_map arb_explicit_attrib_location ext_texture_array ext_texture_integer ext_transform_feedback nv_conditional_render \
                   arb_uniform_buffer_object arb_texture_buffer_object arb_texture_buffer_range nv_primitive_restart ext_timer_query \
                   arb_sync arb_draw_elements_base_vertex arb_timer_query arb_occlusion_query2 \
                   arb_blend_func_extended arb_vertex_type_2_10_10_10_rev arb_texture_cube_map_array arb_clear_buffer_object arb_draw_indirect arb_base_instance arb_explicit_uniform_location \
                   arb_internalformat_query arb_internalformat_query2 arb_clear_texture arb_copy_image arb_get_texture_sub_image arb_invalidate_subdata \
                   arb_texture_view arb_shading_language_420pack arb_separate_shader_objects arb_enhanced_layouts arb_shader_draw_parameters arb_program_interface_query arb_get_program_binary arb_buffer_storage arb_transform_feedback2 arb_transform_feedback3 arb_sample_shading arb_viewport_array arb_cull_distance arb_stencil_texturing arb_framebuffer_no_attachments amd_vertex_shader_layer amd_vertex_shader_viewport_index \
                   arb_direct_state_access arb_query_buffer_object arb_arrays_of_arrays \
                   arb_shader_storage_buffer_object arb_shader_atomic_counters arb_shader_image_load_store arb_shader_image_size arb_compute_shader arb_gpu_shader5 \
                   arb_clip_control arb_texture_stencil8 arb_robustness khr_debug arb_debug_output; do
            for dir in "$PIGLIT_SRC/tests/spec/$ext"{,/api,/execution,/compiler}; do SUITE_DIRS+=("$ext:$dir"); done
        done
    fi
    for dentry in "${SUITE_DIRS[@]}"; do
        prefix="${dentry%%:*}"
        dir="${dentry#*:}"
        [[ -d "$dir" ]] || continue
        while IFS= read -r src; do
            # The test configuration may live in a header shared by the directory
            files=("$src")
            if grep -q '#include "common.h"' "$src" && [[ -f "$dir/common.h" ]]; then files+=("$dir/common.h"); fi
            if grep -q "PIGLIT_GL_TEST_CONFIG_BEGIN" "${files[@]}" 2>/dev/null; then
                stem="$(basename "${src%.*}")"
                GL_C_TESTS+=("${prefix}-${stem}:${src}")
            fi
        done < <(find "$dir" -maxdepth 1 \( -name '*.c' -o -name '*.cpp' \) | sort)
    done
fi

echo "Building ${#GL_C_TESTS[@]} GL C tests (PIGLIT_SUITE=$PIGLIT_SUITE, JOBS=$JOBS)..."
# Binary name and source of each test, for mapping piglit's command lines onto the binaries
for entry in "${GL_C_TESTS[@]}"; do printf '%s\t%s\n' "${entry%%:*}" "${entry#*:}"; done > "$OUT_DIR/tests.tsv"
running=0
for entry in "${GL_C_TESTS[@]}"; do
    name="${entry%%:*}"
    src="${entry#*:}"
    if [[ -f "$src" ]]; then
        build_one_c_test "$name" "$src" &
        running=$((running + 1))
        if (( running >= JOBS )); then
            wait -n || true
            running=$((running - 1))
        fi
    fi
done
wait

# Build shader_runner (requires piglit-vbo.cpp from C++ util)
if [[ -f "$LIBCXX" && -d "$KRNL_ROOT/include/c++" ]]; then
    SR_OBJ="$OBJ_DIR/tests/shader_runner.o"
    PR_OBJ="$OBJ_DIR/tests/parser_utils.o"
    compile_c "$PIGLIT_SRC/tests/shaders/shader_runner.c" "$SR_OBJ"
    compile_c "$PIGLIT_SRC/tests/shaders/parser_utils.c" "$PR_OBJ"
    link_test "shader_runner" "$SR_OBJ" "$PR_OBJ"
fi

# glslparsertest: compiler tests that carry the expected result in the shader
GP_OBJ="$OBJ_DIR/tests/glslparsertest.o"
compile_c "$PIGLIT_SRC/tests/glslparsertest/glslparsertest.c" "$GP_OBJ"
link_test "glslparsertest" "$GP_OBJ"

BUILT_CNT=$(find "$BIN_DIR" -maxdepth 1 -type f | wc -l)
SKIP_CNT=$(find "$OBJ_DIR/tests" -maxdepth 1 -name '*.log' | wc -l)
echo "Done! Built $BUILT_CNT binaries in $BIN_DIR ($SKIP_CNT skipped; logs in $OBJ_DIR/tests/*.log)"
