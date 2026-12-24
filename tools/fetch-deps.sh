#!/usr/bin/env bash
# Pulls the third-party sources Enginr builds against into vendor/.
#
# Everything is pinned. cimgui's docking branch changes function signatures
# between releases, so tracking its head breaks the build sooner or later.
# To upgrade: bump the hash, delete that folder in vendor/, re-run this.
#
# raylib comes from the system when it is installed (brew install raylib).
# Otherwise (Void has no package) it is compiled into vendor/raylib-install,
# which CMakeLists.txt knows to look in.
set -e
cd "$(dirname "$0")/.."
mkdir -p vendor
cd vendor

CIMGUI_REV=dd1064ede97f3285e048fd857000dbb09b2a418d    # Dear ImGui 1.93.1, docking
RLIMGUI_REV=5c17e70e98ae9f50ca94bdcad0e3b3536b46a203
CJSON_REV=6d9f2443ab071f86e5d9b43025a40929ec41c46c
RAYLIB_TAG=6.0

# fetch_rev <dir> <url> <commit>
fetch_rev() {
    [ -d "$1" ] && return 0
    git init -q "$1"
    git -C "$1" fetch -q --depth 1 "$2" "$3"
    git -C "$1" -c advice.detachedHead=false checkout -q FETCH_HEAD
}

fetch_rev cimgui  https://github.com/cimgui/cimgui.git           "$CIMGUI_REV"
[ -f cimgui/imgui/imgui.h ] || git -C cimgui submodule update --init --depth 1 imgui
fetch_rev rlImGui https://github.com/raylib-extras/rlImGui.git   "$RLIMGUI_REV"
fetch_rev cJSON   https://github.com/DaveGamble/cJSON.git        "$CJSON_REV"

if ! pkg-config --exists raylib 2>/dev/null && [ ! -d raylib-install ]; then
    echo "no system raylib, compiling $RAYLIB_TAG into vendor/raylib-install"
    [ -d raylib ] || git -c advice.detachedHead=false clone -q --depth 1 \
        --branch "$RAYLIB_TAG" https://github.com/raysan5/raylib.git
    cmake -S raylib -B raylib/build -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF \
        -DCMAKE_INSTALL_PREFIX="$PWD/raylib-install" -DCMAKE_INSTALL_LIBDIR=lib
    cmake --build raylib/build --parallel
    cmake --install raylib/build
fi

echo "vendor/ ready"
