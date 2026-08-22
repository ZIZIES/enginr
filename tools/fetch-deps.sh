#!/usr/bin/env bash
# Pulls the third-party sources Enginr builds against into vendor/.
# raylib itself comes from the system (brew install raylib / apt install libraylib-dev).
set -e
cd "$(dirname "$0")/.."
mkdir -p vendor
cd vendor

if [ ! -d cimgui ]; then
    git clone --depth 1 --branch docking_inter https://github.com/cimgui/cimgui.git
    (cd cimgui && git submodule update --init --depth 1 imgui)
fi
[ -d rlImGui ] || git clone --depth 1 https://github.com/raylib-extras/rlImGui.git
[ -d cJSON ]   || git clone --depth 1 https://github.com/DaveGamble/cJSON.git

echo "vendor/ ready"
