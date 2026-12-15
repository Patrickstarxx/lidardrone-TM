#!/usr/bin/env bash
# Run in the fresh run directory as the unprivileged owner, before isolation.
set -euo pipefail
src=$(realpath "$(dirname "$0")")
mkdir live
g++ -O1 -fPIC -shared $(pkg-config --cflags gazebo Qt5Widgets OGRE OGRE-Paging OGRE-Terrain) \
    -std=c++17 "$src/park_view.cc" -o live/park_view.so $(pkg-config --libs gazebo Qt5Widgets OGRE)
g++ -O1 -fPIC -std=c++17 "$src/window.cc" -o live/window \
    $(pkg-config --cflags --libs Qt5Gui x11 xcomposite)
touch live/gui.enabled
sha256sum live/{park_view.so,window,gui.enabled} >live/view.sha256
