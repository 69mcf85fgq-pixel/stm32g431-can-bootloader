#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
umask 022
mkdir -p host/build
d=$(mktemp -d host/build/ui.XXXXXXXX)
trap 'rm -f -- "$d/staging.o" "$d/policy.o" "$d/demo" "$d/ui" "$d/probe"; rmdir -- "$d"' EXIT
flags=(-Wall -Wextra -Werror -O2)
cc -std=c11 -DAB_APP "${flags[@]}" -c firmware/staging.c -o "$d/staging.o"
cc -std=c11 -DAB_APP "${flags[@]}" -c boot/policy.c -o "$d/policy.o"
g++ -std=c++17 -DAB_APP "${flags[@]}" host/upgrade_test.cpp "$d/staging.o" "$d/policy.o" -o "$d/demo"
g++ -std=c++17 "${flags[@]}" host/main.cpp -o "$d/probe" -l:libusb-1.0.so.0
g++ -std=c++17 -fPIC "${flags[@]}" host/maintenance.cpp -o "$d/ui" $(pkg-config --cflags --libs Qt5Widgets)
mv -f "$d/probe" host/build/can-probe
mv -f "$d/demo" host/build/upgrade-demo
mv -f "$d/ui" host/build/maintenance
