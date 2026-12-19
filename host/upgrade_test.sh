#!/usr/bin/env bash
# Compile real C boot/staging functions with a memory-only CAN peer. No USB or SocketCAN.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
mkdir -p host/build
d=$(mktemp -d host/build/guards.XXXXXXXX)
trap 'rm -f -- "$d/stage.o" "$d/policy.o" "$d/test"; rmdir -- "$d"' EXIT
opts=(-DAB_APP -O2 -Wall -Wextra -Werror -pedantic)
cc -std=c11 "${opts[@]}" -c firmware/staging.c -o "$d/stage.o"
cc -std=c11 "${opts[@]}" -c boot/policy.c -o "$d/policy.o"
g++ -std=c++17 "${opts[@]}" host/upgrade_test.cpp "$d/stage.o" "$d/policy.o" -o "$d/test"
"$d/test" | grep -E '^(CASE |PASS 21 )'
