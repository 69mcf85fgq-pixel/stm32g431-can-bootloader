#!/bin/sh
set -eu
umask 022
cd "$(dirname "$0")"
mkdir -p ../build
cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 policy.c sim.c ../firmware/staging.c -o ../build/boot-sim
../build/boot-sim
