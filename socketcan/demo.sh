#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
bash socketcan/bench.sh up
iface=$(bash socketcan/bench.sh name)
mkdir -p build logs
temp=$(mktemp -d build/can-demo-XXXXXX)
trap 'rm -f -- "$temp/watch"; rmdir -- "$temp"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -O2 socketcan/watch.cpp -o "$temp/watch"
log=$(mktemp logs/socketcan-XXXXXX)
"$temp/watch" "$iface" >"$log" & pid=$!
for ((i=0;i<100;i++)); do
    grep -q '^READY ' "$log" && break
    sleep .02
done
grep -q '^READY ' "$log" || { wait "$pid" || :; echo '监听未就绪'; exit 2; }
echo "旁路监听 $iface · 5 秒 · $log"
rc=0
bash run.sh stress || rc=1
wait "$pid" || rc=1
cat "$log"
exit "$rc"
