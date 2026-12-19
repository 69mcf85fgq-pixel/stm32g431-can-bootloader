#!/usr/bin/env bash
# Isolated bench. Only trial, upgrade, install-temp , install-imu and install-wide and install-inventory can change Flash.
set -euo pipefail
umask 022
cd -- "$(dirname -- "$0")"
case "${1:-}" in
  maintenance)
    if [[ ! -x host/build/maintenance || ! -x host/build/upgrade-demo || ! -x host/build/can-probe ]]; then
      bash host/build-maintenance.sh
    fi
    exec host/build/maintenance ;;
  studio-test)
    source host/ros-env.sh
    python3 -B host/bag_report_test.py -v
    exec python3 -Bu host/studio_test.py ;;
  studio)
    source host/ros-env.sh
    exec python3 -Bu host/studio.py ;;
  bag-record|bag-demo|bag-info|bag-report|bag-view|bag-play|bag-check)
    source host/ros-env.sh
    if [[ "$1" == bag-demo ]]; then export ROS_DOMAIN_ID=93; fi
    exec python3 -Bu host/imu_bag.py "$@" ;;
esac
if (( $# > 1 )) && [[ $1 != reconcile ]]; then echo '请只指定一个模式。' >&2; exit 2; fi
case "${1:-}" in
  reconcile)
    if (( $# > 2 )) || { (( $# == 2 )) && [[ -z $2 ]]; }; then
      echo '用法 bash run.sh reconcile [原计划编号]' >&2; exit 2
    fi
    args=("$@") ;;
  ack-test) exec bash host/upgrade_test.sh ;;
  pose|pose-auto|pose-recovery-test|can-recovery-test|ros-imu|ros-test)
    source host/ros-env.sh
    if [[ $1 == ros-imu || $1 == ros-test ]]; then exec python3 -B host/imu_ros.py "$1"; fi
    exec python3 -B host/pose_view.py "$1" ;;
  pose-replay) exec python3 -B host/pose_view.py --replay ;;
  pose-test) exec python3 -B host/pose_test.py ;;
  imu-view) exec python3 host/imu_view.py ;;
  imu-replay) exec python3 host/imu_view.py --replay ;;
  demo) exec python3 host/replay.py ;;
  preflight)
    mkdir -p host/build
    g++ -std=c++17 -Wall -Wextra -Werror -pedantic -O2 host/package_test.cpp -o host/build/package-test
    exec host/build/package-test ;;
  rollback) exec bash boot/test.sh ;;
  reconcile-test|status|temp|rate|monitor|monitor-test|stress|imu|imu-watch|pose-watch|pose-stream|pose-fault-stream|can-fault-stream) args=("$1") ;;
  trial|upgrade|install-temp|install-imu|install-wide|install-inventory)
    if [[ $1 == install-inventory ]]; then
      [[ -s build/ab/inventory-b.bin ]] || { echo '缺少 v1.7 B 槽镜像'; exit 1; }
      echo "只允许从 A v1.6 安装到 B v1.7，试运行先校验两个槽。"
    fi
    if [[ $1 == install-wide ]]; then
      [[ -s build/ab/wide-a.bin ]] || exit 1
      echo "计划写入 A 槽 v1.6，执行前会核对当前槽位和镜像。"
    fi
    if [[ $1 == install-imu ]]; then
      [[ -s build/ab/imu-b.bin ]] || { echo '缺少 v1.5 IMU 镜像。' >&2; exit 1; }
      echo '计划写入 B 槽 v1.5，执行前会核对当前槽位和镜像。'
    fi
    echo "此命令会尝试写入 G431 备用应用区并重启，保持供电。"
    args=("$1") ;;
  verify) args=(verify) ;;
  stage|retry) args=("$1" build/node.bin) ;;
  '') args=(usb 2 0x2a) ;;
  check) args=(check 20 0xf8) ;;
  trace) args=(trace 2 0x2a) ;;
  *) echo "用法: bash run.sh [maintenance|reconcile|reconcile-test|ack-test|studio|studio-test|bag-record|bag-demo|bag-info|bag-report|bag-view|bag-play|bag-check|status|temp|rate|monitor|monitor-test|stress|pose|pose-auto|pose-recovery-test|can-recovery-test|ros-imu|ros-test|pose-watch|pose-replay|pose-test|imu|imu-view|imu-replay|imu-watch|demo|stage|retry|verify|preflight|rollback|check|trace|trial|upgrade|install-temp|install-imu|install-wide|install-inventory]" >&2; exit 2 ;;
esac
if [[ ! -x host/build/can-probe ]]; then bash host/build.sh; fi
matches=()
for path in /sys/bus/usb/devices/*; do
  [[ -r $path/idVendor && -r $path/idProduct ]] || continue
  if [[ $(<"$path/idVendor") == 0c72 && $(<"$path/idProduct") == 000c ]]; then
    matches+=("$path")
  fi
done
if (( ${#matches[@]} != 1 )); then echo '请只连接一只 0c72:000c 适配器到 K8C。' >&2; exit 1; fi
path=${matches[0]}
if [[ $(<"$path/product") != XCAN-USB ]]; then echo '设备与台架不匹配，未发帧。' >&2; exit 1; fi
unset K8C_CAN_IFACE
if [[ -L "$path:1.0/driver" ]]; then
  candidates=("$path":1.0/net/*)
  if [[ $(basename "$(readlink -f "$path:1.0/driver")") != peak_usb ||
        ${#candidates[@]} != 1 || ! -d ${candidates[0]} ]]; then
    echo 'USB 接口已绑定其他驱动，未发帧。' >&2; exit 1
  fi
  name=$(basename "${candidates[0]}")
  desc=$(ip -details link show dev "$name")
  if ! grep -Eq '<([^>]*,)?UP(,|>)' <<<"$desc" ||
     ! grep -Eiq '(^|[[:space:]])bitrate 500000([[:space:]]|$)' <<<"$desc" ||
     grep -Eq 'BUS-OFF|STOPPED|LISTEN-ONLY|LOOPBACK' <<<"$desc"; then
    echo "$name 未配置为可收发的 500 kbit/s CAN，未改动接口。" >&2; exit 1
  fi
  export K8C_CAN_IFACE="$name"
fi
printf -v dev '/dev/bus/usb/%03d/%03d' "$(<"$path/busnum")" "$(<"$path/devnum")"
[[ -c $dev ]] || { echo 'USB 设备已断开。' >&2; exit 1; }
mkdir -p logs
exec 9>logs/active.lock
flock -n 9 || { echo '本项目的另一个测试正在运行。' >&2; exit 1; }
if [[ -z ${K8C_CAN_IFACE:-} && ! -w $dev ]]; then
  # Only delegate access to this device for the current invocation.
  uid=$(id -u)
  if getfacl -npc "$dev" | grep -Eq '^(user|group):[0-9]+:'; then
    echo "设备有额外的访问控制项，未改动。请先核对 $dev 的权限。" >&2; exit 1
  fi
  original=$(stat -Lc '%d:%i' "$dev")
  cleanup() {
    if [[ -c $dev && $(stat -Lc '%d:%i' "$dev") == "$original" ]]; then
      sudo -n setfacl -x "u:$uid" "$dev" || echo '临时权限撤销失败，请拔插 USB 适配器。' >&2
    fi
  }
  echo "仅本次测试需要访问 $dev，若提示请输入 K8C 本机 sudo 密码。"
  if [[ ${K8C_STUDIO:-} == 1 && -x /usr/libexec/gcr-ssh-askpass ]]; then
    SUDO_ASKPASS=/usr/libexec/gcr-ssh-askpass sudo -A setfacl -m "u:$uid:rw" "$dev"
  else
    sudo setfacl -m "u:$uid:rw" "$dev"
  fi
  trap cleanup EXIT
fi
echo "K8C / $(basename "$path") / XCAN-USB → STM32G431"
if [[ ${args[0]} == pose-stream || ${args[0]} == pose-fault-stream || ${args[0]} == can-fault-stream ]]; then
  # Parent closes the control pipe to stop. No unbounded on-disk stream.
  ./host/build/can-probe "${args[0]}"
  exit $?
fi
outputs=(logs/latest.log)
case "${args[0]}" in
  trial|upgrade|install-temp|install-imu|install-wide|install-inventory)
    record=$(mktemp logs/upgrade.XXXXXXXX)
    echo "本次记录 $record，复核命令在该记录内"
    outputs+=("$record") ;;
esac
if [[ ${args[0]} == pose-watch ]]; then outputs+=(logs/pose.log); fi
if [[ ${args[0]} == imu-watch ]]; then outputs+=(logs/imu-watch.log); fi
./host/build/can-probe "${args[@]}" 2>&1 | tee "${outputs[@]}"
