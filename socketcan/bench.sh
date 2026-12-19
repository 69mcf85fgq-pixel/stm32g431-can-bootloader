#!/usr/bin/env bash
# K8C private bench only. No periodic configuration or boot changes.
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
die(){ echo "$*" >&2; exit 1; }
action=${1:-show}
case "$action" in show|name|up|usb) ;; *) die "用法 bash socketcan/bench.sh [show|up|usb|name]" ;; esac
(( $# <= 1 )) || die "只允许一个操作"
priv=()
if [[ $action == up || $action == usb ]]; then
  mkdir -p logs
  exec 9>>logs/active.lock
  flock -n 9 || die "采集任务正在运行，请先退出"
  if (( EUID )); then priv=(sudo); fi
fi
shopt -s nullglob
found=()
for p in /sys/bus/usb/devices/*; do
  [[ -r $p/idVendor && -r $p/idProduct ]] || continue
  if [[ $(<"$p/idVendor") == 0c72 && $(<"$p/idProduct") == 000c ]];then found+=("$p");fi
done
(( ${#found[@]} == 1 )) || die "需要一只 0c72:000c 转接器"
p=${found[0]}
[[ $(<"$p/product") == XCAN-USB ]] || die "适配器型号不匹配"
intf=$p:1.0
printf -v dev '/dev/bus/usb/%03d/%03d' "$(<"$p/busnum")" "$(<"$p/devnum")"
identity=$(stat -Lc '%d:%i' "$dev")
same(){
  [[ -c $dev && $(stat -Lc '%d:%i' "$dev") == "$identity" &&
     -d $intf && $(<"$p/product") == XCAN-USB ]] || die "设备已变化，请重试"
}
if [[ $action == up && ! -d /sys/module/peak_usb ]]; then
  [[ ! -L $intf/driver ]] || die "其他驱动已占用"
  ko=socketcan/peak_usb.ko
  [[ $(sha256sum /proc/version |cut -d' ' -f1) == 5d6d3df6c76b3a7206ef495f37be023ac5bad56b4765c9bcdfda71eca3737a07 &&
     $(zcat /proc/config.gz|sha256sum|cut -d' ' -f1) == 3acbc7db8925e45f0c78e590b77b5735852c4b19a1229be80cc04f4fa1c2d6f9 &&
     $(sha256sum "$ko"|cut -d' ' -f1) == 4cf267803f857e9b6698a0aadbd0cc2314bb97637a9a26f16d1280110291b9ab ]] || die "模块或系统版本变化，拒绝加载"
  "${priv[@]}" fuser -s "$dev" && die "USB 设备正被占用"
  same
  "${priv[@]}" insmod "$ko"
  for ((i=0;i<30;i++));do [[ -d $intf/net ]] && break; sleep .1;done
fi
same
if [[ ! -L $intf/driver ]];then
  [[ $action == show || $action == usb ]] || die "未绑定 peak_usb，请检查加载日志"
  echo "XCAN-USB 未绑定内核驱动，项目可走 libusb"
  exit 0
fi
[[ $(basename "$(realpath "$intf/driver")") == peak_usb ]] || die "驱动不匹配"
net=("$intf"/net/*)
(( ${#net[@]} == 1 )) || die "找不到唯一的 CAN 接口"
iface=$(basename "${net[0]}")
guard(){
  same
  [[ $iface != can0 && /sys/class/net/$iface/device -ef $intf &&
     $(<"/sys/class/net/$iface/type") == 280 ]] || die "禁止操作非目标接口"
}
guard
case "$action" in
  usb)
    bindings=(/sys/bus/usb/drivers/peak_usb/*:*)
    (( ${#bindings[@]} == 1 )) || die "有其他适配器绑定，拒绝卸载"
    if (( EUID ));then sudo -v;fi
    guard
    "${priv[@]}" ip link set dev "$iface" down
    "${priv[@]}" rmmod peak_usb
    [[ ! -L $intf/driver ]] || die "驱动仍被占用"
    echo "已恢复 libusb 模式"
    ;;
  name) echo "$iface" ;;
  show) ip -details -statistics link show dev "$iface" ;;
  up)
    if ! (( $(<"/sys/class/net/$iface/flags") & 1 ));then
      if (( EUID ));then sudo -v;fi
      guard
      "${priv[@]}" ip link set dev "$iface" type can bitrate 500000 restart-ms 100
      guard
      "${priv[@]}" ip link set dev "$iface" up
    fi
    desc=$(ip -details link show dev "$iface")
    grep -Eq 'bitrate 500000([[:space:]]|$)' <<<"$desc" &&
      grep -q 'state ERROR-ACTIVE' <<<"$desc" &&
      ! grep -Eq 'LISTEN-ONLY|LOOPBACK' <<<"$desc" || die "接口状态或参数不符，请执行 show 查看"
    echo "SocketCAN $iface 已就绪 · 500 kbit/s · XCAN-USB"
    ;;
esac
