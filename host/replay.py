"""Explain this bench run from its saved logs, without communicating with any device."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1] / "evidence"
REPORT = re.compile(
    r"^BOOT slot=([AB]) phase=(\w+) generation=(\d+) reason=([\w-]+) "
    r"fault=(\d+) reset_flags=([A-Fa-f0-9]{8})\nG431 v(\d+\.\d+) ", re.M
)

def need(condition, why):
    if not condition:
        raise ValueError(why)

def load(name):
    return (ROOT / ("ab-" + name + ".log")).read_text(encoding="utf-8")

def run(name, outcome):
    log = load(name)
    rows = REPORT.findall(log)
    need(len(rows) == 3, name + " 缺少升级前、试运行或结束状态")
    start, candidate, end = rows
    need(start[1] == end[1] == "STABLE" and candidate[1] == "TRIAL" and
         candidate[3] == "trial" and candidate[0] != start[0], "启动顺序异常")
    need(all(r[4] == "0" for r in rows), "出现故障标记")
    gen = int(start[2])
    need(int(candidate[2]) == gen+2 and int(end[2]) == gen+3, "启动记录代次不连续")
    wanted = start if outcome == "rollback" else candidate
    need(end[0] == wanted[0] and end[6] == wanted[6] and end[3] == outcome, "结果与版本不符")
    if outcome == "rollback":
        need(int(end[5], 16) & (1 << 29), "没有独立看门狗复位标志")
    else:
        need("PASS CAN install, trial health check" in log, "缺少新版本确认结果")
    return rows

def describe(row):
    return f"{row[0]} 版（v{row[6]}）"

def main():
    first = run("trial", "rollback")
    second = run("confirm", "confirmed")
    reset = REPORT.findall(load("reset"))
    need(second[0] == first[-1], "两次试验之间的启动记录不匹配")
    need(len(reset) == 1 and reset[0][:3] == second[-1][:3] and
         reset[0][3:5] == ("normal", "0") and reset[0][6] == second[-1][6] and
         int(reset[0][5],16) & (1 << 28), "缺少独立软件复位证据")
    ping = re.search(r'^matched=(\d+)/(\d+)$', load("check"), re.M)
    need(ping and int(ping[1]) == int(ping[2]) > 0, "版本应答不完整")
    print("2026-12-15  实机记录回放  ·  不连接设备，不写入程序")
    print(f"1. 故意不确认。{describe(first[0])} 先保留，{describe(first[1])} 试运行。")
    print(f"   等不到确认，看门狗让芯片重启，自动回到 {describe(first[2])}。")
    print(f"2. 正常升级。{describe(second[1])} 能通信，计时在走，任务栈还有余量。")
    print(f"   RK3588 发出确认，G431 记住{describe(second[2])}。")
    print(f"3. 单独软件复位后，G431 仍运行 {describe(reset[0])}，版本查询 {ping[1]}/{ping[2]}。")
    print("想看板子此刻的状态，请运行 bash run.sh status。")

if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(f"无法核实记录，终止回放。{exc}") from exc
