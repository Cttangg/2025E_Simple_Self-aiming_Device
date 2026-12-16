#!/usr/bin/env python3
"""2025E 正方形纯灰度循迹（scope 5）串口状态抓取与统计脚本。

严格遵循 AGENTS.md 约定：
- 绝不将烧录与运动命令串在同一脚本中；运行前请确认已断开 SWD 并释放 VOFA+ 串口。
- 使用 MCU 板上时标（board_ms / elapsed_ms）计算耗时与丢帧，电脑接收时间仅用于链路诊断。
- 按 build/capture/<时间戳>/run_001/ 归档 raw.csv 与 metadata.json，整组生成 runs.csv 与 report.md。
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

STATE_NAMES = {
    0: "IDLE",
    1: "LINE",
    2: "TURN",
    3: "FINISH",
    4: "DECEL",
    5: "DONE",
    6: "FAULT",
}

ERROR_NAMES = {
    0: "NONE",
    1: "CANCEL",
    2: "LIFT",
    3: "LOST",
    4: "TURN_TIMEOUT",
    5: "OVER_TURN",
    6: "TOTAL_TIMEOUT",
    7: "CHASSIS",
}

RAW_HEADER = [
    "host_rx_ms",
    "board_ms",
    "elapsed_ms",
    "state",
    "corner_cnt",
    "edge_mm",
    "turn_01deg",
    "bitmap",
    "err_01mm",
    "dv_mmps",
    "base_mmps",
    "error",
]


def git_commit_short() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except Exception:
        return "unknown"


def parse_fw_line(line: str, host_rx_ms: int) -> dict[str, Any] | None:
    text = line.strip()
    if not text.startswith("fw:"):
        return None
    parts = text[3:].split(",")
    if len(parts) != 11:
        return None
    try:
        return {
            "host_rx_ms": host_rx_ms,
            "board_ms": int(parts[0]),
            "elapsed_ms": int(parts[1]),
            "state": int(parts[2]),
            "corner_cnt": int(parts[3]),
            "edge_mm": int(parts[4]),
            "turn_01deg": int(parts[5]),
            "bitmap": parts[6],
            "err_01mm": int(parts[7]),
            "dv_mmps": int(parts[8]),
            "base_mmps": int(parts[9]),
            "error": int(parts[10]),
        }
    except ValueError:
        return None


def analyze_rows(rows: list[dict[str, Any]]) -> dict[str, Any]:
    if not rows:
        return {
            "frames": 0,
            "software_final_state": "NO_DATA",
            "software_error": "NO_DATA",
            "elapsed_ms": 0,
            "corners_completed": 0,
            "max_turn_deg": 0.0,
            "max_abs_err_mm": 0.0,
            "board_gap_max_ms": 0,
            "dropped_est": 0,
            "turn_durations_ms": [],
        }

    gaps: list[int] = []
    dropped_est = 0
    turn_durations: list[int] = []
    in_turn_start: int | None = None
    max_turn_01deg = 0
    max_abs_err_01mm = 0

    for idx, row in enumerate(rows):
        if idx > 0:
            gap = row["board_ms"] - rows[idx - 1]["board_ms"]
            if gap >= 0:
                gaps.append(gap)
                if gap > 15:
                    dropped_est += max(1, round(gap / 10.0) - 1)
        if row["state"] == 2:
            if in_turn_start is None:
                in_turn_start = row["board_ms"]
            if abs(row["turn_01deg"]) > max_turn_01deg:
                max_turn_01deg = abs(row["turn_01deg"])
        else:
            if in_turn_start is not None:
                dur = row["board_ms"] - in_turn_start
                if dur >= 0:
                    turn_durations.append(dur)
                in_turn_start = None
        if row["state"] in (1, 3) and abs(row["err_01mm"]) > max_abs_err_01mm:
            max_abs_err_01mm = abs(row["err_01mm"])

    last = rows[-1]
    return {
        "frames": len(rows),
        "software_final_state": STATE_NAMES.get(last["state"], str(last["state"])),
        "software_error": ERROR_NAMES.get(last["error"], str(last["error"])),
        "elapsed_ms": last["elapsed_ms"],
        "corners_completed": last["corner_cnt"],
        "max_turn_deg": round(max_turn_01deg / 10.0, 1),
        "max_abs_err_mm": round(max_abs_err_01mm / 10.0, 1),
        "board_gap_max_ms": max(gaps) if gaps else 0,
        "dropped_est": dropped_est,
        "turn_durations_ms": turn_durations,
    }


def build_commands(args: argparse.Namespace) -> list[str]:
    cmds = ["stop"]
    if args.outer is not None or args.inner is not None or args.blind is not None:
        outer = args.outer if args.outer is not None else 270
        inner = args.inner if args.inner is not None else 50
        blind = args.blind if args.blind is not None else 45
        cmds.append(f"sqturn {outer} {inner} {blind}")
    if args.trigger is not None or args.mask is not None or args.edge_min is not None:
        trig = args.trigger if args.trigger is not None else 1
        mask = args.mask if args.mask is not None else 2
        edge_min = args.edge_min if args.edge_min is not None else 650
        cmds.append(f"sqcfg {trig} {mask} {edge_min}")
    cmds.append("scope 5")
    cmds.append(f"sq {args.laps} {args.speed}")
    return cmds


def run_capture(args: argparse.Namespace) -> int:
    try:
        import serial  # type: ignore
    except ImportError:
        print("错误：缺少 pyserial，请先安装：pip install pyserial", file=sys.stderr)
        return 2

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    group_dir = Path(args.out_root) / stamp
    group_dir.mkdir(parents=True, exist_ok=True)
    commit = git_commit_short()
    cmds = build_commands(args)
    host_timeout_s = args.timeout if args.timeout > 0 else (10.0 if args.laps == 0 else args.laps * 24.0)

    group_summaries: list[dict[str, Any]] = []
    with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
        for run_idx in range(1, args.repeat + 1):
            if run_idx > 1 and not args.no_prompt:
                input(f"[第 {run_idx}/{args.repeat} 轮] 请将小车恢复起跑摆放后按回车继续...")
            run_dir = group_dir / f"run_{run_idx:03d}"
            run_dir.mkdir(parents=True, exist_ok=True)

            ser.reset_input_buffer()
            for cmd in cmds:
                ser.write((cmd + "\n").encode("ascii"))
                ser.flush()
                time.sleep(0.03)

            rows: list[dict[str, Any]] = []
            malformed = 0
            started = False
            abort_reason = ""
            t_start = time.monotonic()
            last_rx = t_start

            try:
                while True:
                    now = time.monotonic()
                    if now - t_start > host_timeout_s:
                        abort_reason = "HOST_WATCHDOG_TIMEOUT"
                        break
                    if now - last_rx > 2.0:
                        abort_reason = "SERIAL_LINK_LOST"
                        break
                    raw = ser.readline()
                    if not raw:
                        continue
                    last_rx = now
                    line = raw.decode("ascii", errors="ignore")
                    host_ms = int((now - t_start) * 1000)
                    parsed = parse_fw_line(line, host_ms)
                    if parsed is None:
                        if line.strip().startswith("fw:"):
                            malformed += 1
                        continue
                    if parsed["state"] in (1, 2, 3, 4):
                        started = True
                    rows.append(parsed)
                    if started and parsed["state"] in (5, 6):
                        break
            except KeyboardInterrupt:
                abort_reason = "USER_INTERRUPT"
            finally:
                ser.write(b"stop\nscope 0\n")
                ser.flush()

            raw_path = run_dir / "raw.csv"
            with raw_path.open("w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=RAW_HEADER)
                writer.writeheader()
                writer.writerows(rows)

            stats = analyze_rows(rows)
            field_obs = args.obs
            if not field_obs and not args.no_prompt:
                field_obs = input("请输入现场观察（如 投影在线/轻微偏出/滑行距离，直接回车跳过）：").strip()

            meta = {
                "run_id": f"run_{run_idx:03d}",
                "timestamp": dt.datetime.now().isoformat(timespec="seconds"),
                "git_commit": commit,
                "port": args.port,
                "baud": args.baud,
                "commands": cmds,
                "note": args.note,
                "malformed_frames": malformed,
                "abort_reason": abort_reason or "NORMAL",
                "field_observation": field_obs,
                "stats": stats,
            }
            (run_dir / "metadata.json").write_text(
                json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            summary = {
                "run_id": meta["run_id"],
                "software_final_state": stats["software_final_state"],
                "software_error": stats["software_error"],
                "abort_reason": meta["abort_reason"],
                "elapsed_ms": stats["elapsed_ms"],
                "corners_completed": stats["corners_completed"],
                "max_turn_deg": stats["max_turn_deg"],
                "max_abs_err_mm": stats["max_abs_err_mm"],
                "dropped_est": stats["dropped_est"],
                "malformed_frames": malformed,
                "field_observation": field_obs,
            }
            group_summaries.append(summary)
            print(json.dumps(summary, ensure_ascii=False))
            if abort_reason in ("SERIAL_LINK_LOST", "USER_INTERRUPT"):
                print("检测到链路中断或手动终止，暂停后续试验，请核实现场状态。")
                break

    runs_csv = group_dir / "runs.csv"
    if group_summaries:
        with runs_csv.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(group_summaries[0].keys()))
            writer.writeheader()
            writer.writerows(group_summaries)

    report_lines = [
        f"# 正方形循迹采集报告（{stamp}）",
        "",
        f"- 固件提交：`{commit}`",
        f"- 指令序列：`{' ; '.join(cmds)}`",
        f"- 备注：{args.note or '无'}",
        "",
        "| 轮次 | 软件终态 | 错误码 | 异常终止 | 板上总耗时(ms) | 拐角数 | 峰值转角(°) | 最大误差(mm) | 估计丢帧 | 现场观察 |",
        "| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for s in group_summaries:
        report_lines.append(
            f"| {s['run_id']} | {s['software_final_state']} | {s['software_error']} | "
            f"{s['abort_reason']} | {s['elapsed_ms']} | {s['corners_completed']} | "
            f"{s['max_turn_deg']} | {s['max_abs_err_mm']} | {s['dropped_est']} | "
            f"{s['field_observation'] or '-'} |"
        )
    (group_dir / "report.md").write_text("\n".join(report_lines) + "\n", encoding="utf-8")
    print(f"采集结果已保存至：{group_dir}")
    return 0


def analyze_csv_file(csv_path: Path) -> int:
    rows: list[dict[str, Any]] = []
    with csv_path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(
                {
                    "host_rx_ms": int(r["host_rx_ms"]),
                    "board_ms": int(r["board_ms"]),
                    "elapsed_ms": int(r["elapsed_ms"]),
                    "state": int(r["state"]),
                    "corner_cnt": int(r["corner_cnt"]),
                    "edge_mm": int(r["edge_mm"]),
                    "turn_01deg": int(r["turn_01deg"]),
                    "bitmap": r["bitmap"],
                    "err_01mm": int(r["err_01mm"]),
                    "dv_mmps": int(r["dv_mmps"]),
                    "base_mmps": int(r["base_mmps"]),
                    "error": int(r["error"]),
                }
            )
    print(json.dumps(analyze_rows(rows), ensure_ascii=False, indent=2))
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="2025E 正方形循迹串口状态抓取与分析脚本")
    parser.add_argument("--port", default="COM19", help="蓝牙串口号，默认 COM19")
    parser.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    parser.add_argument("--laps", type=int, default=0, choices=range(0, 6), help="0=单弯调试，1..5=正式圈数")
    parser.add_argument("--speed", type=int, default=260, help="直边巡航速度 mm/s，默认 260")
    parser.add_argument("--outer", type=int, default=None, help="在线调参：转弯外轮速 mm/s（默认 270）")
    parser.add_argument("--inner", type=int, default=None, help="在线调参：转弯内轮速 mm/s（默认 50）")
    parser.add_argument("--blind", type=int, default=None, help="在线调参：盲区转角 deg（默认 45）")
    parser.add_argument("--trigger", type=int, default=None, choices=[0, 1], help="触发模式：0=丢线，1=左黑")
    parser.add_argument("--mask", type=int, default=None, help="捕线掩码十进制（默认 2=PIN1）")
    parser.add_argument("--edge-min", type=int, default=None, help="常规边长门控 mm（默认 650）")
    parser.add_argument("--repeat", type=int, default=1, help="连续采集轮数，默认 1")
    parser.add_argument("--timeout", type=float, default=0.0, help="主机看门狗超时秒数（0 自动计算）")
    parser.add_argument("--out-root", default="build/capture", help="采集归档根目录")
    parser.add_argument("--note", default="", help="本组试验备注")
    parser.add_argument("--obs", default="", help="预先指定的现场观察文本")
    parser.add_argument("--no-prompt", action="store_true", help="跳过交互式现场标注提示")
    parser.add_argument("--dry-run", action="store_true", help="仅预览命令序列，不打开串口")
    parser.add_argument("--analyze", type=Path, default=None, help="离线分析已有 raw.csv")
    args = parser.parse_args()

    if args.analyze is not None:
        return analyze_csv_file(args.analyze)
    if args.dry_run:
        print(
            json.dumps(
                {
                    "dry_run": True,
                    "git_commit": git_commit_short(),
                    "port": args.port,
                    "baud": args.baud,
                    "commands": build_commands(args),
                    "out_root": args.out_root,
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return 0
    return run_capture(args)


if __name__ == "__main__":
    raise SystemExit(main())
