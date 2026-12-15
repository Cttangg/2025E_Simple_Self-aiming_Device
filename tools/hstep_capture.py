"""航向阶跃自动整定采集。每轮重新摆车并回车，断联不重发运动命令。
python tools/hstep_capture.py --groups ABCDE --runs 3 --dry-run
python tools/hstep_capture.py --groups ABC --angle -72
python tools/hstep_capture.py --custom 9000 200 40 350
python tools/hstep_capture.py --replay build/hstep_capture/批次/run_001/capture.json
"""
import argparse
import csv
from datetime import datetime
import json
from math import degrees
from pathlib import Path
from statistics import median
import time

from ac_capture import Recorder

PRESETS = {
  "A": (8000, 200, 20, 300),
  "B": (8000, 200, 40, 300),
  "C": (8000, 200, 40, 350),
  "D": (10000, 200, 40, 350),
  "E": (12000, 200, 40, 350),
  "F": (12000, 400, 40, 350),
}
COLUMNS = ("elapsed_ms", "target_deg", "yaw_deg", "rate_dps", "dv_mmps", "base_mmps",
           "left_target", "left_actual", "right_target", "right_actual", "state", "encoder_dps")
TIMES = ("t5_ms", "t15_ms", "t30_ms", "t45_ms")
METRICS = (*TIMES, "turn200_deg", "peak_dps", "overshoot_deg", "end_error_deg")


def fields(row, count):
  line = row["line"]
  parts = line[3:].split(",") if line.startswith("fw:") else []
  return parts if len(parts) == count else None


def frame(row):
  parts = fields(row, 11)
  if not parts:
    return None
  try:
    ms, target, yaw, rate, dv, base, lt, lv, rt, rv, state = map(int, parts)
  except ValueError:
    return None
  if not (0 <= ms <= 2800 and abs(target) <= 900 and abs(yaw) <= 1800 and
          abs(dv) <= 250 and 0 <= base <= 600 and 0 <= state <= 5):
    return None
  # 轮距采用当前 chassis_config.h 的 80 mm。编码器推算值假定没有滑移。
  return (ms, target / 10, yaw / 10, rate / 10, dv, base, lt, lv, rt, rv, state,
          round(degrees((rv - lv) / 80), 2))


def stationary(rows):
  samples = [p for r in rows if (p := fields(r, 15))]
  try:
    return len(samples) >= 3 and all(float(p[i]) == 0 for p in samples[-3:] for i in (0, 2, 4, 6))
  except ValueError:
    return False


def prepare(rec, cfg):
  rec.send("\nstop")
  rec.send("scope 9")
  info = [p for r in rec.read(0.6) if (p := fields(r, 11))]
  if len(info) < 3 or any(abs(int(p[5])) > 1800 or p[7] == "1" or p[8] == "1"
                          for p in info[-3:]) or len({p[0] for p in info[-3:]}) != 3:
    raise RuntimeError("未确认 IMU 就绪和外环停止")
  rec.send("scope 0")
  if not stationary(rec.read(0.6)):
    raise RuntimeError("未确认双轮速度和 PWM 归零")
  rec.send("scope 10")
  idle = [s for r in rec.read(0.5) if (s := frame(r))]
  if len(idle) < 3 or any(s[10] in (1, 2) or s[6] or s[8] for s in idle[-3:]):
    raise RuntimeError("未确认 scope 10 空闲，请检查固件")
  # 固件无参数回显。分开发送，避免串口缓冲积压。
  for cmd in commands(cfg)[:2]:
    rec.send(cmd)
    if not any(frame(r) for r in rec.read(0.2)):
      raise RuntimeError("参数下发期间遥测中断")


def commands(cfg):
  return (f"hsteppd {cfg['kp']} {cfg['kd']}", f"hstepcfg {cfg['step']} {cfg['floor']}",
          f"hstep {cfg['speed']} {cfg['angle']}")


def collect(rec, cfg):
  rec.phase = "run"
  rec.send(commands(cfg)[2])
  start = last = time.monotonic()
  seen = False
  while time.monotonic() - start < 5.0:
    for row in rec.read(0.02):
      s = frame(row)
      if not s:
        continue
      if not seen and s[10] not in (1, 2):
        continue  # 蓝牙缓冲内可能仍有上一轮的终态。
      seen = True
      last = time.monotonic()
      if s[10] == 3:
        return
      if s[10] not in (1, 2):
        raise RuntimeError({0: "意外复位", 4: "按键或命令取消", 5: "固件故障"}.get(s[10]))
      if s[10] == 2 and s[1] != cfg["angle"]:
        raise RuntimeError("实际阶跃目标与设置不符")
    if time.monotonic() - last > 1.0:
      raise RuntimeError("未启动或遥测断流")
  raise RuntimeError("未收到本轮完成帧")


def capture(port_name, folder, cfg):
  import serial
  result = {"config": dict(cfg, switch_ms=800, end_ms=2800), "error": "", "stopped": False, "records": [], "commands": []}
  rec = port = None
  try:
    port = serial.Serial(port_name, 115200, timeout=0.01, write_timeout=0.5)
    rec = Recorder(port, folder)
    prepare(rec, cfg)
    collect(rec, cfg)
  except (Exception, KeyboardInterrupt) as exc:
    result["error"] = repr(exc)
  finally:
    if rec:
      rec.phase = "stop"
      try:
        rec.send("\nstop")
        rec.send("scope 0")
        result["stopped"] = stationary(rec.read(1.0))
      except (Exception, KeyboardInterrupt) as exc:
        result["error"] += f" 停机检查失败 {exc!r}"
      result.update(records=rec.records, commands=rec.commands)
      rec.close()
    if port:
      port.close()
  (folder / "capture.json").write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
  return result


def analyze(data):
  cfg = data["config"]
  switch = cfg.get("switch_ms", 500)
  end = cfg.get("end_ms", 1500)
  samples = []
  for row in data["records"]:
    s = frame(row) if row["phase"] == "run" else None
    if not s or (not samples and s[10] not in (1, 2)):
      continue
    samples.append(s)
    if s[10] not in (1, 2):
      break
  before = [s for s in samples if s[10] == 1]
  turn = [s for s in samples if s[10] == 2]
  gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
  terminal = samples[-1][10] if samples else None
  valid = bool(not data["error"] and data["stopped"] and terminal == 3 and
               samples[-1][0] == end and before and turn and samples[0][0] <= 50 and
               all(0 < gap <= 30 for gap in gaps) and
               all(s[0] < switch and s[1] == 0 for s in before) and
               all(s[0] >= switch and s[1] == cfg["angle"] for s in turn))
  report = dict(cfg, valid=valid, stopped=data["stopped"], error=data["error"],
                terminal=terminal, frames=len(samples), max_gap_ms=max(gaps, default=None))
  report.update(dict.fromkeys(METRICS))
  report.update(switch_ms=switch, end_ms=end, excluded_tail_ms=100)
  # CSV 保留完整记录，统计时排除末尾 100 ms 的刹车影响。
  turn = [s for s in turn if s[0] < end - 100]
  report["evaluated_until_ms"] = turn[-1][0] if turn else None
  if before and turn:
    sign = 1 if cfg["angle"] > 0 else -1
    # 只用板上时标，基准为阶跃前最后一帧。时间为首次观测，不插值。
    progress = [(s[0] - switch, sign * (s[2] - before[-1][2])) for s in turn]
    for name, threshold in zip(TIMES, (5, 15, 30, 45)):
      report[name] = next((ms for ms, angle in progress if angle >= threshold), None)
    ms, angle = min(progress, key=lambda x: abs(x[0] - 200))
    report["turn200_deg"] = round(angle, 2) if abs(ms - 200) <= 15 else None
    report["peak_dps"] = max(sign * s[3] for s in turn)
    report["overshoot_deg"] = round(max(0, max(sign * (s[2] - cfg["angle"]) for s in turn)), 2)
    report["end_error_deg"] = round(cfg["angle"] - turn[-1][2], 2) if terminal == 3 else None
  return report, samples


def save(folder, data):
  report, samples = analyze(data)
  with (folder / "step.csv").open("w", newline="", encoding="utf-8-sig") as f:
    writer = csv.writer(f)
    writer.writerow(COLUMNS)
    writer.writerows(samples)
  (folder / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
  print("有效" if report["valid"] else "无效", report["error"],
        "  ".join(f"{k}={report[k]}" for k in METRICS))
  return report


def summarize(folder, reports):
  with (folder / "runs.csv").open("w", newline="", encoding="utf-8-sig") as f:
    writer = csv.DictWriter(f, fieldnames=reports[0].keys())
    writer.writeheader()
    writer.writerows(reports)
  lines = ["# 航向阶跃测试", "", "仅统计有效轮次。时间从各轮板上阶跃时刻计算，单位 ms。",
           "各项取可观测值的中位数，未达到阈值显示为 —。参数为串口下发值，固件未回显。",
           "", "|组别|有效/总数|达30°轮数|5°|15°|30°|45°|200 ms 转角°|峰值°/s|超调°|末误差°|",
           "|---|---|---|---|---|---|---|---|---|---|---|"]
  for group in dict.fromkeys(r["group"] for r in reports):
    all_runs = [r for r in reports if r["group"] == group]
    good = [r for r in all_runs if r["valid"]]
    cells = [group, f"{len(good)}/{len(all_runs)}", str(sum(r["t30_ms"] is not None for r in good))]
    for key in METRICS:
      values = [r[key] for r in good if r[key] is not None]
      cells.append(f"{median(values):.2f}" if values else "—")
    lines.append("|" + "|".join(cells) + "|")
  (folder / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--port", default="COM19")
  mode = ap.add_mutually_exclusive_group()
  mode.add_argument("--groups", default="A", help="按顺序选择预设 A 至 F，例如 ABCDE")
  mode.add_argument("--custom", nargs=4, type=int, metavar=("KP", "KD", "STEP", "FLOOR"))
  ap.add_argument("--runs", type=int, default=1, help="每组重复次数，轮换各组")
  ap.add_argument("--angle", type=int, default=72)
  ap.add_argument("--speed", type=int, default=600)
  ap.add_argument("--out", type=Path, default=Path("build/hstep_capture"))
  ap.add_argument("--label", default="")
  offline = ap.add_mutually_exclusive_group()
  offline.add_argument("--dry-run", action="store_true", help="只预览参数，不打开串口")
  offline.add_argument("--replay", type=Path, help="离线分析单轮 capture.json")
  args = ap.parse_args()
  folder = args.out / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
  if args.replay:
    data = json.loads(args.replay.read_text(encoding="utf-8"))
    folder.mkdir(parents=True)
    summarize(folder, [save(folder, data)])
    print(folder)
    return 0
  groups = args.groups.upper()
  if not args.custom and (not groups or len(set(groups)) != len(groups) or set(groups) - PRESETS.keys()):
    ap.error("组别请使用不重复的 A 至 F")
  if not (1 <= args.runs <= 100 and 1 <= abs(args.angle) <= 90 and 200 <= args.speed <= 600):
    ap.error("每组 1..100 次，转角 ±1..90°，速度 200..600 mm/s")
  if args.custom:
    kp, kd, step, floor = args.custom
    if not (0 <= kp <= 20000 and 0 <= kd <= 2000 and 1 <= step <= 60 and 300 <= floor <= 400):
      ap.error("KP 0..20000，KD 0..2000，STEP 1..60，FLOOR 300..400")
  plan = []
  for group in ("custom",) if args.custom else groups:
    kp, kd, step, floor = args.custom or PRESETS[group]
    cfg = dict(group=group, kp=kp, kd=kd, step=step, floor=floor, speed=args.speed,
               angle=args.angle, label=args.label)
    plan.append(cfg)
    print(group, " / ".join(commands(cfg)))
  plan *= args.runs
  print(f"共 {len(plan)} 轮")
  if args.dry_run:
    return 0
  reports = []
  for n, cfg in enumerate(plan, 1):
    try:
      answer = input(f"第 {n}/{len(plan)} 轮 {cfg['group']} 组，确认 SWD 断开、串口已释放、"
                     "IMU READY、场地清空且车已摆好。回车启动，其他输入退出 ")
    except (KeyboardInterrupt, EOFError):
      break
    if answer:
      break
    run = folder / f"run_{n:03d}"
    run.mkdir(parents=True)
    print(run)
    data = capture(args.port, run, cfg)
    if not data["stopped"]:
      print("未确认停车，请立即检查车辆，仍在运动时断电。")
    report = save(run, data)
    reports.append(dict(run=n, **report))
    summarize(folder, reports)
    if not report["valid"]:
      print("批次终止，请检查原始帧、终态和采样间隔。")
      return 1
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
