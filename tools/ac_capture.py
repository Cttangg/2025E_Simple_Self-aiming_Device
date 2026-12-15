"""AC、BD 和第二圈 AC 入线采集：每轮仅启动一次，默认30度门槛；支持旧capture.json离线分析。"""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import time


# 命令、对角线角、修正角、接管掩码、起跑姿态、终点。角度相对各自的起跑方向。
ROUTES = {
  "ac": ("acfix", -37, 35, 0x06, "A点朝B", "B"),
  "bd": ("bdfix", -142, 135, 0x60, "C点沿A→B方向，前方为CB弧", "A"),
  "ac2": ("ac2fix", 142, -135, 0x06, "D点沿C→D方向，前方为DA弧", "B"),
}
TERMINAL = {2: "捕线停车", 3: "固件超时", 4: "控制故障", 5: "控制被取消",
            7: "旧版角度完成", 9: "循迹全白停车"}
AC_FIELDS = ("board_ms", "elapsed_ms", "line_ms", "correction_ms", "error_01deg",
             "rate_01dps", "dv_mmps", "base_mmps", "gray", "state")
LINE_FIELDS = ("board_ms", "error_01mm", "dv_mmps", "base_mmps", "gray", "state")
FIX_FIELDS = ("elapsed_ms", "correction_ms", "turn_est_deg", "gray", "center_pin",
              "central_black", "error_01deg", "rate_01dps", "dv_mmps", "base_mmps")
METRICS = ("arc_entry_ms", "arc_exit_ms", "exit_error_deg", "diagonal_ms", "contact_ms", "initial_error_deg", "gate_first_observed_elapsed_ms",
           "correction_ms", "handoff_turn_est_deg", "handoff_error_deg", "handoff_rate_dps",
           "fix_frames", "max_fix_gap_ms", "first_central_turn_deg", "last_central_turn_deg")


def frame(line):
  if not line.startswith("fw:"):
    return None
  fields = line[3:].strip().split(",")
  names = AC_FIELDS if len(fields) == 10 else LINE_FIELDS if len(fields) == 6 else None
  if names is None:
    return None
  try:
    values = {}
    for name, value in zip(names, fields):
      if name == "gray":
        if len(value) != 8 or set(value) - {"0", "1"}:
          return None
        values[name] = int(value, 2)
      else:
        values[name] = int(value)
        if name.endswith("_ms"):
          values[name] &= 0xffffffff
    return {"kind": "ac" if names == AC_FIELDS else "line", **values}
  except ValueError:
    return None


def pins(bitmap):
  return "+".join(f"PIN{i}" for i in range(8) if bitmap & (1 << i)) or "全白"


def center_pin(bitmap):
  active = [i for i in range(8) if bitmap & (1 << i)]
  return round(sum(active) / len(active), 3) if active else None


def wrap(angle):
  return (angle + 1800) % 3600 - 1800


def analyze(records, gate=20, entry_mask=0x18):
  ac = []
  seen = False
  for item in records:
    if item.get("phase") != "run":
      continue
    f = frame(item["line"])
    if not f or f["kind"] != "ac":
      continue
    seen |= f["state"] in (1, 6, 8, 10, 11)
    if not seen:
      continue  # 命令发出后可能仍有上一轮冻结帧在蓝牙缓冲中。
    ac.append(f)
    if f["state"] in TERMINAL:
      break
  result = {"requested_gate_deg": gate, "entry_mask": entry_mask, "events": [], "first_observed_contact": None,
            "central_windows": [], "terminal_state": None, "tracking_ms": None, "fix_samples": [],
            "central_before_gate_observed": False,
            "limits": ["首次触线位图及门槛转角来自10ms遥测近似，不是中断现场快照。",
                       "首个修正误差用作转角起点近似；门槛穿越时间仅为观测区间。",
                       "固件命令无回执，增益和门槛均为请求值。STEP 和最低基速由固件决定。",
                       "修正重心按 PIN0 左至 PIN7 右计算，全白留空。接管后首帧灰度可能已经变化。",
                       "scope7在循迹阶段冻结航向四字段，不能当作实时循迹输出。",
                       "全白不能区分圆弧末端与中途偏出，需结合现场观察。"]}
  if not ac:
    result["reason"] = "未观测到本次运行状态"
    return result
  start_board = (ac[0]["board_ms"] - ac[0]["elapsed_ms"]) & 0xffffffff

  def event(name, elapsed, detail="", confidence="固件时标"):
    result["events"].append({"event": name, "elapsed_ms": elapsed,
                             "board_ms": (start_board + elapsed) & 0xffffffff,
                             "detail": detail, "basis": confidence})

  event("启动", 0)
  arc = next((f for f in ac if f["state"] == 11), None)
  diagonal = next((f for f in ac if f["state"] == 1), None)
  if arc:
    result["arc_entry_ms"] = arc["elapsed_ms"]
    event("首弧循迹", arc["elapsed_ms"], confidence="首个状态11样本")
  if diagonal and (arc or ac[0]["state"] == 10):
    result["arc_exit_ms"] = diagonal["elapsed_ms"]
    result["exit_error_deg"] = diagonal["error_01deg"] / 10
    event("出弧转入对角线", diagonal["elapsed_ms"], f"目标误差{result['exit_error_deg']}度", "首个状态1样本")
  correction = next((f for f in ac if f["state"] in (6, 8)), None)
  tracking = next((f for f in ac if f["state"] == 8), None)
  end = ac[-1] if ac[-1]["state"] in TERMINAL else None
  if correction:
    result["contact_ms"] = correction["line_ms"]
    if "arc_exit_ms" in result:
      result["diagonal_ms"] = correction["line_ms"] - result["arc_exit_ms"]
    event("对角线末端捕线", correction["line_ms"])
    contact = {"bitmap": f'{correction["gray"]:08b}', "pins": pins(correction["gray"]),
               "sample_delay_ms": correction["elapsed_ms"] - correction["line_ms"],
               "sample_state": correction["state"]}
    contact["center_pin"] = center_pin(correction["gray"])
    contact["usable_for_entry_group"] = (correction["state"] == 6 and correction["gray"] != 0
                                         and 0 <= contact["sample_delay_ms"] <= 20)
    result["first_observed_contact"] = contact
    event("首次观测触线位图", correction["elapsed_ms"], contact["pins"], "遥测观测，非精确首次触线")
  fix = [f for f in ac if f["state"] == 6]
  initial = fix[0]["error_01deg"] if fix else None
  result["fix_frames"] = len(fix)
  if fix:
    result["initial_error_deg"] = initial / 10
    times = [f["correction_ms"] for f in fix]
    if tracking:
      times.append(tracking["correction_ms"])
    result["max_fix_gap_ms"] = max((b - a for a, b in zip(times, times[1:])), default=None)
  direction = 1 if initial and initial > 0 else -1
  previous = None
  window = None
  gate_reported = False
  entry_samples = []
  for f in ac:
    if f["state"] in (6, 8):
      entry_samples.append(f)
    if f["state"] == 8:
      break  # 接管后误差冻结，不再拿循迹中的灰度计算修正窗口。
  for f in entry_samples:
    progress = direction * wrap(initial - f["error_01deg"]) if initial else None
    central = bool(f["gray"] & entry_mask)
    turn = None if progress is None else progress / 10
    if f["state"] == 6:
      sample = {key: f[key] for key in FIX_FIELDS if key in f}
      sample.update(gray=f'{f["gray"]:08b}', center_pin=center_pin(f["gray"]),
                    central_black=central, turn_est_deg=turn)
      result["fix_samples"].append(sample)
      if central:
        result.setdefault("first_central_turn_deg", turn)
        result["last_central_turn_deg"] = turn
    else:
      result["handoff_turn_est_deg"] = turn
    if progress is not None and progress >= gate * 10 and not gate_reported:
      event("首次观测转角达到门槛", f["elapsed_ms"],
            f"估算转角{progress / 10:.1f}度；上一观测用时"
            f"{previous['elapsed_ms'] if previous else '未知'}ms", "首个修正样本为参考的近似")
      gate_reported = True
      result["gate_first_observed_elapsed_ms"] = f["elapsed_ms"]
    if central and window is None:
      window = {"start_elapsed_ms": f["elapsed_ms"], "last_black_elapsed_ms": f["elapsed_ms"],
                "first_white_elapsed_ms": None, "start_turn_est_deg": None if progress is None else progress / 10}
      result["central_windows"].append(window)
      event("接管探头见黑", f["elapsed_ms"], pins(f["gray"]), "遥测观测")
    elif not central and window is not None:
      window["first_white_elapsed_ms"] = f["elapsed_ms"]
      event("接管探头离线", f["elapsed_ms"], pins(f["gray"]), "遥测观测")
      window = None
    if central and window is not None:
      window["last_black_elapsed_ms"] = f["elapsed_ms"]
    if central and progress is not None and progress < gate * 10:
      result["central_before_gate_observed"] = True
    previous = f
  if tracking:
    handoff = tracking["line_ms"] + tracking["correction_ms"]
    result["correction_ms"] = tracking["correction_ms"]
    result["handoff_rate_dps"] = tracking["rate_01dps"] / 10
    result["handoff_elapsed_ms"] = handoff
    result["handoff_error_deg"] = tracking["error_01deg"] / 10
    event("接入循迹", handoff, f"接管探头触发；交接误差{tracking['error_01deg'] / 10:.1f}度")
  if end:
    result["terminal_state"] = end["state"]
    result["reason"] = TERMINAL[end["state"]]
    event("自动结束/取消", end["elapsed_ms"], result["reason"])
    if tracking:
      result["tracking_ms"] = end["elapsed_ms"] - result["handoff_elapsed_ms"]
  else:
    result["reason"] = "无固件终态，查看主机停止原因"
  if not tracking and result["central_before_gate_observed"]:
    result["diagnosis"] = "观测到门槛前接管探头见黑，但未观测到接管；检查接管窗口是否在门槛前结束。"
  elif tracking:
    result["diagnosis"] = "已接入循迹；按循迹持续时间和现场现象区分接管后丢线或到达末端。"
  else:
    result["diagnosis"] = "尚无足够证据定位接管窗口与门槛的关系。"
  result["events"].sort(key=lambda e: e["elapsed_ms"])
  return result


def save_report(folder, capture):
  folder.mkdir(parents=True, exist_ok=True)
  (folder / "capture.json").write_text(json.dumps(capture, ensure_ascii=False, indent=2), encoding="utf-8")
  # 无掩码字段的历史记录沿用旧PIN3/PIN4条件，避免回放时改变分析口径。
  report = analyze(capture["records"], capture.get("gate", 20), capture.get("entry_mask", 0x18))
  report["host_end"] = capture.get("host_end", capture.get("error"))
  report["pwm_zero_verified"] = capture.get("pwm_zero_verified")
  report["label"] = capture.get("label", "")
  report["observation"] = capture.get("observation", "")
  report["requested_hpd"] = capture.get("hpd")
  with (folder / "correction.csv").open("w", encoding="utf-8-sig", newline="") as handle:
    writer = csv.DictWriter(handle, fieldnames=FIX_FIELDS)
    writer.writeheader()
    writer.writerows(report.pop("fix_samples"))
  (folder / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
  for kind, names in (("ac", AC_FIELDS), ("line", LINE_FIELDS)):
    with (folder / f"{kind}.csv").open("w", encoding="utf-8-sig", newline="") as handle:
      writer = csv.DictWriter(handle, fieldnames=names)
      writer.writeheader()
      for item in capture["records"]:
        f = frame(item["line"])
        if item.get("phase") == "run" and f and f["kind"] == kind:
          writer.writerow({n: f'{f[n]:08b}' if n == "gray" else f[n] for n in names})
  lines = ["# 入线采集结果", "", f"标注：{report['label']}",
           f"现场观察：{report['observation']}",
           f"配置：{capture.get('hpd', '增益未知')} / acgate {capture.get('gate', 20)} / {capture.get('command', '旧记录')}",
           f"接管探头掩码：0x{report['entry_mask']:02X}（{pins(report['entry_mask'])}）",
           f"结果：{report.get('reason')}；主机结束原因：{report['host_end']}；PWM归零确认：{report['pwm_zero_verified']}", "",
           f"首次观测触线：{report['first_observed_contact']}",
           f"修正用时 {report.get('correction_ms', '—')} ms，接管估算转角 {report.get('handoff_turn_est_deg', '—')}°，交接角速度 {report.get('handoff_rate_dps', '—')}°/s。",
           f"循迹持续时间：{report['tracking_ms']} ms", "",
           "| 事件 | 启动后ms | 板上ms | 说明 |", "|---|---:|---:|---|"]
  lines += [f"| {e['event']} | {e['elapsed_ms']} | {e['board_ms']} | {e['detail']}（{e['basis']}） |"
            for e in report["events"]]
  lines += ["", report.get("diagnosis", ""), ""] + [f"- {s}" for s in report["limits"]]
  (folder / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
  return report


class Recorder:
  def __init__(self, port, folder):
    self.port = port
    self.phase = "baseline"
    self.pending = b""
    self.records = []
    self.commands = []
    self.raw = (folder / "serial.bin").open("wb")
    self.log = (folder / "serial.jsonl").open("w", encoding="utf-8")

  def send(self, command):
    data = (command + "\n").encode("ascii")
    self.commands.append({"tx": command, "phase": self.phase, "host_monotonic": time.monotonic()})
    if self.port.write(data) != len(data):
      raise RuntimeError("串口命令未完整发送，不重试运动命令")
    print("TX", command)

  def read(self, seconds):
    first = len(self.records)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
      data = self.port.read(max(1, min(self.port.in_waiting, 4096)))
      if not data:
        continue
      self.raw.write(data)
      self.raw.flush()
      self.pending += data
      while b"\n" in self.pending:
        line, self.pending = self.pending.split(b"\n", 1)
        row = {"line": line.decode("ascii", errors="replace").strip(), "phase": self.phase,
               "host_monotonic": time.monotonic()}
        self.records.append(row)
        self.log.write(json.dumps(row, ensure_ascii=False) + "\n")
        self.log.flush()
    return self.records[first:]

  def close(self):
    self.raw.close()
    self.log.close()


def commands(args):
  return (f"hpd {args.hpd[0]} {args.hpd[1]}", f"acgate {args.gate}", "scope 7",
          f"{ROUTES[args.route][0]} {args.speed} {args.angle} {args.correction}")


def run_once(args, folder):
  import serial  # 离线分析不依赖pyserial，也不会打开串口。
  folder.mkdir(parents=True, exist_ok=False)
  hpd, gate, scope, motion = commands(args)
  capture = {"records": [], "gate": args.gate, "route": args.route, "entry_mask": ROUTES[args.route][3],
             "hpd": hpd, "command": motion,
             "label": args.label, "motion_attempted": False, "pwm_zero_verified": False,
             "host_end": None, "commands": []}
  port = None
  rec = None
  interrupted = False
  try:
    port = serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.5)
    rec = Recorder(port, folder)
    rec.send("\nstop")
    rec.send("scope 0")
    baseline = [r["line"][3:].split(",") for r in rec.read(1.5)
                if r["line"].startswith("fw:") and len(r["line"][3:].split(",")) == 15]
    if len(baseline) < 3 or any(int(f[8], 2) or float(f[2]) or float(f[6]) for f in baseline[-3:]):
      raise RuntimeError("启动前需连续观测八路全白、两轮PWM为零")
    rec.send(hpd)
    rec.send(gate)
    rec.send(scope)
    if sum(bool(frame(r["line"]) and frame(r["line"])["kind"] == "ac") for r in rec.read(0.5)) < 3:
      raise RuntimeError("未识别scope7遥测，拒绝启动")
    rec.phase = "run"
    capture["motion_attempted"] = True
    rec.send(capture["command"])  # 每轮仅发送一次，失败也不自动重发。
    began = last_frame = time.monotonic()
    seen = line_scope = queried = False
    while time.monotonic() - began < args.max_seconds:
      for row in rec.read(0.01):
        f = frame(row["line"])
        if not f:
          continue
        last_frame = time.monotonic()
        if f["kind"] == "line":
          if line_scope and f["state"] != 1 and not queried:
            rec.send("scope 7")
            queried = True
          continue
        seen |= f["state"] in (1, 6, 8, 10, 11)
        if seen and f["state"] in TERMINAL:
          capture["host_end"] = "已观测固件终态"
          break
        if f["state"] == 8 and args.line_scope and not line_scope:
          rec.send("scope 3")
          line_scope = True
      if capture["host_end"]:
        break
      if time.monotonic() - last_frame > 1.5:
        raise RuntimeError("连续1.5秒无有效遥测，结束本轮并尝试停车")
    if not capture["host_end"]:
      capture["host_end"] = "主机运行时限到达，非固件自动退出"
  except KeyboardInterrupt:
    capture["host_end"] = "用户中断"
    interrupted = True
  except Exception as exc:
    capture["host_end"] = repr(exc)
  finally:
    if rec is not None:
      rec.phase = "stop"
      try:
        rec.send("\nstop")
        rec.send("scope 0")
        final = [r["line"][3:].split(",") for r in rec.read(1.0)
                 if r["line"].startswith("fw:") and len(r["line"][3:].split(",")) == 15]
        capture["pwm_zero_verified"] = len(final) >= 3 and all(
          float(f[2]) == 0 and float(f[6]) == 0 for f in final[-3:])
      except Exception as exc:
        capture["stop_error"] = repr(exc)
      capture["records"] = rec.records
      capture["commands"] = rec.commands
      rec.close()
    if port is not None:
      port.close()
    report = save_report(folder, capture)
    print(f"结果：{report.get('reason')}；{capture['host_end']}；PWM归零={capture['pwm_zero_verified']}")
    for event in report["events"]:
      print(f"  {event['elapsed_ms']:5d} ms  {event['event']}  {event['detail']}")
    print("记录：", folder)
  return capture, report, interrupted


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
  ap.add_argument("--port", default="COM19")
  ap.add_argument("--hpd", type=int, nargs=2, default=(12000, 200), metavar=("KP", "KD"),
                  help="每轮下发正式航向增益，STEP 和最低基速沿用固件")
  ap.add_argument("--gate", type=int, help="接管门槛，采集默认30度，无门槛记录的旧数据默认20度")
  ap.add_argument("--speed", type=int, default=600)
  ap.add_argument("--route", choices=ROUTES, default="ac", help="ac 首圈，bd 从C起跑，ac2 从D模拟后续圈")
  ap.add_argument("--angle", type=int, help="相对起跑方向的对角线目标角")
  ap.add_argument("--correction", type=int, help="相对起跑方向的修正目标角")
  ap.add_argument("--runs", type=int, default=1, help="每轮必须手动重新摆放并回车确认")
  ap.add_argument("--max-seconds", type=float, help="每轮主机运行上限，超时发送stop")
  ap.add_argument("--label", default="", help="人工标注摆放或现场观察；不会据此推定成功")
  ap.add_argument("--line-scope", action="store_true", help="接管后切scope3记录实时PD，停机再查询scope7")
  ap.add_argument("--out", type=Path, default=Path("build/ac_capture"))
  offline = ap.add_mutually_exclusive_group()
  offline.add_argument("--replay", type=Path, help="仅离线分析capture.json，不打开串口")
  offline.add_argument("--dry-run", action="store_true", help="预览命令，不打开串口")
  args = ap.parse_args()
  cmd, angle, correction, mask, pose, finish = ROUTES[args.route]
  if args.angle is None:
    args.angle = angle
  if args.correction is None:
    args.correction = correction
  if args.max_seconds is None:
    args.max_seconds = 6 if args.route == "ac" else 12
  if args.gate is None:
    args.gate = 20 if args.replay else 30
  if not (0 <= args.hpd[0] <= 20000 and 0 <= args.hpd[1] <= 2000):
    ap.error("航向增益范围 KP 0..20000，KD 0..2000")
  if not (0 <= args.gate <= 90 and 200 <= args.speed <= 800 and -180 <= args.angle <= 180 and
          -180 <= args.correction <= 180 and 1 <= args.runs <= 100 and 1 <= args.max_seconds <= 15):
    ap.error("参数范围：gate 0..90、speed 200..800、角度±180、runs 1..100、时限1..15秒")
  session = args.out / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
  if args.replay:
    capture = json.loads(args.replay.read_text(encoding="utf-8"))
    capture.setdefault("gate", args.gate)
    report = save_report(session, capture)
    print(report.get("reason"), "报告：", session / "summary.md")
    return 0
  print(f"{args.port} 共 {args.runs} 轮，每轮手动确认。{pose}，终点{finish}，接管探头 {pins(mask)} 任一路，主机上限 {args.max_seconds} s。")
  print(" / ".join(commands(args)))
  if args.dry_run:
    return 0
  session.mkdir(parents=True)
  with (session / "runs.csv").open("w", encoding="utf-8-sig", newline="") as handle:
    columns = ("run", "label", "first_observed_pins", "contact_sample_delay_ms", "entry_group_usable", "handoff_elapsed_ms",
               "tracking_ms", "terminal_state", "reason", "central_before_gate", "host_end", "pwm_zero_verified", "observation",
               "hpd", "gate_deg", "command", "first_center_pin", *METRICS)
    writer = csv.DictWriter(handle, fieldnames=columns)
    writer.writeheader()
    for number in range(1, args.runs + 1):
      answer = input(f"第{number}/{args.runs}轮，确认SWD断开、串口已释放、IMU READY、{pose}摆正、灰度全白且场地清空，回车启动，其他输入退出 ")
      if answer.strip():
        break
      capture, report, interrupted = run_once(args, session / f"run_{number:03d}")
      if capture["pwm_zero_verified"] and report.get("terminal_state") in (3, 4, 9):
        try:
          capture["observation"] = input(f"现场结果（到{finish}/提前丢线/未接管，可补充偏移方向，回车跳过） ").strip()
        except KeyboardInterrupt:
          interrupted = True
        report = save_report(session / f"run_{number:03d}", capture)
      contact = report.get("first_observed_contact") or {}
      writer.writerow({**{key: report.get(key) for key in columns},
                       "run": number, "first_observed_pins": contact.get("pins"),
                       "first_center_pin": contact.get("center_pin"),
                       "contact_sample_delay_ms": contact.get("sample_delay_ms"),
                       "entry_group_usable": contact.get("usable_for_entry_group"),
                       "central_before_gate": report["central_before_gate_observed"],
                       "hpd": capture["hpd"], "gate_deg": capture["gate"], "command": capture["command"]})
      handle.flush()
      if interrupted or not capture["pwm_zero_verified"] or report.get("terminal_state") not in (3, 4, 9):
        print("本轮中断或结果异常，结束批次，不自动开始下一轮。")
        return 1
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
