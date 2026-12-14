"""AC入线采集：每轮仅启动一次，默认15度门槛；支持旧capture.json离线分析。"""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import time


TERMINAL = {2: "捕线停车", 3: "固件超时", 4: "控制故障", 5: "控制被取消",
            7: "旧版角度完成", 9: "循迹全白停车"}
AC_FIELDS = ("board_ms", "elapsed_ms", "line_ms", "correction_ms", "error_01deg",
             "rate_01dps", "dv_mmps", "base_mmps", "gray", "state")
LINE_FIELDS = ("board_ms", "error_01mm", "dv_mmps", "base_mmps", "gray", "state")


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
    seen |= f["state"] in (1, 6, 8)
    if not seen:
      continue  # 命令发出后可能仍有上一轮冻结帧在蓝牙缓冲中。
    ac.append(f)
    if f["state"] in TERMINAL:
      break
  result = {"requested_gate_deg": gate, "entry_mask": entry_mask, "events": [], "first_observed_contact": None,
            "central_windows": [], "terminal_state": None, "tracking_ms": None,
            "central_before_gate_observed": False,
            "limits": ["首次触线位图及门槛转角来自10ms遥测近似，不是中断现场快照。",
                       "首个修正误差用作转角起点近似；门槛穿越时间仅为观测区间。",
                       "固件命令无回执，门槛值是发送请求值，不能读取确认。",
                       "scope7在循迹阶段冻结航向四字段，不能当作实时循迹输出。",
                       "全白不能区分圆弧末端与中途偏出，需结合现场观察。"]}
  if not ac:
    result["reason"] = "未观测到本次AC运行状态"
    return result
  start_board = (ac[0]["board_ms"] - ac[0]["elapsed_ms"]) & 0xffffffff

  def event(name, elapsed, detail="", confidence="固件时标"):
    result["events"].append({"event": name, "elapsed_ms": elapsed,
                             "board_ms": (start_board + elapsed) & 0xffffffff,
                             "detail": detail, "basis": confidence})

  event("启动", 0)
  correction = next((f for f in ac if f["state"] in (6, 8)), None)
  tracking = next((f for f in ac if f["state"] == 8), None)
  end = ac[-1] if ac[-1]["state"] in TERMINAL else None
  if correction:
    event("首次捕线", correction["line_ms"])
    contact = {"bitmap": f'{correction["gray"]:08b}', "pins": pins(correction["gray"]),
               "sample_delay_ms": correction["elapsed_ms"] - correction["line_ms"],
               "sample_state": correction["state"]}
    contact["usable_for_entry_group"] = correction["state"] == 6 and 0 <= contact["sample_delay_ms"] <= 20
    result["first_observed_contact"] = contact
    event("首次观测触线位图", correction["elapsed_ms"], contact["pins"], "遥测观测，非精确首次触线")
  fix = [f for f in ac if f["state"] == 6]
  initial = fix[0]["error_01deg"] if fix else None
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
      event("中央探头见黑", f["elapsed_ms"], pins(f["gray"]), "遥测观测")
    elif not central and window is not None:
      window["first_white_elapsed_ms"] = f["elapsed_ms"]
      event("中央探头离线", f["elapsed_ms"], pins(f["gray"]), "遥测观测")
      window = None
    if central and window is not None:
      window["last_black_elapsed_ms"] = f["elapsed_ms"]
    if central and progress is not None and progress < gate * 10:
      result["central_before_gate_observed"] = True
    previous = f
  if tracking:
    handoff = tracking["line_ms"] + tracking["correction_ms"]
    result["handoff_elapsed_ms"] = handoff
    result["handoff_error_deg"] = tracking["error_01deg"] / 10
    event("接入循迹", handoff, f"中央触发；交接误差{tracking['error_01deg'] / 10:.1f}度")
  if end:
    result["terminal_state"] = end["state"]
    result["reason"] = TERMINAL[end["state"]]
    event("自动结束/取消", end["elapsed_ms"], result["reason"])
    if tracking:
      result["tracking_ms"] = end["elapsed_ms"] - result["handoff_elapsed_ms"]
  else:
    result["reason"] = "无固件终态，查看主机停止原因"
  if not tracking and result["central_before_gate_observed"]:
    result["diagnosis"] = "观测到门槛前中央见黑，但未观测到接管；检查中央窗口是否在门槛前结束。"
  elif tracking:
    result["diagnosis"] = "已接入循迹；按循迹持续时间和现场现象区分接管后丢线或到达末端。"
  else:
    result["diagnosis"] = "尚无足够证据定位中央窗口与门槛的关系。"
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
  (folder / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
  for kind, names in (("ac", AC_FIELDS), ("line", LINE_FIELDS)):
    with (folder / f"{kind}.csv").open("w", encoding="utf-8-sig", newline="") as handle:
      writer = csv.DictWriter(handle, fieldnames=names)
      writer.writeheader()
      for item in capture["records"]:
        f = frame(item["line"])
        if item.get("phase") == "run" and f and f["kind"] == kind:
          writer.writerow({n: f'{f[n]:08b}' if n == "gray" else f[n] for n in names})
  lines = ["# AC入线采集结果", "", f"标注：{report['label']}",
           f"现场观察：{report['observation']}",
           f"配置：acgate {capture.get('gate', 20)}；{capture.get('command', '旧记录')}",
           f"接管探头掩码：0x{report['entry_mask']:02X}（{pins(report['entry_mask'])}）",
           f"结果：{report.get('reason')}；主机结束原因：{report['host_end']}；PWM归零确认：{report['pwm_zero_verified']}", "",
           f"首次观测触线：{report['first_observed_contact']}",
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


def run_once(args, folder):
  import serial  # 离线分析不依赖pyserial，也不会打开串口。
  folder.mkdir(parents=True, exist_ok=False)
  capture = {"records": [], "gate": args.gate, "entry_mask": 0x3c,
             "command": f"acfix {args.speed} {args.angle} {args.correction}",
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
    rec.send(f"acgate {args.gate}")
    rec.send("scope 7")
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
        seen |= f["state"] in (1, 6, 8)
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
  ap.add_argument("--gate", type=int, help="接管门槛，采集默认15度，无门槛记录的旧数据默认20度")
  ap.add_argument("--speed", type=int, default=600)
  ap.add_argument("--angle", type=int, default=-37)
  ap.add_argument("--correction", type=int, default=35)
  ap.add_argument("--runs", type=int, default=1, help="每轮必须手动重新摆放并回车确认")
  ap.add_argument("--max-seconds", type=float, default=6, help="每轮主机运行上限，超时发送stop")
  ap.add_argument("--label", default="", help="人工标注摆放或现场观察；不会据此推定成功")
  ap.add_argument("--line-scope", action="store_true", help="接管后切scope3记录实时PD，停机再查询scope7")
  ap.add_argument("--out", type=Path, default=Path("build/ac_capture"))
  ap.add_argument("--replay", type=Path, help="仅离线分析capture.json，不打开串口")
  args = ap.parse_args()
  if args.gate is None:
    args.gate = 20 if args.replay else 15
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
  session.mkdir(parents=True)
  with (session / "runs.csv").open("w", encoding="utf-8-sig", newline="") as handle:
    columns = ("run", "label", "first_observed_pins", "contact_sample_delay_ms", "entry_group_usable", "handoff_elapsed_ms",
               "tracking_ms", "terminal_state", "reason", "central_before_gate", "host_end", "pwm_zero_verified", "observation")
    writer = csv.DictWriter(handle, fieldnames=columns)
    writer.writeheader()
    for number in range(1, args.runs + 1):
      answer = input(f"第{number}轮：确认SWD断开、串口已释放、已重新摆正且灰度全白；回车启动，q退出：")
      if answer.lower().strip() == "q":
        break
      capture, report, interrupted = run_once(args, session / f"run_{number:03d}")
      if capture["pwm_zero_verified"] and report.get("terminal_state") in (3, 4, 9):
        try:
          capture["observation"] = input("现场结果（正常/偏出/未接管及备注，回车可跳过）：").strip()
        except KeyboardInterrupt:
          interrupted = True
        report = save_report(session / f"run_{number:03d}", capture)
      contact = report.get("first_observed_contact") or {}
      writer.writerow(dict(zip(columns, (number, args.label, contact.get("pins"), contact.get("sample_delay_ms"),
        contact.get("usable_for_entry_group"),
        report.get("handoff_elapsed_ms"), report.get("tracking_ms"), report.get("terminal_state"), report.get("reason"),
        report.get("central_before_gate_observed"), capture["host_end"], capture["pwm_zero_verified"],
        capture.get("observation", "")))))
      handle.flush()
      if interrupted or not capture["pwm_zero_verified"] or report.get("terminal_state") not in (3, 4, 9):
        print("本轮中断或结果异常，结束批次，不自动开始下一轮。")
        return 1
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
