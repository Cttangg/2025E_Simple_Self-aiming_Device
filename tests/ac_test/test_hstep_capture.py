"""航向阶跃采集离线测试，不访问硬件。"""
import contextlib
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import hstep_capture as h

CFG = dict(group="A", kp=8000, kd=200, step=20, floor=300, speed=600, angle=72)


def stream_new():
  return [
    f"fw:{t},0,0,0,0,600,600,600,600,600,1" if t < 800 else
    f"fw:{t},720,{min(730,t-800)},1000,-200,300,100,90,500,490,2"
    for t in range(10,2800,10)] + ["fw:2800,720,730,0,0,0,0,0,0,0,3"]


def stream(sign=1):
  lines = ["fw:1500,720,700,0,0,0,0,0,0,0,3"]
  for t in range(10, 1500, 10):
    if t < 500:
      lines.append(f"fw:{t},0,0,0,0,600,600,600,600,600,1")
    else:
      yaw = sign * min(730, t - 500)
      lines.append(f"fw:{t},{sign * 720},{yaw},1000,-200,300,100,90,500,490,2")
  return lines + [f"fw:1500,{sign * 720},{sign * 730},0,0,0,0,0,0,0,3"]


class Port:
  def __init__(self, issue):
    self.issue = issue
    self.clock = 0
    self.pending = b""
    self.sent = []
    self.closed = False

  @property
  def in_waiting(self):
    return len(self.pending)

  def write(self, data):
    cmd = data.decode().strip()
    self.sent.append(cmd)
    lines = []
    if cmd == "scope 9":
      yaw = 9999 if self.issue == "imu" else 100
      lines = [f"fw:{t},0,0,0,0,{yaw},0,0,0,00000000,0" for t in range(3)]
    elif cmd == "scope 0":
      pwm = int(self.issue == "moving" and self.sent.count(cmd) > 1)
      lines = [f"fw:0.00000,1,{pwm},0,0.00000,1,0,0,00000000,0,0,0,0,0,0"] * 3
    elif cmd == "scope 10" or cmd.startswith(("hsteppd ", "hstepcfg ")):
      lines = ["fw:0,0,0,0,0,0,0,0,0,0,0"] * 3
    elif cmd.startswith("hstep "):
      if self.issue == "disconnect":
        raise OSError("模拟蓝牙断联")
      if self.issue == "interrupt":
        raise KeyboardInterrupt()
      lines = stream_new()
      if self.issue == "cancel":
        lines = lines[:4] + ["fw:35,0,0,0,0,0,0,0,0,0,4"]
      elif self.issue == "gap":
        del lines[60:65]
      elif self.issue == "silent":
        lines = lines[:1]
    self.pending += "".join(line + "\r\n" for line in lines).encode()
    return len(data)

  def read(self, n):
    self.clock += 0.01
    n = min(173, n)
    part, self.pending = self.pending[:n], self.pending[n:]
    return part

  def close(self):
    self.closed = True


class TestStep(unittest.TestCase):
  def test_capture(self):
    for case in ("ok", "imu", "disconnect", "cancel", "gap", "moving", "silent", "interrupt"):
      with self.subTest(case=case), tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        port = Port(case)
        fake = SimpleNamespace(Serial=lambda *a, **kw: port)
        with patch.dict(sys.modules, {"serial": fake}), patch.object(h.time, "monotonic", lambda: port.clock), \
             contextlib.redirect_stdout(io.StringIO()):
          data = h.capture("FAKE", folder, CFG)
          report = h.save(folder, data)
          h.summarize(folder, [report])
        self.assertTrue(port.closed)
        self.assertEqual(port.sent.count("hstep 600 72"), int(case != "imu"))
        self.assertEqual(port.sent[-2:], ["stop", "scope 0"])
        self.assertEqual(report["valid"], case == "ok")
        self.assertEqual(report["stopped"], case != "moving")
        if case == "ok":
          self.assertEqual(port.sent[4:7], list(h.commands(CFG)))
          self.assertEqual(report["t30_ms"], 300)
          self.assertEqual(report["overshoot_deg"], 1)
          self.assertEqual(report["frames"], 280)
          self.assertEqual(report["max_gap_ms"], 10)
          self.assertEqual(h.analyze(json.loads((folder / "capture.json").read_text(encoding="utf-8")))[0], report)
          with patch.object(sys, "argv", ["script", "--out", tmp, "--replay", str(folder / "capture.json")]), \
               patch.object(h, "capture", side_effect=AssertionError), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(h.main(), 0)

  def test_reverse(self):
    rows = [dict(phase="run", line=line) for line in stream(-1)]
    data = dict(config=dict(CFG, angle=-72), records=rows, stopped=True, error="")
    report, samples = h.analyze(data)
    self.assertTrue(report["valid"])
    self.assertEqual(report["turn200_deg"], 20)
    self.assertEqual(report["t45_ms"], 450)
    self.assertAlmostEqual(samples[60][-1], 286.48)
    data["config"]["angle"] = 72
    self.assertFalse(h.analyze(data)[0]["valid"])

  def test_braking_tail_excluded(self):
    rows = [dict(phase="run", line=line) for line in stream_new()]
    data = dict(config=dict(CFG, switch_ms=800, end_ms=2800), records=rows, stopped=True, error="")
    base = h.analyze(data)[0]
    for row in rows:
      v = row["line"].split(",")
      if int(v[0][3:]) >= 2700:
        v[2], v[3] = "1200", "2000"
        row["line"] = ",".join(v)
    report, samples = h.analyze(data)
    self.assertTrue(report["valid"])
    self.assertEqual(report["evaluated_until_ms"], 2690)
    for k in h.METRICS:
      self.assertEqual(report[k], base[k])
    self.assertEqual(samples[-1][2], 120)
    data["config"].pop("switch_ms")
    data["config"].pop("end_ms")
    self.assertFalse(h.analyze(data)[0]["valid"])

  def test_plan(self):
    with patch.object(sys, "argv", ["script", "--dry-run", "--groups", "ABCDEF", "--runs", "3"]), \
         patch.object(h, "capture", side_effect=AssertionError), contextlib.redirect_stdout(io.StringIO()):
      self.assertEqual(h.main(), 0)
    for options in ("--groups X", "--speed 601", "--angle 0", "--custom 8000 200 61 300"):
      with patch.object(sys, "argv", ["script", *options.split()]), contextlib.redirect_stderr(io.StringIO()):
        with self.assertRaises(SystemExit):
          h.main()

  def test_batch_stops_at_bad_run(self):
    ports = [Port(case) for case in ("ok", "ok", "ok", "gap")]
    with tempfile.TemporaryDirectory() as tmp:
      fake = SimpleNamespace(Serial=lambda *args, **kw: next(sequence))
      sequence = iter(ports)
      args = ["script", "--groups", "ABC", "--runs", "2", "--out", tmp]
      with patch.dict(sys.modules, {"serial": fake}), patch.object(sys, "argv", args), \
           patch.object(h.time, "monotonic", lambda: sum(p.clock for p in ports)), \
           patch("builtins.input", return_value="") as prompt, contextlib.redirect_stdout(io.StringIO()):
        self.assertEqual(h.main(), 1)
      self.assertEqual(prompt.call_count, 4)
      folder, = Path(tmp).iterdir()
      with (folder / "runs.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
      self.assertEqual([r["group"] for r in rows], list("ABCA"))
      self.assertEqual([r["valid"] for r in rows], ["True"] * 3 + ["False"])
      self.assertIn("|A|1/2|", (folder / "summary.md").read_text(encoding="utf-8"))
      for n, port in enumerate(ports, 1):
        self.assertEqual(port.sent.count("hstep 600 72"), 1)
        for name in ("serial.bin", "serial.jsonl", "capture.json", "step.csv", "report.json"):
          self.assertGreater((folder / f"run_{n:03d}" / name).stat().st_size, 0)


if __name__ == "__main__":
  unittest.main()
