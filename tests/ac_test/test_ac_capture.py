"""入线脚本的离线时序、蓝牙缓冲及单次运动发送测试，不连接硬件。"""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import ac_capture as c


def record(line, phase="run"):
  return {"line": line, "phase": phase}


def ac(elapsed, error=470, gray="00010000", state=6, board=None, correction=None):
  if board is None:
    board = elapsed + 1000
  if correction is None:
    correction = elapsed - 1000
  return record(f"fw:{board},{elapsed},1000,{correction},{error},100,-80,400,{gray},{state}")


class AnalysisTests(unittest.TestCase):
  def test_parse(self):
    self.assertIsNone(c.frame("key id=1 pressed"))
    self.assertIsNone(c.frame("fw:1,2,3,4"))
    self.assertIsNone(c.frame("fw:1,2,3,4,00000102,1"))
    self.assertIsNone(c.frame("fw:1,2,nan,4,00000000,1"))
    self.assertEqual(c.frame("fw:-1,2,3,4,00001000,1")["board_ms"], 0xffffffff)

  def test_missed_window_before_gate(self):
    rows = [ac(10, state=1), ac(1008), ac(1060, 465), ac(1080, 460, "00000001"),
            ac(1300, 265, "00000001"), ac(3000, 0, "00000000", state=3)]
    report = c.analyze(rows)
    self.assertTrue(report["central_before_gate_observed"])
    self.assertEqual(report["terminal_state"], 3)
    self.assertIsNone(report["tracking_ms"])
    self.assertEqual(report["first_observed_contact"]["pins"], "PIN4")
    self.assertEqual(report["first_observed_contact"]["sample_delay_ms"], 8)
    window = report["central_windows"][0]
    self.assertEqual(window["last_black_elapsed_ms"], 1060)
    self.assertEqual(window["first_white_elapsed_ms"], 1080)
    self.assertIn("未观测到接管", report["diagnosis"])

  def test_success_and_frozen_terminal_timestamp(self):
    rows = [ac(300, state=9), ac(10, state=1), ac(1008), ac(1080, 460, "00000001"),
            ac(1300, 265, "00000011"), ac(1388, 160, "00001000", state=8, correction=378),
            ac(2000, 160, "00000000", state=9, board=3100, correction=378),
            ac(4000, state=9)]
    report = c.analyze(rows)
    self.assertEqual(report["handoff_elapsed_ms"], 1378)
    self.assertEqual(report["handoff_turn_est_deg"], 31.0)
    self.assertEqual(report["correction_ms"], 378)
    self.assertEqual(report["fix_frames"], 3)
    self.assertEqual(report["fix_samples"][-1]["center_pin"], 0.5)
    self.assertEqual(report["last_central_turn_deg"], 0)
    self.assertEqual(report["tracking_ms"], 622)
    self.assertEqual(report["events"][-1]["board_ms"], 3000)
    self.assertEqual(report["terminal_state"], 9)

  def test_direction_and_error_wrap(self):
    for initial, wrong, good in ((1700, -1700, 1500), (-1700, 1700, -1500)):
      rows = [ac(10, state=1), ac(1008, initial), ac(1100, wrong), ac(1200, good)]
      events = c.analyze(rows)["events"]
      gate = [e for e in events if e["event"] == "首次观测转角达到门槛"]
      self.assertEqual(len(gate), 1)
      self.assertEqual(gate[0]["elapsed_ms"], 1200)

  def test_no_correction_sample_does_not_invent_turn(self):
    report = c.analyze([ac(10, state=1), ac(1400, 160, state=8, correction=378)])
    self.assertIsNone(report["central_windows"][0]["start_turn_est_deg"])
    self.assertFalse(report["first_observed_contact"]["usable_for_entry_group"])
    self.assertFalse(any(e["event"] == "首次观测转角达到门槛" for e in report["events"]))

  def test_tracking_gray_not_used_as_correction_window(self):
    rows = [ac(10, state=1), ac(1008), ac(1388, 160, state=8, correction=378),
            ac(1500, 160, "00000000", state=8, correction=378),
            ac(1600, 160, "00001000", state=8, correction=378)]
    report = c.analyze(rows)
    self.assertEqual(len(report["central_windows"]), 1)
    self.assertIsNone(report["central_windows"][0]["first_white_elapsed_ms"])

  def test_new_middle_four_mask_and_legacy_replay(self):
    rows = [ac(10, state=1), ac(1008, gray="00000010"),
            ac(1300, 260, "00000100", state=8, correction=300)]
    self.assertFalse(c.analyze(rows)["central_windows"])
    report = c.analyze(rows, entry_mask=0x3c)
    self.assertEqual(report["central_windows"][0]["start_elapsed_ms"], 1300)
    self.assertEqual(report["entry_mask"], 0x3c)

  def test_arc_then_diagonal(self):
    rows = [ac(10, state=10), ac(100, state=11), ac(400, error=-620, state=1),
            ac(1005, error=-830, gray="00001000"), ac(1450, error=-500, gray="00100000"),
            ac(1460, error=-500, gray="00100000", state=8, correction=452), ac(3000, state=9)]
    report = c.analyze(rows, gate=30, entry_mask=0x60)
    self.assertEqual(report["arc_entry_ms"], 100)
    self.assertEqual(report["diagonal_ms"], 600)
    self.assertEqual(report["exit_error_deg"], -62)
    self.assertEqual(report["handoff_turn_est_deg"], 33)
    self.assertEqual(report["first_central_turn_deg"], 33)
    self.assertEqual(c.analyze([ac(10, state=10), ac(2500, state=3)])["terminal_state"], 3)

  def test_output(self):
    with tempfile.TemporaryDirectory() as folder:
      path = Path(folder)
      report = c.save_report(path, {"records": [ac(10, state=1), ac(1008), ac(3000, state=3)]})
      self.assertEqual(json.loads((path / "summary.json").read_text(encoding="utf-8")), report)
      self.assertTrue((path / "summary.md").exists())
      self.assertIn("00010000", (path / "ac.csv").read_text(encoding="utf-8-sig"))
      self.assertIn("00010000", (path / "correction.csv").read_text(encoding="utf-8-sig"))
      self.assertIsNone(report["requested_hpd"])

  def test_white_first_sample(self):
    report = c.analyze([ac(1008, gray="00000000"), ac(1018, gray="00011000")])
    self.assertFalse(report["first_observed_contact"]["usable_for_entry_group"])
    self.assertIsNone(report["fix_samples"][0]["center_pin"])
    self.assertEqual(report["fix_samples"][1]["center_pin"], 3.5)


class TransportTests(unittest.TestCase):
  def run_fake(self, fail_motion=False, interrupt=False, invalid_baseline=False):
    port = SimpleNamespace(writes=[], closed=False)

    def write(data):
      port.writes.append(data)
      return len(data) - int(fail_motion and data.startswith(b"acfix"))

    port.write = write
    port.close = lambda: setattr(port, "closed", True)
    full = "fw:0,1,0,0,0,1,0,0,00000000,0,0,8192,0,0,0"

    def read(rec, seconds):
      if rec.phase == "run":
        if interrupt:
          raise KeyboardInterrupt()
        rows = [ac(10, state=1), ac(1008), ac(1388, 160, state=8, correction=378),
                ac(2000, 160, "00000000", state=9, correction=378)]
      elif rec.phase == "stop" or rec.commands[-1]["tx"] == "scope 0":
        line = full.replace("00000000", "00000001") if invalid_baseline and rec.phase != "stop" else full
        rows = [record(line, rec.phase) for _ in range(3)]
      else:
        rows = [ac(0, state=0) for _ in range(3)]
      for row in rows:
        row["phase"] = rec.phase
      rec.records.extend(rows)
      return rows

    args = SimpleNamespace(route="ac", port="FAKE", gate=5, speed=600, angle=-37, correction=35, hpd=(12000, 200),
                           label="离线桩", max_seconds=6, line_scope=False)
    with tempfile.TemporaryDirectory() as folder, \
         patch.dict(sys.modules, {"serial": SimpleNamespace(Serial=lambda *a, **k: port)}), \
         patch.object(c.Recorder, "read", read), contextlib.redirect_stdout(io.StringIO()):
      capture, report, interrupted = c.run_once(args, Path(folder) / "run")
    self.assertTrue(port.closed)
    self.assertTrue(port.writes[-2].startswith(b"\nstop"))
    return port, capture, report, interrupted

  def test_single_motion_and_final_stop(self):
    port, capture, report, _ = self.run_fake()
    self.assertEqual(sum(data.startswith(b"acfix") for data in port.writes), 1)
    self.assertEqual(port.writes[2:6], [b"hpd 12000 200\n", b"acgate 5\n", b"scope 7\n",
                                      b"acfix 600 -37 35\n"])
    self.assertTrue(capture["pwm_zero_verified"])
    self.assertEqual(capture["entry_mask"], 0x06)
    self.assertEqual(report["terminal_state"], 9)

  def test_partial_write_never_retries_motion(self):
    port, capture, _, _ = self.run_fake(fail_motion=True)
    self.assertEqual(sum(data.startswith(b"acfix") for data in port.writes), 1)
    self.assertIn("未完整发送", capture["host_end"])

  def test_interruption_stops_and_records(self):
    _, capture, _, interrupted = self.run_fake(interrupt=True)
    self.assertTrue(interrupted)
    self.assertTrue(capture["pwm_zero_verified"])

  def test_invalid_baseline_no_motion(self):
    port, capture, _, _ = self.run_fake(invalid_baseline=True)
    self.assertFalse(capture["motion_attempted"])
    self.assertFalse(any(data.startswith(b"acfix") for data in port.writes))


if __name__ == "__main__":
  unittest.main()
