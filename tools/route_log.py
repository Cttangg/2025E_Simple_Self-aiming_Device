"""Q3/Q4 停车后查询 qlog，按阶段保存板上快照。不会启动或停止车辆。"""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import time

from ac_capture import pins


PHASES = ("AC", "C", "CB", "BD", "D", "DA")
FIELDS = ("index", "lap", "phase", "reason", "board_ms", "duration_ms", "yaw_01deg",
          "rate_01dps", "error_01deg", "dv_mmps", "base_mmps", "bitmap", "last_black")


def parse(lines):
  rows = []
  for line in lines:
    parts = line.strip().split(",")
    if parts[0] == "fw:42" and len(parts) == 2:
      if int(parts[1]) != len(rows):
        raise ValueError("结束帧与事件数量不符")
      if not rows:
        raise ValueError("板上没有路线记录")
      return rows
    if parts[0] != "fw:41" or len(parts) != len(FIELDS) + 1:
      continue
    i = len(rows)
    numbers = list(map(int, parts[1:-2]))
    if numbers[:3] != [i + 1, i // 6 + 1, i % 6 + 1]:
      raise ValueError("事件缺失或乱序")
    if any(len(bits) != 8 or set(bits) - {"0", "1"} for bits in parts[-2:]):
      raise ValueError("灰度位图损坏")
    rows.append(dict(zip(FIELDS, numbers + parts[-2:])))
  raise ValueError("未收到完整 qlog 结束帧")


def read_log(port, path):
  import serial
  with serial.Serial(port, 115200, timeout=0.3, write_timeout=1) as link, path.open("wb") as log:
    link.reset_input_buffer()
    link.write(b"qlog\n")
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
      line = link.readline()
      log.write(line)
      if line.startswith(b"fw:42,") and line.count(b",") == 1 and line.endswith(b"\n"):
        break


def main():
  ap = argparse.ArgumentParser(description=__doc__)
  ap.add_argument("--port", default="COM19")
  ap.add_argument("--replay", type=Path, help="只解析已有 qlog.txt")
  ap.add_argument("--label", default="", help="本次摆放或现场观察")
  args = ap.parse_args()
  folder = Path("build/route_log") / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
  folder.mkdir(parents=True)
  path = args.replay or folder / "qlog.txt"
  try:
    if not args.replay:
      read_log(args.port, path)
    rows = parse(path.read_text(encoding="utf-8-sig", errors="replace").splitlines())
  except (OSError, ValueError) as exc:
    raise SystemExit(f"{exc}。请在停车后、下一次启动前重读。原始文件 {path}")
  with (folder / "events.csv").open("w", newline="", encoding="utf-8-sig") as handle:
    writer = csv.DictWriter(handle, fieldnames=(*FIELDS, "segment", "pins", "label"))
    writer.writeheader()
    for row in rows:
      segment = PHASES[row["phase"] - 1]
      active = pins(int(row["bitmap"], 2))
      writer.writerow(dict(row, segment=segment, pins=active, label=args.label))
      yaw = "无效" if row["yaw_01deg"] == 9999 else f'{row["yaw_01deg"]/10:.1f}°'
      print(f'第{row["lap"]}圈 {segment:2} {row["duration_ms"]:4} ms  航向 {yaw}  {active}  退出码 {row["reason"]}')
  print(folder / "events.csv")


if __name__ == "__main__":
  main()
