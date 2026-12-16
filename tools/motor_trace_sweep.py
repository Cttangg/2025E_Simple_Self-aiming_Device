"""1 ms板上记录调参：每次串口测试停机后，通过ST-LINK读取条件编译的RAM记录。"""
import argparse
import csv
import json
import os
from pathlib import Path
import struct
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gains", required=True, help="Kp:Ki（未放大），逗号分隔")
    parser.add_argument("--motors", default="1,2")
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--directions", default="up,down")
    parser.add_argument("--from-mm", type=float, default=500)
    parser.add_argument("--to-mm", type=float, default=700)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    gains = [tuple(int(v) for v in pair.split(":")) for pair in args.gains.split(",")]
    motors = [int(v) for v in args.motors.split(",")]
    directions = args.directions.split(",")
    if (any(len(p) != 2 or not 0 <= p[0] <= 1000 or not 0 <= p[1] <= 100000 for p in gains)
            or any(m not in (1, 2) for m in motors) or args.repeat < 1
            or any(d not in ("up", "down") for d in directions)
            or not 0 < args.from_mm < args.to_mm <= 1100):
        parser.error("非法增益、电机或阶跃方向")
    bundle = Path(os.environ["LOCALAPPDATA"]) / "stm32cube/bundles"
    nm = bundle / "gnu-tools-for-stm32/14.3.1+st.2/bin/arm-none-eabi-nm.exe"
    cli = bundle / "programmer/2.24.0+st.1/bin/STM32_Programmer_CLI.exe"
    symbols = subprocess.check_output([str(nm), "-S", "build/Debug/2025E_Simple_Self-aiming_Device.elf"], text=True)
    symbol = next((line.split() for line in symbols.splitlines() if line.endswith(" g_motor_trace")), None)
    if symbol is None:
        raise RuntimeError("需要构建并烧录含-DMOTOR_TUNING_TRACE的固件，且ELF必须与板上一致")
    address, size = int(symbol[0], 16), int(symbol[1], 16)
    if size != 2068:
        raise RuntimeError("调参固件记录布局不匹配")
    args.out.mkdir(parents=True, exist_ok=True)
    summaries = []
    for kp, ki in gains:
        for motor in motors:
            for direction in directions:
                for repeat in range(1, args.repeat+1):
                    name = f"m{motor}_{direction}_{kp}_{ki}_r{repeat}"
                    csv_path = args.out / (name+".csv")
                    low = round(args.from_mm / .02917193178)
                    high = round(args.to_mm / .02917193178)
                    start, target = (low, high) if direction == "up" else (high, low)
                    run = subprocess.run([sys.executable, "tools/motor_response.py", "--motor", str(motor),
                        "--mode", "speed", "--start-target", str(start), "--value", str(target),
                        "--kp", str(kp*1000), "--ki", str(ki*1000), "--seconds", "0.8",
                        "--pwm-limit", "1000", "--out", str(csv_path)], capture_output=True)
                    (args.out / (name+".log")).write_bytes(run.stdout+run.stderr)
                    if run.returncode:
                        raise RuntimeError(f"串口保护终止：{name}")
                    # 串口工具已停机，读取RAM时不影响运动瞬态。
                    binary = args.out / (name+".bin")
                    read = subprocess.run([str(cli), "-c", "port=SWD", "mode=HOTPLUG", "freq=4000",
                        "-u", hex(address), str(size), str(binary)], capture_output=True, timeout=15)
                    (args.out / (name+"_swd.log")).write_bytes(read.stdout+read.stderr)
                    if read.returncode or not binary.exists():
                        raise RuntimeError(f"SWD读取失败：{name}")
                    raw = binary.read_bytes()
                    count, trace_motor, trace_target, initial, trigger = struct.unpack_from("<IIiiI", raw)
                    if count != 256 or trace_motor != motor-1 or trace_target != target:
                        raise RuntimeError(f"板上记录与命令不匹配：{name}, count={count}, target={trace_target}")
                    points = [struct.unpack_from("<ihH", raw, 20+i*8) for i in range(count)]
                    if any(b[2]-a[2] not in (0, 1, 2) for a, b in zip(points, points[1:])):
                        raise RuntimeError("记录时间不连续")
                    with (args.out / (name+"_1ms.csv")).open("w", newline="", encoding="utf-8") as f:
                        w = csv.writer(f)
                        w.writerow(["elapsed_ms", "speed_milli", "speed_mm_s", "pwm_permille", "target_milli"])
                        w.writerows((t, speed, round(speed*.02917193178, 4), pwm, target) for speed, pwm, t in points)
                    band = abs(target)*.05
                    bad = [i for i, p in enumerate(points) if abs(p[0]-target)>band]
                    after = bad[-1]+1 if bad else 0
                    settle = points[after][2] if after < count and points[-1][2]-points[after][2] >= 150 else None
                    sign = 1 if target > initial else -1
                    t90 = next((p[2] for i,p in enumerate(points[:-2])
                        if all((q[0]-initial)/(target-initial)>=.9 for q in points[i:i+3])), None)
                    coarse = json.loads(csv_path.with_suffix(".json").read_text(encoding="utf-8"))
                    # 后段5 ms遥测仍越带时，不能用前256 ms记录声称已稳定。
                    with csv_path.open(encoding="utf-8") as f:
                        coarse_rows = list(csv.DictReader(f))
                    late_bad = any(abs(float(r["target_pulses_per_0_5ms"])*1000-target)<1 and
                        float(r["board_ms"])-trigger > points[-1][2] and
                        abs(float(r["speed_pulses_per_0_5ms"])*1000-target)>band for r in coarse_rows)
                    result = dict(test=name, motor=motor, direction=direction, kp=kp, ki=ki,
                        repeat=repeat, initial_mm_s=round(initial*.02917193178, 2),
                        target_mm_s=round(target*.02917193178, 2), settle_5pct_1ms=settle if not late_bad else None,
                        late_outside_band=late_bad, t90_1ms=t90,
                        overshoot_percent=round(max(0,max((p[0]-target)*sign for p in points))/abs(target)*100, 3),
                        pwm_min=min(p[1] for p in points), pwm_max=max(p[1] for p in points),
                        steady_error_percent=coarse.get("steady_error_percent"),
                        timestamp_gap_min=min(b[2]-a[2] for a,b in zip(points,points[1:])),
                        timestamp_gap_max=max(b[2]-a[2] for a,b in zip(points,points[1:])))
                    summaries.append(result)
                    (args.out / "summary.json").write_text(json.dumps(summaries, ensure_ascii=False, indent=2), encoding="utf-8")
                    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
