# AC入线自动采集

脚本：`tools/ac_capture.py`。使用现有固件和蓝牙COM19，不烧录、不改变控制算法。万向轮版默认发送 `hpd 12000 200`、`acgate 30` 和 `acfix 600 -37 35`，每轮只启动一次，自动记录到停机。需要Python 3及pyserial：

```powershell
python -m pip install pyserial
python tools/ac_capture.py
```

开始前断开SWD、关闭VOFA+串口连接，恢复AC初始摆放，等待IMU校准完成。脚本提示后回车才启动；启动前自动检查八路全白及两轮PWM归零。结束发送`stop`并检查PWM；Ctrl+C也会尝试停车并保存记录。蓝牙断连时无法保证停止命令送达，应由现场人员处置。

## 多轮复测

```powershell
python tools/ac_capture.py --runs 5 --label "正常摆放"
```

每轮自动结束后可填写现场结果（正常、偏出、未接管等，回车跳过），随后人工重新摆放，再回车开始下一轮；输入`q`结束。不会连续无人确认地自动起跑。AC 默认主机运行上限 6 秒，`--route bd` 和 `--route ac2` 为 12 秒，超过则发送`stop`，报告明确区分主机限时和固件自动退出，不会把限时停车写成全白停车。需要完整观察捕线10秒超时和修正2秒超时时，可显式设置`--max-seconds 13`。

参数示例：

```powershell
python tools/ac_capture.py --gate 15 --runs 3 --label "15度对照"
python tools/ac_capture.py --gate 20 --line-scope --label "接管后的循迹输出"
```

`--speed`默认600mm/s，`--angle`默认-37度，`--correction`默认+35度。`--gate`是捕线后允许接管的转角门槛，不是修正目标角。如要对照牛眼轮参数，显式传入 `--gate 20 --correction 20`。

## 保存内容

默认目录：`build/ac_capture/<本次会话时间>/`。

- `runs.csv`：各轮首次观测触线PIN、采样延迟、接管时间、循迹持续时间、终态、PWM归零确认及现场结果，便于比较不同入线位置。
- `run_001/serial.bin`、`serial.jsonl`：原始字节、逐行接收记录及阶段；电脑接收时间仅用于通信诊断。
- `capture.json`：原始记录、实际发送命令和主机结束原因。
- `ac.csv`、`line.csv`：板上遥测。默认全程scope7，line.csv仅有表头。
- `summary.md`、`summary.json`：捕线、中央见黑/离线窗口、估算达到门槛、接管、停机的事件时间表。

默认全程scope7，便于保留灰度窗口和状态6→8→9。AC 和 AC2 按 PIN1 或 PIN2（0x06）、BD 按 PIN5 或 PIN6（0x60）分析接管窗口，采集文件记录该掩码；未记录掩码的旧文件回放时仍按原PIN3/PIN4（0x18）分析。请确保使用新版固件。状态3为超时、4为故障；9仅证明循迹阶段全白，不能判定是正常到达弧线末端还是偏出。

加`--line-scope`后，接管时切scope3，记录实时循迹误差、差速、基速；观测循迹停止后切回scope7确认退出原因。蓝牙命令延迟会造成交接后短暂的数据空档。scope7中循迹阶段的航向误差、角速度、差速和基速是交接快照，不能当作实时值。

## 判断门槛是否错过窗口

检查修正阶段中央见黑窗口是否在本轮门槛前结束，门槛后是否再次出现中央见黑，以及是否进入状态8。如果只在门槛前见中央、之后一直无法接管并超时，是门槛可能错过窗口的证据；如果已接管后很快全白，应另查接管位姿和循迹响应。

现有遥测约10ms一帧，没有首次触线的独立位图快照或精确门槛事件。报告中的首次触线PIN实际为“首次观测值”，同时列出距固件捕线时刻的延迟；`entry_group_usable=false`表示缺少及时修正样本，不能据其分入初始PIN组。门槛估算以首个修正误差为参考，不能声称达到1ms精度。触线位置也不等于入射角，需配合人工摆放标注和现场观察。

## 离线分析与验证

已有临时采集脚本产生的capture.json也可以重新分析，不打开串口：

```powershell
python tools/ac_capture.py --replay build/ac_probe/20261213_204005_acfix_gate20/capture.json
python tests/ac_test/test_ac_capture.py
```

缺少门槛字段的旧记录回放按 20° 处理，实际门槛不同则通过`--gate`指定实际使用值。固件没有参数回执，报告保存的是发送的门槛请求值；请确认板上运行的是支持`acgate`的新固件。
