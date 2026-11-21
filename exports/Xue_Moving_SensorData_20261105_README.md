# 移动中的反射传感器读数（stop-at-line 地面试验，2026-11-05）

这是车**在地面上开动、扫过黑胶带时**的反射传感器原始记录，补充今天早些时候的两个包
（`Xue_BlackTape_SensorData_20261105.zip`、`Xue_Sensor_Data_Only.zip`，那两个都是**静止**摆放的边缘曲线和校准读数，本包不重复）。
原始文件是原样复制，没有改动。

## 先看哪个

1. `tidy/line_detections.csv`：每次试验一行，哪个通道先触发、什么时候、车走了多远、卷尺测的冲线距离。
2. `tidy/moving_samples.csv`：所有试验的逐次采样（约 27,000 行），可直接画"读数随时间 / 随距离"的曲线。
3. `raw/`：原始记录，报告里引用的应是这些。

`tidy/` 由 `scripts/make_tidy.py` 从 `raw/` 生成（`python make_tidy.py` 可重跑），不是新测量。

## 包含哪些试验

| 文件夹 | 车 | 驱动 PWM | 次数 | 阈值 DN2/DN3/DN4 | T 点 |
|---|---|---|---|---|---|
| `raw/XueCar_20261105_line_pwm080` | Xue 的车（COM4） | 80 | 10 | 1981/1418/2054 | 202.2 mm |
| `raw/XueCar_20261105_line_pwm160` | Xue 的车 | 160 | 10 | 同上 | 202.2 mm |
| `raw/JCar_20261105_line_pwm080_batch02` | J 的车 | 80 | 10 | 1750/1408/1893 | 206.2 mm |
| `raw/JCar_20261105_line_pwm120` | J 的车 | 120 | 10 | 同上 | 206.2 mm |
| `raw/JCar_20261105_line_pwm160` | J 的车 | 160 | 10 | 同上 | 206.2 mm |
| `raw/JCar_20261105_interleaved` | J 的车 | 80/100/140/160 交替 | 20（各 5） | 同上 | 206.2 mm |

`raw/*_calibration/` 是两辆车的 T 点测量和场地说明。
对 Xue 的个人报告最相关的是前两行（她自己的车）；J 车的数据可以用来对比两辆车的传感器。

## 采集条件

- 场地：A3 白纸（翻面后）+ 黑色电工胶带（宽 25.4 mm），纸缝到胶带近边 193.5 mm（交替批次重量为 194 mm）。同一张桌子。
- 每次试验：车放在线前，按一次按键 → 静止基线 1 s（BASELINE）→ 以设定 PWM 直行（DRIVING）→ DN2/DN3/DN4 任一通道**连续 2 次**读数 ≥ 阈值即判为黑线，立刻给 0 PWM（STOPPING）→ 再记录 2 s。超时 4 s。
- 采样周期设定 10 ms（实测约 10–13 ms）。PWM80 时每个采样之间车走约 2.2–2.7 mm，PWM160 时约 5–5.5 mm，所以"移动读数"在空间上的分辨率受速度限制。
- 固件：`LineStop`（J 的车）、`LineStop_XueCar`（同一程序，只换了阈值）、`LineStop_Interleaved`（交替批次）。都是 J 请 AI 协助写的，**不是 Xue 自己的测量代码**。
- 电池电压没有测量。

## 列的含义和单位

**`raw/*/linestop_snapshots.csv`**（逐次采样原始数据）

| 列 | 含义 | 单位 |
|---|---|---|
| trial_num | 试验序号 | — |
| sample_num | 本次试验内的采样序号 | — |
| timestamp_ms | 机器人开机后的时间（编码器读取完成时刻，近似采样时刻） | ms |
| requested_left_pwm / requested_right_pwm | 发给电机的 PWM | PWM 值 |
| left_encoder_count / right_encoder_count | 左/右轮编码器累计计数 | counts |
| dn1 … dn5 | 五个反射传感器读数（放电时间，越暗越大；白约 500–700，黑胶带约 2300–3400） | µs |
| state | BASELINE / DRIVING / STOPPING | — |

其他原始文件：`serial_raw.log` 是完整串口记录；`events.log` 是其中的事件行（`#TRIAL_CONFIG` 阈值与 PWM、`#CMD` 命令时刻、`#LINE_DETECTED,试验,时刻,通道,左计数,右计数,first_cross_ts=首次越过阈值时刻`）；
`metadata.json` 是采集时间、串口、固件文件哈希；`tape_measurements.csv` 是卷尺读数（车停下后保险杠缝到纸缝的距离、横向位置、冲线 = 读数 − T）；`session_notes.md` 是当时的说明。

**`tidy/moving_samples.csv`** 额外列：`car`、`batch`、`drive_pwm`；`t_since_drive_ms` = 距 DRIVE 命令的时间（负数为基线期）；`enc_L`/`enc_R` = 相对本次试验第一行的计数；`dist_mean_mm` = 左右平均计数 × 0.2806 mm/count（名义轮半径 16 mm、358.3 counts/rev，未标定）。

**`tidy/line_detections.csv`**：`trigger_channel` 触发通道；`first_cross_t_since_drive_ms` 首次越过阈值的时刻；`stop_cmd_t_since_drive_ms` 发 0 PWM 的时刻（确认样本，比首次越过晚一个采样）；`dist_at_stop_cmd_mm` 此时的编码器距离；`speed_before_stop_mm_s` 停车前约 100 ms 的平均速度（编码器）；`tape_overshoot_mm` 卷尺冲线距离（缺测为空）。

## 一眼可见的结果（仅作导读，未做正式分析）

- Xue 的车：PWM80 平均在编码器 211.1 mm 处触发，速度约 225 mm/s；PWM160 在 221.2 mm 处，约 503 mm/s。触发通道大多是 DN3（17/20）。
- J 的车：PWM80 约 215 mm、PWM160 约 224 mm；触发通道多为 DN4 或 DN2。
- 速度越快，触发时车走得越远。这可能来自采样间隔 + 两次确认（约 10–20 ms 的检测滞后）和传感器光斑大小，也可能有起点摆放误差和轮子打滑。这是 Xue 传感器部分可以研究的问题，但需要她自己分析后再下结论。

## 必须保留的不确定性

- 编码器距离是名义值，没有标定；它和 T 点（手推测得）不是同一把尺子，所以 `dist_at_stop_cmd_mm` 不等于 T。
- 起点每次靠目测摆在纸中线，没有逐次测量。
- J 的车左右速度在当天会变化，原因未明（见 `session_notes.md`）；车会向一侧偏，传感器扫过胶带的角度不完全一样。
- 交替批次第 1 次横向位置缺测，第 2 次（PWM140）卷尺读数缺测，原因 J 未说明；编码器原始数据都在。
- Xue 车的 T 点第一次测得偏高（223.8–235.1 mm），被弃用，采用复测 202.2 mm（见 `raw/XueCar_20261105_calibration/`）。
- Xue 的车两批的操作者记录为"J 报读数，J 需确认谁操作"。

## 来源与分工

实验固件和本包的整理脚本由 AI 协助编写。Xue 若在个人报告中使用这些数据，需写明数据来自小组的 stop-at-line 试验、所用固件不是她编写的，并按 AI Category 4 申报。
