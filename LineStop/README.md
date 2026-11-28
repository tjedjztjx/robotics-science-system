# LineStop：看到线就停（Phase 2 停车项目第一组数据）

2026-10-21 由 Motors_StopTrials 复制改写，只编译检查过，**还没有上传或在机器人上运行过**。Motors_StopTrials 和 Motors_StopPilot 都没有改动。

## 程序做什么

两种模式，在 `Controller.h` 里用 `CALIBRATE_MODE` 切换：

- `CALIBRATE_MODE = true`（当前默认）：**电机不转**，每 100 ms 打印一行 `#CAL,时间ms,DN1,DN2,DN3,DN4,DN5`。用于 Xue 记录白纸和黑胶带上的读数。
- `CALIBRATE_MODE = false`：停车试验。按一次按键开始：
  1. 静止 1 s（BASELINE，蓝灯）；
  2. 以 `DRIVE_PWM`（默认 80）直行（DRIVING，绿灯）；
  3. 前三个传感器 DN2、DN3、DN4 中任意一个**连续 2 个采样**读数 ≥ 阈值，就立刻发零 PWM。如果 4 s 内一直没看到线，就安全停车，记为 TIMEOUT（橙灯）；
  4. 停车后继续记录 2 s（STOPPING，蓝灯），然后结束（灯灭）。
  
  试验中再按一次按键会立即零 PWM 并中止（ABORTED）。

每 10 ms 输出一行 CSV：

`trial_num,sample_num,timestamp_ms,requested_left_pwm,requested_right_pwm,left_encoder_count,right_encoder_count,dn1,dn2,dn3,dn4,dn5,state`

另有事件行：
- `#TRIAL_CONFIG`：团队名、DRIVE_PWM、三个阈值；
- `#LINE_DETECTED,试验号,时间ms,通道,左计数,右计数,first_cross_sample=…,first_cross_ts=…,confirm_sample=…`：哪个通道触发、第一次越过阈值是第几个采样、确认停车是第几个采样；
- `#LINE_TIMEOUT`、`#CMD`（每次电机命令的请求/确认时间）。

检测延迟分析：用 `first_cross_sample` 和 `confirm_sample` 对应的 CSV 行时间戳计算，不要用 `first_cross_ts`，它是采样后的读取时间，略晚于行时间戳。

## 明天的步骤

1. **Arduino IDE 设置**：开发板选 M5StampC3，端口 COM3，**Tools → USB CDC On Boot → Disabled**（否则 COM3 收不到任何数据）。
2. **校准**：`CALIBRATE_MODE = true` 时上传。打开 Serial Monitor（115200），把机器人放在白纸上，记下 DN2、DN3、DN4 的读数范围；再放到黑胶带上记一次。每个通道单独记，各通道读数可能差很多。
3. **填阈值**：打开 `Controller.h`，找到：
   ```cpp
   static constexpr uint16_t LINE_THRESHOLD[N_DETECT] = {0, 0, 0};
   ```
   三个数依次对应 DN2、DN3、DN4。每个填该通道“白色最大值”和“黑色最小值”的中间值。例如白 ≈ 300、黑 ≈ 1500，就填 900。读数 ≥ 阈值算看到黑线。**任何一个还是 0，程序就拒绝开始试验**（串口打印 `#WARNING,LINE_THRESHOLD_NOT_SET`）。
4. **切换到试验**：把 `CALIBRATE_MODE` 改成 `false`，再上传。
5. **场地**：地上贴一条黑胶带，垂直于前进方向。机器人放在线前约 30–50 cm，摆正车头，前方留足空间，并在 4 s 超时距离内放好挡板或有人看着。
6. **采集**（在本文件夹运行）：
   ```
   "C:\Users\pass\.codex\.chatgpt-projects\g-p-6abea47f8b948191b2e10a1bcd75fa26\motors_pilot\.venv\Scripts\python.exe" capture_trials.py measurements\20261022_line_pwm080 --trials 5
   ```
   每次按键前把机器人放回同一起点。每次停稳后用卷尺量车头（或传感器位置）超过胶带线多远，记在纸上，作为独立参考。采集会在 5 次 COMPLETE/TIMEOUT 后自动结束，输出 `linestop_snapshots.csv`、`events.log`、`serial_raw.log`、`non_csv_messages.log`、`metadata.json`。上传程序时必须先关闭 Serial Monitor 和采集脚本，它们会占用 COM3。

7. **卷尺记录**：在采集文件夹里新建 `tape_measurements.csv`，内容如下（每次试验一行，单位 mm）：
   ```
   trial_num,tape_overshoot_mm
   1,35
   ```
8. **分析**（在 LineStop 文件夹运行）：
   ```
   "C:\Users\pass\.codex\.chatgpt-projects\g-p-6abea47f8b948191b2e10a1bcd75fa26\motors_pilot\.venv\Scripts\python.exe" analysis\linestop_analysis.py measurements\20261022_line_pwm080 --out analysis\linestop_analysis_output
   ```
   每次试验输出：触发通道、确认延迟（ms）、停前速度、停后计数、停后轮子行程 mm（r = 16 mm，358.3 counts/rev，即 0.2806 mm/count），以及“第一次看到黑到静止”的轮子行程 mm 和卷尺值。分组汇总只统计 COMPLETE 试验。轮子行程不等于车身位移，地面打滑时两者会不同，所以要和卷尺对比。

## 分工对应

- Xue：“传感器多久能看到线”。阈值、first_cross 到 confirm 的延迟、不同速度下触发位置是否稳定。
- J：“看到以后多久能停住”。零 PWM 之后的滑行计数和时间，对照 Motors_StopTrials 的悬空停车曲线（悬空时约 57 ms 延迟 + 近似匀减速）。

## 注意

- 地面停车受摩擦、车重和电池影响，结果和悬空不同，这正是要测的。
- 第一次在地上跑前先做一次短检查：机器人放在白纸上、车头前几厘米贴黑胶带，按一次键，确认轮子开到线上就停。注意：抬离地面时传感器通常会读成“黑”，会马上触发停车；校准时也要贴着表面测。
- `DRIVE_PWM` 不要超过 200。
