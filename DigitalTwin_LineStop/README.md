# DigitalTwin_LineStop：仿真里的“看到线就停”

2026-10-22 写，在云端用 Processing 4.4.0 编译并跑通过，**还没在 J 的电脑上运行过**。

## 是什么

课程 DigitalTwin（代码库 `paulodowd/RoboticsScienceAndSystems` 最新提交 `12af7bc`）的一个副本，把巡线控制器换成了和真车 `LineStop` 一样的停车逻辑：

1. 静止 1 s（BASELINE）；
2. 以 `DRIVE_PWM` 直行（DRIVING）；
3. DN2/DN3/DN4 任意一个**连续 2 个采样** ≥ 阈值，就发 0 PWM；4 s 内没看到线就超时停车；
4. 停车后继续记录 2 s（STOPPING）。

参数（10 ms 更新、阈值 {1750, 1408, 1893}、确认 2 个采样、各段时长）都和 `LineStop/Controller.h` 一致。

场地 `surface.png` 按今天的地面赛道画：两张 A3 竖着接（840 × 297 mm），**纸的接缝在 x = 0**，19 mm 黑线的近边在 **x = 210 mm**。

运行后自动跑 `DRIVE_PWMS = {80, 120, 160}`，每档 `TRIALS_PER_PWM = 3` 次，一共约 45 秒。仿真没有随机性，同一档的结果完全相同。

## 怎么跑

1. Processing 4 打开 `DigitalTwin_LineStop.pde`，点 Run。
2. 窗口里能看到小车从起点开到黑线停下，重复 9 次。保持 **Sandbox 模式**（不要按 M）。
3. 结果写在 `sim_measurements/<日期_时间>_baseline/`，有三个文件：
   - `linestop_snapshots.csv` 和 `events.log`：格式和真车 `capture_trials.py` 的输出**完全一样**；
   - `sim_trials.csv`：每次 trial 一行，是仿真的真实位置（真车测不到）：第一次看到黑色时的 x、停车后的 x/y/朝向、`first_cross_to_rest_mm`（从第一次看到黑色到停住走了多远）、`dn3_past_line_edge_mm`（DN3 停在线边后面多远）。
4. 真车的分析脚本可以直接用：
   ```
   <PY> ..\LineStop\analysis\linestop_analysis.py sim_measurements\<文件夹> --out sim_analysis_output
   ```

## 原版仿真的结果（baseline，云端 10-22 跑的，保存在 `sim_measurements/20261022_155638_baseline/`）

| PWM | 仿真车速 | 0 PWM 后轮子走了多少 | 从第一次看到黑色到停住 | 真车架空实测/预测（对比） |
|---|---|---|---|---|
| 80 | 335 counts/s（100 mm/s） | 0 mm | 约 1 mm | 1060 counts/s；停后约 37 mm，预测冲线约 40–43 mm |
| 120 | 510 counts/s（150 mm/s） | 0 mm | 约 1.5 mm | 1614 counts/s；停后约 73 mm |
| 160 | 675 counts/s（200 mm/s） | 0 mm | 约 2 mm | 2080 counts/s；停后约 112 mm，预测冲线约 118–124 mm |

原版仿真和真车至少有三处不同，这些就是之后要研究的“差异”：
1. **立即停车**：`MotorsModel.pde` 里 PWM 一变，速度马上跟着变，所以 0 PWM 后一点都不滑。真车会先保持约 55 ms，再匀减速停下（J 的 Phase 1 结果）。
2. **速度只有真车的约 1/3**：仿真是线性的 PWM 200 = 0.25 mm/ms，没有死区，也没有饱和。
3. **两个轮子完全一样、传感器是理想的**：车不会走偏，传感器只看一个点，读数只有 400（白）或 2000（黑）两种。真车左右轮差约 6%，传感器看的是一小块面积。

## 实测电机模型的结果（delay_slew，10-29 在 J 电脑上跑，`sim_measurements/20261029_005519_delay_slew/`）

10-29 下午按 Paul 新发的 Phase 2 练习 11、12（Updating the Digital Twin）的写法重排了代码，结果和下表逐行一致：
- `MotorsModel.pde`：字段名照练习（`useMeasuredResponse`、`noMotionUpToPWM`、`gainCpsPerPWM`、`interceptCps`、`saturationCps`、`mmPerEncoderCount`），`applyModelSpeedForPWM(...)` 给目标速度，`responseModel` 选随时间的响应：`INSTANT`、`LAG`（练习 12 的一阶滞后）、`DELAY_SLEW`（我们拟合最好的延迟 + 匀减速）。停车和其他变化各用一组参数。按练习要求，倒车没测过整条曲线，负 PWM 返回 0，不镜像正向。
- 参数在 `DigitalTwin_LineStop.pde` 的 `configureMotors(...)` 里设（练习也是在 `setup()` 里设）。去掉这一行调用就回到原版模型。
- `RobotSimulation.pde` 按练习 12 改了两处：`motors.update(dtMs)`，`resetForRun` 里调用 `motors.resetMotion()`。

数值：死区 + 增益 + 饱和（扫描 PWM 45–140 拟合），0 PWM 后延迟 + 匀减速（L 56 ms / 6770，R 53 ms / 8378 counts/s²），其他变化用 80↔160 阶跃的延迟 + 匀减速。`START_TRAVEL_TO_LINE_MM` 用 10-28 实测的 222 mm。

四种模型在仿真里的冲线距离（第一次看到黑色到停住，仿真真实位置，mm）：

| 模型 | PWM 80 | 120 | 160 |
|---|---|---|---|
| 原版（线性、瞬间） | 1.0 | 1.5 | 2.0 |
| 实测稳态速度 + 瞬间响应（`instant_measured`） | 2.9 | 4.5 | 5.7 |
| 实测稳态速度 + 一阶滞后（`lag`） | 58.7 | 89.5 | 110.5 |
| 实测稳态速度 + 延迟 + 匀减速（`delay_slew`） | 38.7 | 75.6 | 112.1 |
| 真车 10-29 安全检查 1 次（卷尺） | 39.5 | | |

| PWM | 0 PWM 后轮子走了多少 | 从第一次看到黑色到停住（编码器） | 停车朝向 |
|---|---|---|---|
| 80 | 33.4 mm | 39.4 mm | 0.14 rad |
| 120 | 67.3 mm | 76.4 mm | 0.06 rad |
| 160 | 105.8 mm | 117.2 mm | 0.25 rad |

真车 10-29 安全检查 1 次（PWM 80，`LineStop/measurements/20261029_line_pwm080_check2`）：卷尺 39.5 mm，编码器 39.0 mm，0 PWM 后 31.9 mm。地上左轮 848、右轮 1010 counts/s（架空 1028/1093），开到线用了 1080 ms（仿真 910 ms）。

在 J 的电脑上命令行跑（Processing 4.4.0 便携版在 `D:\processing`，`EXIT_WHEN_DONE = true`）：

```
$app="D:\processing\Processing\app"
& "$app\resources\jdk-17.0.14+7\bin\java.exe" -cp "$app\resources\modes\java\mode\*;$app\resources\core\library\*;$app\*" processing.mode.java.Commander "--sketch=<本文件夹>" "--output=<临时文件夹>" --force --run
```

## 需要按真实测量改的参数（`Controller.pde`）

- `START_TRAVEL_TO_LINE_MM`（现在是估计值 200）：从起点到 DN3 碰到线边，车走的距离。用今天纸上 **T 点到接缝的距离**替换，让仿真和真车走同样的距离后触发。
- `DRIVE_PWMS`、`TRIALS_PER_PWM`：要跑哪几档速度、每档几次。
- `MODEL_LABEL`：给输出文件夹命名。改了电机模型以后改成比如 `delay_slew`，就不会和 baseline 混在一起。

## 下一步

按 Paul 说的，先把真车实验做完，再改 `MotorsModel.pde`：
1. 加入“延迟 + 匀减速”的停车模型（L：d = 56 ms，S = 6770 counts/s²；R：d = 53 ms，S = 8378）；
2. 用扫描数据替换线性速度（斜率约 14 counts/s 每 PWM，死区 L (35, 45]、R (15, 20]，饱和 L 约 1980、R 约 2243 counts/s）。

改完把 `MODEL_LABEL` 换个名字重跑，再用同一个分析脚本和真车对比。

## 和上游代码的区别

- `Controller.pde`：重写为 LineStop 逻辑。
- `DigitalTwin.pde` 改名为 `DigitalTwin_LineStop.pde`（Processing 要求主文件和文件夹同名）；`SURFACE_OFFSET_X_MM` 从 135 改为 0；窗口标题改了。
- `surface.png`：换成两张 A3 加一条黑线。
- 其他文件（`MotorsModel`、`OdometryModel`、`SurfaceSensorModel`、`RobotSimulation`、`Simulator`、`Graphing`、`TCPTelemetry`、`TaskTimer`）**和上游 12af7bc 完全一样**。
- 注意：上游 12af7bc 的原版 DigitalTwin **自己编译不过**。它把 `RobotSimulation_c` 改名成了 `Robot_c`，但 `Controller.pde` 里还在用旧名字（报错 `Cannot find a class or type named "RobotSimulation_c"`）。这里的 `Controller.pde` 已经改用 `Robot_c`。你课程文件夹里那份旧版 `RoboticsScienceAndSystems-main` 没有这个问题。

## 2026-11-05 更新：新场地起点

J 翻面了纸（接缝翘起挡车），胶带距接缝 193.5 mm，T 重测为 206.2 mm。`START_TRAVEL_TO_LINE_MM` 改为 206.2，`MODEL_LABEL` 改为 `delay_slew_t206`，结果在 `sim_measurements/20261105_162141_delay_slew_t206/`。模型参数没有改。222 mm 的旧结果保留。与真车卷尺读数对比时，优先用 `dn3_past_line_edge_mm`（DN3 越过线边的距离），它和 T 点的定义一致；`first_cross_to_rest_mm` 从第一次越阈值算起，车身有偏转时两者不同。

## 2026-11-05 更新：地面拟合参数

`configureMotors()` 末尾加了一段地面拟合值（只用地面 PWM 80/160 拟合，120 留作检验），`MODEL_LABEL = "floorfit_t206"`，结果在 `sim_measurements/20261105_163153_floorfit_t206/`。删掉这段就回到架空参数（对应 `20261105_162141_delay_slew_t206`）。目前这组参数在 PWM120 上比卷尺短约 13 mm，主要怀疑是两点速度直线在 120 偏低，不要当作最终模型。

## 2026-11-11 更新：参数组按名字选，v3 模型

- 参数组现在按名字选：`DigitalTwin_LineStop.pde` 里 `MOTOR_SET`（同时作为输出文件夹名 `MODEL_LABEL`）。可选 `delay_slew_t206`、`floorfit_t206`、`floorfit2_interleaved`、`table_t206_v3`、`lag`、`instant_measured`，旧参数不再被覆盖。已核对：`floorfit2_interleaved` 复跑与 `20261105_183638_floorfit2_interleaved` 逐位一致。
- `table_t206_v3` 改了两处：(1) 车速按交替批次实测的 80/100/140/160 逐档查表、中间线性插值（`MotorsModel.pde` 新增 `speedTablePWM/speedTableCps`），不再用 80 和 160 两点连线；(2) 停车延迟改为从停车指令算起：拟合值 + 13 ms。地面拟合的延迟是从第一行 STOPPING 算的，真车上这一行比停车指令晚 13 ms（20 次里 19 次 13 ms，1 次 17 ms），而仿真是从指令开始计延迟，所以以前每次都少走了 13 ms（PWM 160 约 7 mm）。
- `Controller.pde` 的 `DRIVE_PWMS` 改为 {80, 100, 110, 130, 140, 160}。
- 结果 `sim_measurements/20261111_203213_table_t206_v3/`。110 和 130 的预测已在跑真车之前锁定：`LineStop_Interleaved2/analysis/locked_predictions_v3.md`。
