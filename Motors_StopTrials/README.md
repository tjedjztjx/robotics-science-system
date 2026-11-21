# Motors_StopTrials

正式的停止响应采数程序，2026-10-21 由 Motors_StopPilot 复制并修改。Motors_StopPilot 保持原样，作为 10/15 流程验证数据对应的代码。

## 和 Pilot 的区别

1. `.ino` 中使用 `robot.initialise("HutongRacers")` 开启 middleware。团队名必须与 Xue Yuhan 完全一致，正式数据开始后不要再改。如果团队名发送失败，LED 变红，程序拒绝运行试验，串口每秒打印一行 `#FAULT,...TEAMNAME_NOT_ACKNOWLEDGED`。
2. `Controller.h` 改为只用一个 `TEST_PWM`，左右轮相同。每批改这一个数，例如 80、120、160，|PWM| 不超过 200。
3. 每个 trial 开始时都会打印 `#TRIAL_CONFIG,<trial>,StopTrials_v1,team=HutongRacers,...,left_pwm=..,right_pwm=..`。即使采集程序在开机后才连上串口，events.log 里也能记下团队名和 PWM。
4. CSV 仍是原来的 7 列，原有的采集程序和课程 notebook 都可以继续用。

试验流程不变：1 s 零 PWM 基线，3 s 驱动，0 PWM 后再记录 2 s。按一次按钮做一个 trial；FINISHED（灯灭）后再按一次，就是下一次重复。

## 每批步骤

1. 把 `TEST_PWM` 改成本批的值，上传，双轮离地并支稳。
2. 打开采集程序，连续按 5 次按钮，等每次灯灭后再按下一次。
3. 本批数据存为 `measurements/YYYYMMDD_pwm080` 这样的独立文件夹，不和其他批次混在一起。
4. 每批之间让电机休息几分钟，避免过热。

## 分析

```
cd analysis
python stop_analysis.py ../measurements/20261022_pwm080 ../measurements/20261022_pwm120 ../measurements/20261022_pwm160
```

输出放在 `analysis/stop_analysis_output/`：每个 trial 每个轮子一行的汇总表、按 PWM 和轮子分组的均值/标准差/n、两张图（停止前速度 vs 停止后多走的 counts、对齐到停止时刻的轮速）。各指标的定义写在脚本开头。

用 10/15 那次 pilot 数据试跑过，结果与当时手算一致：左右轮各多走 11 counts，最后一次计数变化在停止请求后 40 ms，变化过程中有 4 个采样点。

## 尚未确认

- 0 PWM 是自由滑行还是主动刹车（课上问 Paul）。
- 两人小组是否共用 HutongRacers 这一个团队名（课上确认）。
- 这份代码只在云端做过 C++ 语法检查（用了替身头文件），还没用 Arduino IDE 编译过，上传前请在 IDE 里先 Verify 一次。
