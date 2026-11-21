# 电机 ex.7：停车响应模型对比（逐帧速度曲线）

2026-11-18。用 J 自己的原始逐帧编码器数据跑课程 Motor Exercise 07。

## 数据
- 架空（轮子离地），2026-10-21：PWM 80、160 → **拟合用**；PWM 120 → 留出测试。
- 架空，2026-10-22：PWM 60、200、-120（倒车）→ 留出测试。
- 地面 LineStop，2026-11-05：PWM 80（batch02）、120、160，各 10 次 → 留出测试（地面）。
- 每次试验每个轮子算一条，阶跃 = PWM 变成 0 的那一行。共 150 条曲线。
- 10-21 PWM80 第 1 次是 ABORTED，已去掉。

## 模型和参数（只用架空 PWM 80+160 拟合，然后冻结）
| 模型 | 参数 |
|---|---|
| 瞬时 | 无 |
| slew（限速） | S = 5674 counts/s² |
| 一阶滞后 | τ = 0.194 s |
| 延迟 + slew | d = 54 ms，S = 7659 counts/s² |
| 延迟 + 一阶滞后 | d = 83 ms，τ = 0.107 s |

## 结果（停车后 0–450 ms 速度的平均绝对误差，counts/s；括号里是滑行距离误差）
| 模型 | 架空拟合 | 架空留出 | 地面留出 |
|---|---|---|---|
| 瞬时 | 592（-100%） | 544（-100%） | 567（-100%） |
| slew | 114（-14%） | 98（-18%） | 136（-26%） |
| 一阶滞后 | 234（+28%） | 221（+31%） | 218（+20%） |
| **延迟 + slew** | **68（-1%）** | **52（-2%）** | **85（-12%）** |
| 延迟 + 一阶滞后 | 146（+25%） | 129（+28%） | 127（+17%） |

课程笔记本原样跑（只有三种模型，一条拟合曲线 PWM160、一条留出曲线 PWM120）：slew 61 < 一阶滞后 119 < 瞬时 276 counts/s。结论一样。

## 结论
1. 速度下降基本是**一条直线**（匀减速），不是指数曲线。一阶滞后开头掉太快、结尾拖太长。
2. 停车指令后有约 **55 ms 什么都不变**（延迟）。加上延迟后误差再减半。
3. 推荐：**延迟 + slew**。参数用架空数据拟合，在没见过的 PWM（60/120/200/倒车）上滑行距离误差约 2%。
4. 地面上同一模型低估滑行约 12%。只用地面数据重拟合：延迟几乎一样（58 ms），减速度小约 16%（6463 counts/s²）。合理解释：地面时车身的质量也要靠轮子刹住，所以减速更慢。这是“架空 → 地面”的 sim2real 差距，可以写进报告。

## 局限
- 采样 10 ms（地面约 13 ms），速度分辨率 1 count / 10 ms = 100 counts/s，所以图上点是一格一格的。
- 只测了减速（停车），没测加速；课程说加减速可能不同。
- 电池电压没测。

## 文件
- `motor_exercise07_stop_responses.csv`：笔记本格式的数据（多了 condition、batch、drive_pwm、source_trial 四列）。
- `motor-exercise-07-slew-lag_J-data.ipynb`：课程笔记本，用 J 的数据跑完的版本。
- `fig_ex07_traces.png/.pdf`：报告用图。
- `ex07_frozen_parameters.csv`、`ex07_trace_error_summary.csv`、`ex07_trace_error_by_pwm.csv`、`ex07_trace_errors_per_trial.csv`、`ex07_floor_refit.csv`。
- `build_csv.py`、`ex07_traces.py`：复现脚本。

## 报告用一段（英文草稿，请用自己的话改写）
Speed traces from 150 stop trials (10 ms encoder snapshots) were compared against the Exercise 7 candidates. Parameters were fitted only on wheels-off trials at PWM 80 and 160 and then frozen. After the stop request the speed stays at its pre-stop value for about 54 ms and then falls almost linearly; a first-order lag falls too early and tails too long (mean absolute speed error 221 counts/s on held-back wheels-off trials) whereas delay + slew (d = 54 ms, S = 7.66×10³ counts/s²) gives 52 counts/s and predicts coast distance within 2 % at unseen PWMs (60, 120, 200, −120). On the floor the same frozen model under-predicts coast by 12 %; refitting on floor data keeps the delay (58 ms) but lowers S by 16 %, consistent with the robot body's inertia. We therefore recommend delay + slew, with S calibrated on the floor for the digital twin.
