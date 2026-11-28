# Motors_StepResponse：阶跃响应 + PWM 扫描（Motors Ex03/04/07）

2026-10-22 由 Motors_StopTrials 复制改写，只编译检查过，**还没有上传或在机器人上运行过**。Motors_StopTrials、Motors_StopPilot、LineStop 都没有改动。

全部试验都在**双轮离地**时做。按一次键跑一次试验；试验中再按一次键会立即零 PWM 并中止。超过计划时长 2 s 也会自动零 PWM 中止（`#ABORT,…,TIMEOUT`）。

## 两种模式

在 `Controller.h` 里改 `TEST_MODE`：

| 模式 | 设置 | 用途 | 一次按键做什么 |
| --- | --- | --- | --- |
| STEP（默认） | `TEST_MODE = MODE_STEP` | Ex07 阶跃响应：速度从 ω0 变到 ω∞ 的过程是斜坡（slew）、一阶滞后，还是两者结合 | 以 `U0` 保持 `T_INITIAL_MS`（2 s），切换到 `U1` 保持 `T_FINAL_MS`（2 s），然后零 PWM，再记录 `T_AFTER_STOP_MS`（1.5 s）。约 5.5 s |
| SWEEP | `TEST_MODE = MODE_SWEEP` | Ex03 死区 + Ex04 饱和：稳态速度与 PWM 的关系 | 对 `SWEEP_LEVELS` 里的每一级：先静止 1 s，再以该 PWM 跑 1.5 s。级数为 0,5,…,60（死区）和 80,100,…,200（饱和），共 20 级，约 52 s |

两轮总是同一个前进命令，PWM 不超过 200。

## 要改的常量（Controller.h）

- `TEST_MODE`：`MODE_STEP` 或 `MODE_SWEEP`
- `U0`、`U1`：STEP 的起止 PWM，默认 80 → 160。做留出检验时改成 `U0 = 160`、`U1 = 80`。
- `T_INITIAL_MS`、`T_FINAL_MS`、`T_AFTER_STOP_MS`：一般不用改。
- `SWEEP_LEVELS`、`SWEEP_REST_MS`、`SWEEP_RUN_MS`：一般不用改。

改完都要重新上传。Arduino IDE 里 **Tools → USB CDC On Boot 必须选 Disabled**，否则 COM3 收不到数据。上传前关掉 Serial Monitor 和采集脚本，它们会占用 COM3。

## 输出

每 10 ms 一行（8 列）：

`trial_num,sample_num,timestamp_ms,phase,requested_left_pwm,requested_right_pwm,left_encoder_count,right_encoder_count`

`phase` 的取值：STEP 模式为 INITIAL_HOLD / FINAL_HOLD / STOPPED，SWEEP 模式为 REST / RUN / STOPPED。

事件行：
- `#TRIAL_CONFIG`：团队名、模式、U0/U1、时长或级数；
- `#STEP_EVENT,试验号,t_step,u0,u1`：发出 U1 的时刻；
- `#LEVEL,试验号,级序号,pwm,开始时刻`；
- `#CMD`、`#ABORT`、`#TRIAL_END`。

## 采集命令（在 Motors_StepResponse 文件夹运行）

```
"C:\Users\pass\.codex\.chatgpt-projects\g-p-6abea47f8b948191b2e10a1bcd75fa26\motors_pilot\.venv\Scripts\python.exe" capture_trials.py measurements\20261022_sweep --trials 3
"C:\Users\pass\.codex\.chatgpt-projects\g-p-6abea47f8b948191b2e10a1bcd75fa26\motors_pilot\.venv\Scripts\python.exe" capture_trials.py measurements\20261022_step_080_160 --trials 5
"C:\Users\pass\.codex\.chatgpt-projects\g-p-6abea47f8b948191b2e10a1bcd75fa26\motors_pilot\.venv\Scripts\python.exe" capture_trials.py measurements\20261022_step_160_080 --trials 5
```

每批一个新文件夹；同名文件夹已存在会报错，不会覆盖。采集在达到指定次数的 COMPLETE 后自动结束，输出 `step_response_snapshots.csv`、`events.log`、`serial_raw.log`、`non_csv_messages.log`、`metadata.json`。

## 推荐课上顺序（双轮离地）

1. **SWEEP × 3**：`TEST_MODE = MODE_SWEEP`，上传，开 sweep 采集，按 3 次键，每次等灯灭（约 52 s）。
2. **STEP 80→160 × 5**：`TEST_MODE = MODE_STEP`，`U0 = 80`、`U1 = 160`，上传，开 step_080_160 采集，按 5 次键，每次等灯灭（约 6 s）。这组用来拟合。
3. **STEP 160→80 × 5**：`U0 = 160`、`U1 = 80`，上传，开 step_160_080 采集，按 5 次键。这组是留出检验，拟合时不用。

每批之间让电机歇几分钟。尽量在同一电池状态下做完；有万用表的话每批记一次电池电压。

## 分析

```
"…\python.exe" analysis\sweep_analysis.py measurements\20261022_sweep --out analysis\sweep_analysis_output
"…\python.exe" analysis\step_analysis.py measurements\20261022_step_080_160 measurements\20261022_step_160_080 --out analysis\step_analysis_output
```

（`…\python.exe` 指上面那个完整路径。）

- `sweep_analysis.py` 给出每级稳态速度（每级最后 1000 ms）、多次扫描的均值 ± 标准差，以及：
  - 死区区间 (a, b]：a = 没有持续转动的最高级，b = 每次都持续转动的最低级。“持续转动”= 窗口前后两半各至少 2 counts，用来排除启动抖动；
  - 饱和起点：相邻斜率持续低于最大斜率的 20%；没到饱和就写 “not reached”。
  
  出图 `06_sweep.png`。
- `step_analysis.py` 给出每次试验的 ω0（INITIAL_HOLD 最后 1 s）和 ω∞（FINAL_HOLD 最后 1 s），并写明所用区间和行数；以 t_step 对齐的逐区间原始速度存成 `step_aligned_speeds.csv`，用于后续模型拟合。出图 `05_step_traces.png`：先画每次试验，再叠加均值。

两个分析脚本目前只用合成数据测试过。
