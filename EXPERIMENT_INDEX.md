# 实验索引：代码、原始数据、分析一一对应

更新：2026-11-10。根目录 `D:\Bristol\Robotics Science & Systems (TB-1)\`（权威）。
规则：缺代码或缺原始数据按未提交记 0 分。原始数据只增不删；失败的也保留，但不进统计。
复算：`python run_all_analysis.py`（见文末），22 个已存结果 CSV 在 11-10 全部复算一致。

状态：**正式** = 可进报告；**诊断** = 只用来解释问题，不与正式批次合并；**排除** = 保留原始记录，不计数。

## A. 个人报告（J，电机停车响应）

| 实验 | 日期 | 固件 | 原始数据（`measurements\`） | 分析脚本 → 结果 | 状态 |
|---|---|---|---|---|---|
| 架空停车 PWM 80/120/160，各 n=5 | 10-21 | `Motors_StopTrials` | `20261021_pwm080`、`_pwm120`、`_pwm160` | `analysis\stop_analysis.py`、`stop_models.py` → `stop_analysis_output\` | 正式（拟合 80+160，留出 120） |
| 架空外推 PWM 60/200/−120 | 10-22 | 同上 | `20261022_pwm060_b`、`_pwm200_b`、`_pwm120_rev` | `stop_extrapolate.py` → `stop_analysis_output_20261022\` | 正式（模型冻结，不重拟合） |
| 同上的失败采集 | 10-21/22 | 同上 | `20261021_pwm080_attempt1_no_serial_cdc`（空）、`20261022_pwm060`、`20261022_pwm200` | — | 排除 |
| 架空 PWM80 复查，n=3 | 11-05 | 同上 | `20261105_pwm080_airborne_check` | — | 诊断（查地面左右变化） |
| PWM 扫描（死区/增益/饱和） | 10-22 | `Motors_StepResponse`（MODE_SWEEP） | `20261022_sweep` | `sweep_analysis.py` → `sweep_analysis_output\` | 正式 |
| 阶跃 80→160、160→80，各 n=5 | 10-22 | 同上（MODE_STEP） | `20261022_step_080_160`、`_160_080` | `step_analysis.py`、`step_models.py` → `step_analysis_output\`、`_160_080\` | 正式（拟合 80→160，留出 160→80） |
| 最早的试跑 | 10-15 | `Motors_StopPilot` | `20261015_first_valid`、`_aborted_power_check` | 文件夹内 notebook | 排除（中间件关闭，不可比） |

## B. 小组报告（stop at line）

| 实验 | 日期 | 固件 | 原始数据 | 分析脚本 → 结果 | 状态 |
|---|---|---|---|---|---|
| 校准（旧场地，T=222） | 10-28 | `LineStop`（CALIBRATE_MODE） | `LineStop\measurements\20261028_calibration` | — | 已被 11-05 场地取代 |
| PWM80 单次检查 | 10-29 | `LineStop` | `20261029_line_pwm080_check2`（`_check`、`_stopped_no_trials` 为失败记录） | — | 诊断 |
| 新场地与 T 点（T=206.2） | 11-05 | `LineStop` | `20261105_calibration`（含 `t_point.csv`） | — | 正式 |
| J 车地面 PWM 80/160/120，各 n=10 | 11-05 15:xx | `LineStop` | `20261105_line_pwm080_batch02`、`_line_pwm160`、`_line_pwm120` | `analysis\linestop_analysis.py`、`floor_fit.py` → `analysis\review_20261105\` | 正式（120 留出）。须披露：DN3 口径是看到 120 结果后才选的 |
| 两次超时 | 11-05 | `LineStop` | `20261105_line_pwm080`、`_batch01` | — | 排除（纸缝翘起） |
| 重插 USB 后的 PWM 60/100、PWM80 对照、重启对照 | 11-05 17:3x | `LineStop` | `20261105_speed_sweep_pwm060`、`_pwm100`、`_control_pwm080`、`_control2_pwm080_after_restart` | — | 诊断（左右速度反转，原因未明） |
| 擦轮前后 PWM80、调头方向测试 | 11-05 18:0x–18:4x | `LineStop` | `20261105_pwm080_before_cleaning`、`_after_cleaning`、`_reversed_pwm080` | — | 诊断（是否真的擦过轮子，J 未确认） |
| 交替 80/100/140/160 共 20 次 | 11-05 18:2x | `LineStop_Interleaved` | `LineStop_Interleaved\measurements\20261105_interleaved` | `analysis\interleaved_fit.py` + `LineStop\analysis\linestop_analysis.py` → `analysis\output\`（预测先锁定：`locked_predictions.md`） | 正式（拟合 80+160，留出 100/140；留出检验未通过） |
| Xue 车地面 PWM 80/160，各 n=10（T=202.2） | 11-05 16:3x | `LineStop_XueCar`（J 的 LineStop 副本，阈值不同） | `LineStop_XueCar\measurements\20261105_calibration`、`_line_pwm080`、`_line_pwm160` | `LineStop\analysis\linestop_analysis.py` → `LineStop_XueCar\analysis\review_20261105\` | 正式 |
| 反射传感器边缘曲线（Xue 车） | 11-05 17:15–18:00 | `Reflectance_EdgeProfile` | `20261105_edge_profile`、`_part2`、`_black_control` | `analysis\edge_profile_analysis.py` + `record_map.csv` → `edge_profile_output\` | 正式，但 3 个位置是推断的，Xue 需核对 |

## C. 仿真（`DigitalTwin_LineStop\sim_measurements\`）

| 运行 | 模型 | 起始距离 | 用途 |
|---|---|---|---|
| `20261022_155638_baseline` | 课程原版 | 200 | 基线 |
| `20261029_171805_instant_measured` | 实测稳态 + 瞬停 | 222 | 对照 |
| `20261029_171723_lag` | 实测稳态 + 一阶滞后 | 222 | 对照 |
| `20261029_005519_delay_slew` | 架空参数 delay+slew | 222 | 11-05 PWM120 的事前预测 |
| `20261105_162141_delay_slew_t206` | 同上 | 206.2 | 新场地重跑 |
| `20261105_163153_floorfit_t206` | 下午地面拟合 | 206.2 | 对照 |
| `20261105_183638_floorfit2_interleaved` | 晚上地面拟合（当前代码） | 206.2 | 交替批次的锁定预测 |

注意：`configureMotors()` 里只保留了最后一组参数（前一组写在注释里），所以旧的仿真运行不能直接由当前代码重现。见 TODO 第 1 项。

## 不属于这里的东西

- Xue 的个人报告（反射/灰度）需要她自己写的测量代码和她自己采的原始数据。这个文件夹里没有，`LineStop_XueCar` 和 `Reflectance_EdgeProfile` 都不能算。
- 各 sketch 的 `build\`（共约 165 MB，里面还带一份 measurements 副本）是编译产物，提交时不要带。

## 复算

```powershell
cd "D:\Bristol\Robotics Science & Systems (TB-1)"
$py = 'C:\Users\pass\.codex\.chatgpt-projects\g-p-6abea47f8b948191b2e10a1bcd75fa26\motors_pilot\.venv\Scripts\python.exe'
& $py run_all_analysis.py
```

新结果写到 `_repro\`（每次重建，可随手删），并逐个与已存 CSV 比较。不动 `measurements\`，也不动已存结果。依赖见 `requirements.txt`。
