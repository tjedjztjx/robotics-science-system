# 黑胶带传感器数据 — Xue 的车（2026-11-05）

本包复制现有实验文件，原始文件未修改。实验记录注明 J 和 Xue 一起测量。

## 先看哪些文件

- Reflectance_EdgeProfile/measurements/*/profile_samples.csv：逐次原始读数，含 record_num、sample_num、timestamp_ms、DN1–DN5。
- 同目录 serial_raw.log：原始串口日志；plan.csv 是原定测量顺序，不保证等于实际顺序。
- Reflectance_EdgeProfile/analysis/record_map.csv：现有分析采用的记录号与位置对应表，包含 use 和 note。
- Reflectance_EdgeProfile/analysis/edge_profile_output/：已有分析结果，不是原始数据。
- Reflectance_EdgeProfile/Reflectance_EdgeProfile.ino 及同目录源文件：采集固件；capture_positions.py：采集脚本；analysis/edge_profile_analysis.py：分析脚本。
- XueCar_Calibration_20261105/：白纸/黑胶带校准原始读数、实验说明与 T 点记录。

## 实验与单位

静态摆放机器人测胶带边缘，电机不转。固件每次按键记录约 3 秒，设定采样间隔 20 ms。
主要分析 DN2、DN3、DN4；读数为传感器放电时间（微秒），不是距离。
position_mm 是原实验记录的摆放位置读数，勿直接当作距胶带边缘的距离；阈值通过位置也不是检测时间延迟。
校准记录所用阈值 DN2/DN3/DN4 = 1981/1418/2054。

## 必须保留的不确定性

- 第一批 record 2 标为黑色对照但读白，未用于分析。
- 第一批 records 15/16 的 197/205 mm 位置是推断，214 mm 可能漏按。session_notes.md 要求把它们视作未确认并排除拟合；现有 record_map.csv 将它们标为 use=yes 的 check。现有 check_points.csv 因而包含这些推断位置，不能全部视作已确认验证数据。
- 第二批 record 1（名义 214 mm）读白，被排除；record 14 是 190 mm 重复按键，被排除；后续序号以 record_map.csv 和 session_notes.md 的说明为准。
- 校准文件 black_on_tape 标签混有摆放过程的白/黑读数；黑胶带校准应结合 black_on_tape_confirmed 标签及 session_notes.md 判断。
- 所有原始记录（包括异常）均保留。包内分析结果照原样附上，以上问题未在此次打包中重分析或修正。

## 来源

采集固件注明由 AI 辅助编写，代码作者与协助应按实际情况说明。
校准说明注明 LineStop 固件来自 J；分享数据不改变原有代码来源或实验分工。
