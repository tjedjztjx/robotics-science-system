# Xue 新任务：你的车“什么时候看到线”（2026-11-19，约 30 分钟）

把这个文件夹交给你电脑上的 AI，对它说：“先读 AI_BRIEF.md，再按 00_STEPS_zh.md 带我做”。

## 为什么做
你今天的结果显示：你的车**确认看到线的位置**比 11-17 量的 T 点晚了约 12 mm（J 的车只晚约 3–5 mm）。
这个实验直接测出这个偏差，正好是你个人报告的题目（反射传感器的检测时序）。
方法：起点距离量准，然后比较“手量的距离”和“编码器记录的距离”。

## 0. 先清空存储（今天之前的数据 J 已经全部收到并核对过）
- 关机，**按住按钮再开机，按住 5 秒**，白灯变绿灯 = 清空，然后松开。

## 1. 程序
- 你的车里现在就是 `XueCar_v2_box95`（9.5 框），**不用重新上传**。
- 如果不确定，用 `firmware/XueCar_v2_box95` 重新上传（M5StampC3，**USB CDC On Boot = Disabled**，Partition = Default 4MB with spiffs）。

## 2. 跑 5 次（9.5 cm 框，下边进，和今天一样）
1. 车头正对框，前挡板中缝对准入口边中点，离入口胶带**外沿**约 20 cm。
2. **先量实际起点距离 d0**：前挡板中缝 → 入口胶带外沿（cm，量两次）。
3. 拔掉 USB，车开着，按一次按钮。灯灭 = 已保存。
4. 量 **a**（入口胶带外沿 → 前挡板中缝）和 **b**（前挡板中缝 → 车左手边框内侧），压没压胶带。
5. 写进 `readings.csv`：d0_cm、a_cm、b_cm、yes/no、时间。电池一栏已经填好。
6. 跑坏的也保留一行，在 notes 写原因。

## 3. 导出和分析
- 插 USB（关机也可以），让 AI 运行：
  `.venv\Scripts\python tools\dump_flash.py measurements\20261119_xuecar_diag95 --port COM8 --timeout 300`
  检查 `manifest.csv` 的 `size_match` 全是 True。
- 然后运行：
  `.venv\Scripts\python tools\diag_scale_trigger.py measurements\20261119_xuecar_diag95\s002 readings.csv`
  （`s002` 换成有 5 次试验的那个 session 文件夹）把输出贴进 `progress_log.md`。
- 打包 `Xue_Return_20261119_diag.zip`（measurements、readings.csv、progress_log.md）发给 J。

## 怎么看结果
- `r` 接近 1.000 = 编码器的距离是准的。
- `trigger past edge` = 确认看到线时，前挡板已经过了胶带外沿多少 mm。你的车 11-17 量的 T 对应约 12 mm；J 的车今天是 29 mm（这个数包含确认用的 2 个采样）。和 J 的车比，就知道你的车晚多少。
