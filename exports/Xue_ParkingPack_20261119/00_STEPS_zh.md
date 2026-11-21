# Xue 今天的实验步骤（2026-11-19）

把整个文件夹交给你电脑上的 AI，对它说：“先读 AI_BRIEF.md，再按 00_STEPS_zh.md 带我做”。

**今天只用你的车（X 车）。** J 用他自己的车做别的实验，两台车不要换。

## 要做什么
用新程序 v2，在 **9.5 cm 框** 和 **18 cm 框** 各停 5 次，量停车位置。
v2 只改了一个数：提前停车的距离（COAST_LEAD 21.5 → 31.4 mm）。这个数是用你 11-17 在 14 cm 框的 5 次结果算出来的。
9.5 和 18 cm 框是“留出检验”：看这个修正换了框大小还准不准。**做完不要再改参数。**

| 顺序 | 框 | 程序文件夹 | 次数 |
|---|---|---|---|
| 1 | 9.5 cm | `firmware/XueCar_v2_box95` | 5 |
| 2 | 18 cm | `firmware/XueCar_v2_box180` | 5 |

框的大小已经写在程序里了，**不用改任何代码**。

## 上传程序（每个框一次）
1. 车开机（电源开关打开），插 USB。
2. Arduino IDE 打开对应文件夹里的 `.ino`。
3. Tools 设置：Board = **M5StampC3**，**USB CDC On Boot = Disabled**，Partition Scheme = **Default 4MB with spiffs**，Port = 你的车的端口（上次是 COM8）。
4. 先点 Verify（✓），再点 Upload（→）。
5. 关掉 Serial Monitor。拔掉 USB，车**保持开机**。

## 每一次怎么做
1. 车放在框的入口边前约 20 cm，车头正对框（按框的方向摆，不按纸边摆）。前挡板中缝对准入口边的中点。每个框 5 次都用同一条入口边：用框的**下边**（J 场地照片里标 12.8 / 20.8 的那条边），车从下方空白处开进去。把用的边写进 progress_log.md。
2. 按一次按钮。灯：蓝 → 绿（快）→ 黄（过线变慢）→ 蓝（滑行）→ **灭 = 已保存**。
3. 车在跑的时候**不要拿起来**。
4. 灯灭后量，单位 cm，写进 `readings.csv`：
   - **a**：入口胶带**外沿** → 前挡板中缝。目标：9.5 框 **12.0**，18 框 **16.25**。
   - **b**：前挡板中缝 → 车**左手边**那条框内侧（垂直量）。目标：9.5 框 **4.75**，18 框 **9.0**。
   - 车有没有压到胶带：yes / no。
   - 时间。
   - battery 一栏已经填好：fully charged 4x1.2V 1000mAh NiMH (not measured)。换过电池就在 notes 里写。
5. **每个数量两次**，两次一样再写；不一样就两次都写在 notes 里。
6. 跑坏的那次也要保留一行，在 notes 写原因。

## 5 次做完：导出数据（每个框做完都导一次）
1. 车别关机，插 USB，关掉 Serial Monitor。
2. 让 AI 运行：
   `.venv\Scripts\python tools\dump_flash.py measurements\20261119_xuecar_box95 --port COM8`
   （18 框用 `measurements\20261119_xuecar_box180`）
3. 看 `manifest.csv`：每一行 `size_match` 都要是 True。

## 关于清空存储（很重要）
- 开机时**按住按钮 5 秒** = 清空车上所有数据。**今天不需要清空。**
- 只有在导出成功、所有 `size_match` 都是 True、而且问过 J 之后才可以清空。
- 开机时不要碰按钮。

## 全部做完
1. 让 AI 运行：`.venv\Scripts\python tools\summarize_readings.py readings.csv`，把结果复制到 `progress_log.md`。
2. 建文件夹 `Xue_Return_20261119`，放进去：`measurements\`（原样）、`readings.csv`、`progress_log.md`、照片或视频（`media\`）。
3. 打包成 `Xue_Return_20261119.zip` 发给 J。J 确认收到之前，你电脑上什么都不要删。

## 出问题时
- 开机亮橙灯、一直检测不到线、上传两次都失败：先停下，写进 `progress_log.md`，导出数据，告诉 J。
- 不要自己改代码。
