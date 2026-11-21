# Xue：测框长度程序（录视频用，2026-11-19）

这是 J 今天录视频用的程序，改成了**你的车的阈值** {1981, 1418, 2054}，其他完全一样。已编译通过。

## 上传
`firmware/XueCar_BoxSize/XueCar_BoxSize.ino`，M5StampC3，**USB CDC On Boot = Disabled**，Partition = Default 4MB with spiffs，端口是你的车（COM8）。

## 车做什么
PWM 60 匀速直行（编码器保持方向）。灯：蓝（等 1 秒）→ 绿（开）→ 黄（在入口胶带上）→ 青（在框里）→ 碰到对面胶带停下 → 蓝（记录 2 秒）→ 灭。
车自己算出框的内长，记在车上（`#BOX_SIZE` 那一行）。

## 录视频
- 框的下边进，起点约 20 cm，车头正对框。
- 手机从上方拍，把灯的颜色拍进去。文件名例如 `20261119_xuecar_box140_boxsize_1.mp4`。
- 每次记一下：哪个框、车有没有歪。

## 导出
`.venv\Scripts\python tools\dump_flash.py measurements\20261119_xuecar_boxsize --port COM8 --timeout 300`，`size_match` 全是 True。
视频和导出的文件夹一起发给 J。不要清空、不要删。
