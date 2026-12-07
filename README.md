# UFA 蜻蜓 F1 MOBA · 距离阈值加速固件

这是给 **VGN / VXE 蜻蜓 F1 MOBA（nRF52840 + PAW3395）** 用的 ZMK 固件。
它按 **本次移动累计距离** 切换倍率，不是按速度。

## 倍率规则

```text
累计距离 < T1              -> 1.00x
T1 <= 累计距离 < T2        -> K1
T2 <= 累计距离 < T3        -> K1 * K2
...
TN <= 累计距离             -> K1 * K2 * ... * KN
```

- 阈值和倍率都支持小数，输入框可以随便填。
- 阈值数量 0 ~ 16 级可调。
- 停住超过“复位时间”（默认 120 ms）后，累计距离清零，下一次移动重新从 1:1 开始。
- 默认值：`T1=400, K1=1.50`，`T2=1200, K2=2.00`，即 400 counts 后 1.5x，1200 counts 后 3.0x。

> 阈值单位是传感器 counts。1200 DPI 时 1 count ≈ 0.021 mm，400 counts ≈ 8.5 mm。

## 刷入

1. 鼠标按住 **DPI 键**，插 USB，电脑出现 U 盘。
2. 把 `ufa-f1moba-distance-threshold.uf2` 拖进去。
3. 自动重启，鼠标重新枚举。

前提：鼠标已经刷好 Adafruit nRF52 UF2 bootloader（本仓库不包含 bootloader）。

## 配置程序

仓库的 Releases / Actions 产物旁边会提供 `鼠标配置.exe`（便携版）。也可以直接运行 `mouse_config.py`（需要 Python + pyserial）。

- 自动扫描并连接鼠标的 USB CDC 串口。
- 修改阈值/倍率后，点“应用并写入鼠标 Flash”；勾选“自动应用”后停顿约 0.75 秒自动写入。
- 每次写入前，固件先把参数保存到内部 NVS，再回 `OK`，所以写完立刻拔线也不会丢。
- 程序本机也会自动保存 `ufa_mouse_config.json`，并支持预设、导出/导入 JSON。

## 协议

USB CDC，115200 8N1，一行一条：

```text
PING
PONG
GET
CFG 1 <idle_ms> <n> <T1>:<K1> <T2>:<K2> ...
SET <idle_ms> <n> <T1>:<K1> <T2>:<K2> ...
OK
RESET
SAVE
```

`SET` 会先写 NVS，成功后才回 `OK`；失败回 `ERR range` 或 `ERR save`。
配置带 CRC32 和 magic/version，掉电写坏时自动回默认值。

## 构建

GitHub Actions 工作流：`.github/workflows/build.yml`，使用 ZMK 官方 reusable workflow。
矩阵：`nice_nano` + `lariska` shield。

本地构建（可选）：

```bash
west init -l config
west update
west build -s zmk/app -d build -b nice_nano -- \
  -DZMK_CONFIG=$PWD/config -DSHIELD=lariska -DZMK_EXTRA_MODULES=$PWD
```

## 已知边界

- HID 单次位移上限 ±32767 counts；倍率连乘上限 32767x，实际输出会 clamp。
- 最多 16 级；再多对鼠标来说没有实际意义，但 UI 可 0~16 任意增删。
- 本固件不做无线 2.4G/蓝牙切换之外的额外功能；USB 有线 1000 Hz。
- 修改后第一次上机建议先把所有倍率设为 1.00 验证基础移动，再逐级打开。

## 目录

```text
config/boards/shields/lariska/   板级 overlay / keymap / conf
src/td_input.c                   距离阈值输入处理器 + CDC 配置协议
dts/bindings/input/              设备树绑定
Kconfig / CMakeLists.txt          ZMK 模块
.github/workflows/build.yml      GitHub Actions
```
