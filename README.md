# UFA 蜻蜓 F1 MOBA · Windows 双阈值加速固件

给 **VGN / VXE 蜻蜓 F1 MOBA（nRF52840 + PAW3395）** 用的 ZMK 固件。
加速逻辑直接移植自 Windows 内核 `ntuser/kernel/ntinput.c` 的 `DoMouseAccel()`，
也就是 `MouseSpeed = 1 / 2` 那套旧版双阈值算法。

## 算法

```c
LONG DoMouseAccel(LONG Delta) {
    LONG newDelta = Delta;
    if (abs(Delta) > gMouseThresh1) {
        newDelta *= 2;
        if ((abs(Delta) > gMouseThresh2) && (gMouseSpeed == 2))
            newDelta *= 2;              /* 合计 ×4 */
    }
    return newDelta;
}
```

固件里完全照搬，**逐轴、逐报告**执行：

- `mode = 0`：不加速（1:1）。
- `mode = 1`：单轴 `|delta| > threshold1` 时该轴 ×2。
- `mode = 2`：在上一级基础上，同一轴 `|delta| > threshold2` 时再 ×2，即 ×4。

默认值取自 Windows：`mode=1, threshold1=6, threshold2=10`。

> 注意：Windows 的 `DoMouseAccel` 是拿**单次报告的单轴 counts**去比阈值，
> 所以阈值含义和回报率、DPI 相关。1000 Hz 下一份报告只有几个 counts，
> 6 / 10 这两个默认值属于"很快才会触发"，需要按手感调。

## 参数从哪来

配套的配置程序（`config-app/mouse_config.py`）在 Windows 上：

1. 用 `SystemParametersInfo(SPI_GETMOUSE)` 读当前生效的 `[threshold1, threshold2, mode]`；
2. 用 `SPI_GETMOUSESPEED` 读指针速度（仅显示，固件不重复施加灵敏度）；
3. 通过 USB CDC 串口把 `mode / threshold1 / threshold2` 写进鼠标，存 NVS，断电不丢。

> **必须把 Windows 自己的"提高指针精确度"关掉**（`MouseSpeed=0`），
> 否则系统会在固件加速之上再加速一次。

## 刷入

1. 按住 **DPI 键**插 USB，电脑出现 U 盘（2.4G 开关保持关闭）。
2. 把 `ufa-f1moba-winaccel.uf2` 拖进去。
3. 自动重启，鼠标重新枚举。

前提：已经刷好 Adafruit nRF52 UF2 bootloader（本仓库不含 bootloader）。

## 配置协议

USB CDC，115200 8N1，一行一条：

```text
PING                      -> PONG
INFO                      -> UFA-WINACCEL 1 2 1000
GET                       -> CFG 1 <mode> <t1> <t2>
SET <mode> <t1> <t2>      -> OK | ERR range | ERR save
SAVE                      -> OK | ERR save
RESET                     -> OK            (恢复 mode=1, t1=6, t2=10)
HELP                      -> 命令列表
```

`SET` 先写 NVS 再回 `OK`，写完立刻拔线也不会丢。
配置带 magic / version / CRC32，掉电写坏会自动回默认值。

## 构建

GitHub Actions：`.github/workflows/build.yml`，使用 ZMK 官方 reusable workflow。
矩阵：`nice_nano//zmk` + `lariska` shield，产物名 `ufa-f1moba-winaccel`。

本地构建（可选）：

```bash
west init -l config
west update
west build -s zmk/app -d build -b nice_nano//zmk -- \
  -DZMK_CONFIG=$PWD/config -DSHIELD=lariska -DZMK_EXTRA_MODULES=$PWD
```

## 已知边界

- 只做旧版双阈值；XP+ 的 `SmoothMouseXCurve/YCurve` 平滑曲线没有实现。
- 不做灵敏度缩放（Windows 端仍会施加 `MouseSensitivity`）。
- 每个 HID 报告都判断一次，所以实际触发点随回报率和 DPI 变化，和 Windows 行为一致。
- HID 单次位移 ±32767 counts，×4 后仍会 clamp。
- 当前固件把 CPI 固定为 1200（新版 PAW3395 驱动只接受单个 `cpi`，DPI 键暂未映射）。

## 目录

```text
config/boards/shields/lariska/   板级 overlay / keymap / conf
src/win_accel.c                  DoMouseAccel 移植 + CDC 配置协议
dts/bindings/input/              设备树绑定
Kconfig / CMakeLists.txt         ZMK 模块
.github/workflows/build.yml      GitHub Actions
```
