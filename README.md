# CH32V307 + VS1838B 红外 NEC 遥控解码

在 CH32V307（96 MHz）上用 **PA0 / TIM2_CH1 双边沿输入捕获** 解码普通 NEC 红外遥控器：捕获中断只产生 `{dt_us, level}` 样本压入 FIFO，主循环状态机按区间阈值解析 32 位地址 + 键值并校验反码；通过 USART1（PA9/PA10，115200）打印，用 PC0 / PC1 做音量状态、接收闪烁与长按指示。

> 状态：MounRiver Studio 3 工程已在本机全量编译通过（0 warning / 0 error），离线 Python 时序仿真 28/28 通过；**当前未接实体开发板，尚未上板烧录实测**。键值为常见默认值占位，需按实测串口打印值修改 `User/main.c` 里的 `KEY_VOL_PLUS / KEY_VOL_MINUS / KEY_POWER`。

## 硬件接线

| 功能 | 引脚 | 说明 |
|---|---|---|
| 红外接收头 VS1838B OUT | PA0 | TIM2_CH1 输入捕获，浮空输入，PA0 不放其它功能（不要开 TIM2 PWM） |
| VS1838B VCC / GND | 3.3V / GND | 输出反相：空闲高电平，有 38 kHz 载波时拉低 |
| USART1 TX | PA9 | 接 USB 转串口模块 RXD，115200-8-N-1 |
| USART1 RX | PA10 | 上拉输入，本演示只用发送 |
| LED PC0 | PC0 | 音量状态灯 + 收到有效帧闪 20 ms（推挽输出，`LED_ACTIVE_HIGH=1` 高电平点亮） |
| LED PC1 | PC1 | 长按指示灯：收到重复码亮，150 ms 无任何有效帧/重复码熄灭 |

## 工程结构

```
CH32V307_NEC_IR/
  User/
    nec_ir.h / nec_ir.c   PA0/TIM2_CH1 捕获、32 项采样 FIFO、NEC 状态机、事件队列与统计
    tick.h / tick.c       TIM3 1 ms 节拍（PSC=95, ARR=999）
    led.h / led.c         PC0 / PC1 推挽输出
    main.c                USART1、printf、键值映射、PC0 闪烁 / PC1 长按应用逻辑
    ch32v30x_it.c         中断入口：TIM2_IRQHandler -> NEC_IR_CaptureISR，TIM3_IRQHandler -> Tick_IRQHandler
  Core/ Debug/ Ld/ Peripheral/ Startup/  MRS 生成的平台文件与启动文件
firmware/                 CH32V307_NEC_IR.elf / .hex、编译日志、离线仿真日志
docs/                     系统框图、NEC 时序、状态机流程、演示时间线
tools/nec_sim.py          离线 Python 镜像仿真（28 项测试）
```

## 关键设计

- **1 µs 计数**：TIM2 时钟 96 MHz，PSC=95 → 1 MHz，ARR=0xFFFF。
- **TIM2 是 16 位定时器**（CH32V307 数据手册表 2-2，TIM2~TIM5 均为 16 位），1 MHz 下 65.536 ms 回绕一次。NEC 相邻边沿最大间隔 9 ms，远小于 65.536 ms，因此捕获中断里用 `dt = (uint16_t)(now - last)` 求模 2^16 差值即可，不需要溢出计数；长帧（0xFF/0xFF，约 85 ms）跨回绕也已仿真验证。
- **中断只产生样本**：`TIM2_IRQHandler` 里读 `CCR1`、算 `dt`、读 `PA0` 电平、压 32 项环形 FIFO；不解析、不打印、不点灯。
- **主循环状态机**：`NEC_IR_Poll()` 取出样本，经 `IDLE → LEADER_HIGH → BIT_LOW → BIT_HIGH` 解析，全部用区间阈值（宏见 `nec_ir.h`）：

| 段 | 窗口（µs） |
|---|---|
| 毛刺过滤 | `< 300` 丢弃 |
| 引导低电平 | 7500 ~ 10500 |
| 引导高电平（正常帧） | 3800 ~ 5200 |
| 引导高电平（重复码） | 1900 ~ 2600 |
| 数据位低电平 | 350 ~ 800 |
| bit0 高电平 | 350 ~ 800 |
| bit1 高电平 | 1300 ~ 2000 |

- 任意状态只要在上升沿样本看到 `dt ∈ [7500, 10500]`（引导低电平结束）就立刻重同步进 `LEADER_HIGH`；时序落不进窗口计入 `timing_err` 并回 `IDLE`。
- 32 位按低位先发填入 `raw`：`addr = raw[7:0]`、`~addr = raw[15:8]`、`cmd = raw[23:16]`、`~cmd = raw[31:24]`；两对反码都正确才产生 `FRAME`，否则 `INVALID`（丢弃，不闪灯、不续活、不改键值）。
- 重复码只产生 `REPEAT`，沿用上次 `addr/cmd`、不覆盖键值。

## 演示行为（方案 A）

- 收到任意有效帧：PC0 取反“事件前正在显示的电平”保持 20 ms，再回到最新音量状态。
  - 灭着按音量+：直接点亮并保持（反相亮与音量 ON 重合）；
  - 亮着按音量-：直接熄灭；
  - 音量状态不变的键（电源键、未映射键、重复按同一音量键）：能看到 20 ms 反相闪烁；
  - 打印前先刷新 LED，避免串口阻塞吃掉 20 ms 闪烁。
- 音量+ → PC0 音量状态 ON；音量- → OFF；电源键 → 串口额外打印 `[POWER] addr=.. cmd=..`；未映射键打印实际 `cmd` 方便回头填宏。
- 按住不放：首个 `REPEAT` 到达时 PC1 亮并打印一次 `[HOLD]`；150 ms 内没有任何有效帧/重复码则 PC1 灭并打印 `[RELEASE]`。

## 串口输出示例

```
[FRAME] addr=0x00 cmd=0x46
[KEY] VOL+ -> PC0 volume state ON
[POWER] addr=0x00 cmd=0x45
[HOLD] long press cmd=0x45 (PC1 ON)
[RELEASE] no frame for 150 ms -> key released (PC1 OFF)
[INVALID] addr=0x00 cmd=0x46 checksum mismatch, frame dropped
```

## 编译与烧录

1. 打开 MounRiver Studio 3 → `File → Open Project` 选择 `CH32V307_NEC_IR`；或命令行在 `obj` 目录执行 `make clean && make -j4 all`。
2. 当前构建结果：`text 10572 / data 152 / bss 2468`，0 warning / 0 error。
3. WCH-Link 接 SWD，烧录 `firmware/CH32V307_NEC_IR.hex`（或重新编译后的 `obj/CH32V307_NEC_IR.hex`）。
4. 串口助手 115200-8-N-1 打开对应 COM 口，应看到启动横幅。
5. 按遥控器按键，观察 `[FRAME]` 打印的实际 `addr/cmd`；若与占位键值（0x46 / 0x15 / 0x45）不同，改 `User/main.c` 中三个 `KEY_xxx` 宏后重新编译。
6. 若 LED 极性相反（低电平点亮），把 `User/led.h` 的 `LED_ACTIVE_HIGH` 改为 0。

## 离线验证

- `firmware/build_log.txt`：MRS 工具链构建记录。
- `firmware/nec_sim_log.txt`：`tools/nec_sim.py` 的 28 项测试结果（正常帧、跨回绕、慢主循环、反码错误、重复码、孤立重复码、毛刺、±12% 时偏、截断帧、背靠背帧、错误引导高、0x00/0xFF 长帧，以及 PC0 闪烁/PC1 长按/150 ms 边界等应用层行为）。
- 离线仿真是对 `nec_ir.c` / `main.c` 逻辑的 Python 逐行镜像，不代表上板实测；上板后请以串口打印与示波器/逻辑分析仪波形为准。