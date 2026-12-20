# agri-sensor-node

智慧农业环境监测节点的固件骨架（C99，裸机，无第三方依赖）。
模拟/替换 HAL 后即可在 PC 上运行完整业务逻辑：周期采样 → 滞回 + 软启停灌溉控制 → 串口上报 → 上位机下发阈值 → 传感器故障保护。

## 分层结构

```
┌──────────────────────────────────────────────┐
│  app    sensor_node.c   状态机 / 控制 / 上报   │
├──────────────────────────────────────────────┤
│  proto  protocol.c      帧编解码 + CRC16/Modbus │
├──────────────────────────────────────────────┤
│  hal    hal.h           统一的硬件抽象接口       │
│         ├─ hal_sim.c    PC 仿真实现（本仓库）     │
│         └─ 你的 MCU 驱动（ADC/I2C/单总线/PWM/UART）│
└──────────────────────────────────────────────┘
```

应用层只依赖 `include/hal.h` 的 5 个函数：`sensor_read`、`pump_set_pwm`、`uart_send`、`get_tick_ms`、`led_set`。
移植到 STM32 时只换 HAL 实现，`sensor_node.c`、`protocol.c` 一行不改。

## 串口协议

```
[0] 0xAA  帧头 1
[1] 0x55  帧头 2
[2] LEN   = 1 + 数据长度（CMD + DATA 的字节数），1 ~ 25
[3] CMD   0x01 上报 / 0x02 设阈值 / 0x03 心跳
[4..]     DATA
[..]      CRC16/Modbus（低字节在前），覆盖 [LEN, CMD, DATA...]
```

| 命令 | 方向 | 数据 |
| --- | --- | --- |
| 0x01 环境数据上报 | 节点 → 上位机 | seq(2) 温度(2, ×10℃) 空气湿度(2, ×10%RH) 土壤湿度(2, ×10%) 光照(2, lux) 水泵PWM(1) 状态(1) 故障计数(1)，共 13 字节 |
| 0x02 设置阈值 | 上位机 → 节点 | 低阈值(2, u16 LE) 高阈值(2, u16 LE)，单位 ×10%，要求 low < high |
| 0x03 心跳 | 节点 → 上位机 | 无数据 |

示例帧（上报帧，19 字节）：`AA 55 0E 01 00 00 E1 00 6C 02 3E 01 F4 01 00 02 00 XX XX`

## 状态机

```
INIT ──第一个周期──▶ IDLE
IDLE ──土壤湿度 < 启动阈值──▶ IRRIGATING
IRRIGATING ──土壤湿度 ≥ 停止阈值 且 PWM 降到 0──▶ IDLE
任意状态 ──连续 3 次采样失败──▶ FAULT（水泵强制关闭）
FAULT ──连续 3 次采样成功──▶ IDLE
```

控制细节：

- **滞回**：低于 `soil_low` 才开泵，高于 `soil_high` 才停泵，中间区间保持原状态，避免阈值附近频繁启停。
- **软启动 / 软停止**：PWM 每 200ms 调整 20%，从 0 升到 100% 需要 1s，降到 0 同样逐步下降，减小水泵电流冲击。
- **故障保护**：连续 3 次采样失败进入 `FAULT`，立即关泵、关指示灯；恢复要连续 3 次成功，防止传感器接触不良时状态抖动。
- **非阻塞**：`sensor_node_step()` 在主循环里反复调用，内部用毫秒时基（`(int32_t)(now - deadline) >= 0`，uint32 回绕安全）调度采样（1s）、控制节拍（200ms）、上报（5s）。

## 快速开始

### GCC / Clang / MinGW

```bash
make test   # 56 项断言：协议、状态机、滞回、故障保护、上报帧
make sim    # 跑 40 秒虚拟时间仿真
```

### MSVC（Visual Studio 2022 开发者命令行）

```bat
cl /nologo /utf-8 /std:c11 /W4 /Iinclude src\*.c tests\test_node.c /Fe:build\test_node.exe /Fo:build\
cl /nologo /utf-8 /std:c11 /W4 /Iinclude src\*.c apps\main_sim.c /Fe:build\main_sim.exe /Fo:build\
```

### 测试输出

```
==== agri-sensor-node tests ====
[1/4] protocol ...
[2/4] control & state machine ...
[3/4] threshold command ...
[4/4] report frame ...
----
checks: 56, failures: 0
ALL TESTS PASSED
```

### 仿真输出（`make sim`）

```
[STATE     0 ms] INIT       -> IDLE       土壤=25.0% 水泵PWM=0%
[STATE  1000 ms] IDLE       -> IRRIGATING 土壤=25.0% 水泵PWM=0%
[TX     5010 ms] 19 字节: AA 55 0E 01 00 00 E1 00 6C 02 3E 01 ...
[SIM   10000 ms] 上位机下发阈值设置帧（10 字节）
[TX    10010 ms] 19 字节: AA 55 0E 01 01 00 DE 00 6C 02 A2 01 ...
[TX    15010 ms] 19 字节: AA 55 0E 01 02 00 E3 00 6C 02 06 02 ...
[STATE 17800 ms] IRRIGATING -> IDLE       土壤=56.6% 水泵PWM=0%
[TX    20010 ms] 19 字节: AA 55 0E 01 03 00 E0 00 6C 02 36 02 ...
...
[END    40010 ms] 上报帧 8 个，土壤=56.6%，阈值=35.0%/55.0%，状态=IDLE
```

仿真场景：初始土壤 25%（低于 30% 启动阈值）→ 1000ms 采样后进入灌溉，PWM 软启动到 100%；10s 时模拟上位机把阈值改为 35% / 55%；土壤升到 55% 以上后软停止并回到 IDLE；全程每 5s 上报一帧，共 8 帧。

## 移植到 STM32（示例）

```c
/* 1. 实现 hal_t 里的 5 个函数，把仿真用的 hal_sim.c 换成你的驱动 */
static bool my_sensor_read(sensor_sample_t *out) {
    out->air_temp_x10   = sht30_temp_x10();   /* 例如 SHT30 / DHT11 */
    out->air_humi_x10   = sht30_humi_x10();
    out->soil_moist_x10 = adc_to_soil_x10(ADC_CH_SOIL);
    out->light_lux      = bh1750_lux();
    return true;
}
static void my_uart_send(const uint8_t *d, uint16_t n) { uart1_send_dma(d, n); }
static const hal_t BOARD_HAL = { my_sensor_read, pump_pwm_set, my_uart_send, HAL_GetTick, led_set };

/* 2. main 循环：HAL_UART_RxCpltCallback 里把收到的字节交给 sensor_node_on_rx */
int main(void) {
    sensor_node_t node;
    board_init();
    sensor_node_init(&node, &BOARD_HAL);
    while (1) {
        sensor_node_step(&node);
        if (uart_rx_frame_ready()) {
            uint8_t buf[32]; uint16_t n = uart_take(buf);
            sensor_node_on_rx(&node, buf, n);
        }
    }
}
```

- `get_tick_ms` 直接用 `HAL_GetTick()`（1ms 溢出中断）。
- 阈值修改可以用 Flash 掉电保存：在 `sensor_node_set_thresholds` 之后再写一次参数区即可。
- 采样值全部用定点整数（×10），Cortex-M0 上也不需要浮点单元。

## 目录结构

```
agri-sensor-node/
├── include/   hal.h  protocol.h  sensor_node.h  hal_sim.h
├── src/       hal_sim.c  protocol.c  sensor_node.c
├── apps/      main_sim.c        PC 仿真入口
├── tests/     test_node.c       56 项断言
├── Makefile
└── README.md
```

## License

MIT
