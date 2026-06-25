# ESP32 L1 激光测距仪到 PX4 串口桥接

本项目用于在 ESP32 的 MicroPython 固件上运行 `L1_32_PX4.py`，读取 MyAntenna L1 激光测距仪的连续测距数据，并把最新有效距离按固定 7 字节帧发送给 PX4 飞控。

## 主要功能

- 通过 ESP32 `UART1` 读取 L1 激光测距仪数据。
- 启动时向 L1 发送 `iHALT` 停止旧测量，再进入连续测量模式。
- 支持普通连续测量 `iACM` 和快速连续测量 `iFACM`。
- L1 默认按 20Hz 输出，ESP32 每轮尽量读空串口缓存，只保留最新一帧，减少旧数据排队造成的延迟。
- 解析 L1 正常距离帧，例如 `D=0.447m,565#`，得到米、毫米和信号强度。
- 识别 L1 错误帧，例如 `E=256`，错误或数据过期时默认不向 PX4 发送距离。
- 通过 ESP32 `UART2` 将最新有效距离发送给 PX4，默认发送频率 20Hz。
- 在 Thonny 控制台降频打印 L1 距离、PX4 发送帧和错误信息，便于调试。
- 支持固定距离测试模式，方便在不依赖 L1 实测值时验证 PX4 接收链路。

## 串口与接线

### L1 到 ESP32

| 设备 | 引脚 | 连接到 |
| --- | --- | --- |
| ESP32 | GPIO15 TX | L1 RX |
| ESP32 | GPIO16 RX | L1 TX |
| ESP32 | GND | L1 GND |

- 串口：`UART1`
- 波特率：`38400`
- 格式：`8N1`

### ESP32 到 PX4

| 设备 | 引脚 | 连接到 |
| --- | --- | --- |
| ESP32 | GPIO17 TX | PX4 TELEM2 RX |
| ESP32 | GND | PX4 GND |

- 串口：`UART2`
- 波特率：`115200`
- 格式：`8N1`

注意：串口 TX/RX 需要交叉连接，ESP32、L1 和 PX4 必须共地。

## 发送给 PX4 的数据帧

`L1_32_PX4.py` 使用 7 字节二进制帧发送距离：

```text
AA 55 DIST_H DIST_L 00 0D 0A
```

距离单位为毫米：

```text
distance_mm = (DIST_H << 8) | DIST_L
```

例如距离为 `500 mm` 时，发送帧为：

```text
AA 55 01 F4 00 0D 0A
```

如果距离无效，默认不发送帧。也可以把 `SEND_INVALID_FRAME` 改为 `True`，让程序发送 `AA 55 FF FF 00 0D 0A` 表示无效距离。

## 使用步骤

1. 给 ESP32 刷入 MicroPython 固件，并用 Thonny、mpremote 或其他工具连接 ESP32。
2. 按上面的接线表连接 L1、ESP32 和 PX4，确认所有设备共地。
3. 将 `L1_32_PX4.py` 上传到 ESP32 文件系统。
4. 如果需要上电自动运行，将 `L1_32_PX4.py` 保存为 ESP32 文件系统中的 `main.py`；如果只想临时测试，可以在 Thonny 中直接运行 `L1_32_PX4.py`。
5. 重启或运行脚本后，控制台应看到类似信息：

   ```text
   L1 -> ESP32 -> PX4 distance bridge
   L1 UART1 TX=GPIO15 RX=GPIO16 baud=38400
   PX4 UART2 TX=GPIO17 baud=115200
   L1 mode: iACM
   ```

6. L1 正常输出距离后，控制台会周期性打印最新距离：

   ```text
   L1 latest: 447 mm, 0.447 m, signal: 565, age: 0 ms
   ```

7. 如果 `DEBUG_PRINT_PX4_FRAME = True`，控制台每秒会打印一次发送给 PX4 的帧：

   ```text
   PX4 frame: AA 55 01 BF 00 0D 0A, distance=447 mm
   ```

## 常用配置

在 `L1_32_PX4.py` 顶部可以修改这些参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `USE_FAST_CONTINUOUS` | `False` | `False` 使用 `iACM`，`True` 使用 `iFACM` |
| `DATA_STALE_MS` | `300` | 距离超过该时间未更新就判定为过期 |
| `PRINT_PERIOD_MS` | `200` | Thonny 控制台打印周期 |
| `PX4_SEND_PERIOD_MS` | `50` | 发送给 PX4 的周期，默认 20Hz |
| `SEND_INVALID_FRAME` | `False` | 距离无效时是否发送 `0xFFFF` |
| `DEBUG_PRINT_PX4_FRAME` | `True` | 是否在控制台打印 PX4 发送帧 |
| `PX4_TEST_FIXED_DISTANCE_MM` | `None` | 固定距离测试值，设为 `500` 会固定发送 500mm |

## 调试建议

- 如果控制台一直显示 `L1 no data`，检查 L1 电源、TX/RX 是否交叉、波特率是否为 `38400`。
- 如果出现 `L1 stale data`，说明曾经收到数据，但超过 `DATA_STALE_MS` 没有新数据。
- 如果 PX4 没有收到数据，先确认 ESP32 `GPIO17 TX` 接到 PX4 对应串口的 RX，并确认 PX4 端口波特率为 `115200`。
- 没有 USB-TTL 时，可以通过 `DEBUG_PRINT_PX4_FRAME` 在 Thonny 中确认 ESP32 是否正在发给 PX4。
- 需要单独验证 PX4 接收时，可以把 `PX4_TEST_FIXED_DISTANCE_MM` 改为固定值，例如 `500`。

## 文件说明

- `L1_32_PX4.py`：L1 测距仪到 PX4 的低延迟桥接程序，推荐用于实际测试。
- `main.py`：固定距离帧发送测试程序，用于单独验证 ESP32 到 PX4 的串口发送链路。
