from machine import Pin, UART
import time


# ============================================================
# L1 激光测距仪 -> ESP32：20Hz 低延迟读取版本
# ============================================================
#
# 目标：
# 1. ESP32 读取 L1 激光测距仪的连续测距数据。
# 2. L1 采样率是 20Hz，也就是约 50ms 一帧。
# 3. ESP32 每轮尽量读光 UART，只保留最新一帧，避免旧数据排队造成延迟。
# 4. Thonny 打印降频，避免控制台刷屏导致看起来延迟十几秒。
#
# 当前文件完成两步：
# 1. L1 -> ESP32：读取测距仪距离。
# 2. ESP32 -> PX4：把最新有效距离发给飞控。


# -----------------------------
# 1. L1 串口参数
# -----------------------------

L1_UART_ID = 1

# 串口接线必须交叉：
# ESP32 GPIO15(TX) -> L1 RX
# ESP32 GPIO16(RX) -> L1 TX
# ESP32 GND        -> L1 GND
L1_TX_PIN = 15
L1_RX_PIN = 16

# L1 默认串口：38400, 8N1。
L1_BAUDRATE = 38400

# False 发送 iACM：普通连续测量。
# True  发送 iFACM：快速连续测量。
USE_FAST_CONTINUOUS = False

# L1 采样率 20Hz，对应 50ms 一帧。
L1_SAMPLE_PERIOD_MS = 50

# 数据超过 300ms 没更新，就认为已经过期，不能用于飞控控制。
# L1 是 20Hz，正常 50ms 一帧；300ms 表示连续约 6 帧没收到才判定失效。
DATA_STALE_MS = 300

# Thonny 打印频率。200ms 打印一次，也就是 5Hz。
# 内部读取仍然按 20Hz 处理。
PRINT_PERIOD_MS = 200

# 调试用。True 时会打印原始十六进制串口数据。
DEBUG_RAW = False


# -----------------------------
# 2. PX4 串口发送参数
# -----------------------------

# ESP32 发给 PX4 使用另一个 UART，避免和 L1 的 UART1 冲突。
PX4_UART_ID = 2

# 使用 GPIO17 作为 ESP32 -> PX4 的 TX。
# 接线：
# ESP32 GPIO17(TX) -> PX4 TELEM2 RX
# ESP32 GND        -> PX4 GND
PX4_TX_PIN = 17

# PX4 要求：115200, 8N1。
PX4_BAUDRATE = 115200

# PX4 要求连续发送，频率 10~50Hz。
# 这里默认 20Hz，刚好和 L1 的 20Hz 采样率一致。
PX4_SEND_PERIOD_MS = 50

# 距离无效时是否发送 0xFFFF。
# False 表示距离无效时不发帧，更安全。
# True 表示发送 AA 55 FF FF 00 0D 0A。
SEND_INVALID_FRAME = False

# 没有 USB-TTL 时，用这个在 Thonny 里确认 ESP32 发给 PX4 的帧。
DEBUG_PRINT_PX4_FRAME = True
PX4_DEBUG_PRINT_PERIOD_MS = 1000

# 固定距离测试模式。
# None 表示发送 L1 实测距离。
# 改成 500 表示不管 L1 测到多少，都固定发送 500mm：
# AA 55 01 F4 00 0D 0A
PX4_TEST_FIXED_DISTANCE_MM = None


class L1DistanceSensor:
    """读取 MyAntenna L1 激光测距仪。"""

    def __init__(
        self,
        uart_id=L1_UART_ID,
        tx_pin=L1_TX_PIN,
        rx_pin=L1_RX_PIN,
        baudrate=L1_BAUDRATE,
    ):
        self.uart = UART(
            uart_id,
            baudrate=baudrate,
            bits=8,
            parity=None,
            stop=1,
            tx=Pin(tx_pin),
            rx=Pin(rx_pin),
            timeout=20,
            timeout_char=5,
        )
        self._buffer = b""

    def clear_rx(self, timeout_ms=100):
        """清空 UART 接收区旧数据。"""
        start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            count = self.uart.any()
            if count:
                self.uart.read(count)
            else:
                break

    def drain_until_quiet(self, quiet_ms=200, timeout_ms=1000):
        """等待串口安静，避免启动时读到旧数据。"""
        start = time.ticks_ms()
        last_data = time.ticks_ms()

        while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            count = self.uart.any()
            if count:
                self.uart.read(count)
                last_data = time.ticks_ms()
            elif time.ticks_diff(time.ticks_ms(), last_data) >= quiet_ms:
                return
            time.sleep_ms(5)

    def write_command(self, command):
        """发送 L1 命令，命令结尾必须加 \r\n。"""
        self.clear_rx()
        if isinstance(command, str):
            command = command.encode()
        self.uart.write(command + b"\r\n")

    def stop(self):
        """iHALT：停止测量。"""
        self.write_command("iHALT")

    def start_continuous(self, fast=False):
        """iACM：普通连续测量；iFACM：快速连续测量。"""
        self.write_command("iFACM" if fast else "iACM")

    def read_latest_distance(self):
        """
        低延迟读取。

        直接读取 UART 当前已经收到的全部字节。
        如果 buffer 里有多条 D=...#，只返回最后一条，也就是最新距离。
        """
        latest = None

        count = self.uart.any()
        if count:
            data = self.uart.read(count)
            if data:
                self._buffer += data

        while True:
            frame = self._pop_frame()
            if frame is None:
                break
            result = self._parse_frame(frame)
            if result is not None:
                latest = result

        if len(self._buffer) > 96:
            if DEBUG_RAW:
                print("drop hex:", self._bytes_to_hex(self._buffer))
            self._buffer = b""

        return latest

    def _pop_frame(self):
        """从 buffer 里取出一帧完整数据，没有完整帧就返回 None。"""
        frame_end = self._find_frame_end()
        if frame_end < 0:
            return None

        frame_bytes = self._buffer[:frame_end + 1].strip()
        self._buffer = self._buffer[frame_end + 1:]

        if DEBUG_RAW and frame_bytes:
            print("raw hex:", self._bytes_to_hex(frame_bytes))

        return self._bytes_to_text(frame_bytes)

    def _read_frame(self, timeout_ms=5):
        """从 UART 读取一帧，结束符是 #、\r 或 \n。"""
        start = time.ticks_ms()

        while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            count = self.uart.any()
            if count:
                data = self.uart.read(count)
                if data:
                    self._buffer += data
                    frame_end = self._find_frame_end()

                    if frame_end >= 0:
                        frame_bytes = self._buffer[:frame_end + 1].strip()
                        self._buffer = self._buffer[frame_end + 1:]

                        if DEBUG_RAW and frame_bytes:
                            print("raw hex:", self._bytes_to_hex(frame_bytes))

                        return self._bytes_to_text(frame_bytes)

                    # 一直没有结束符，说明大概率是乱码或旧数据，丢掉。
                    if len(self._buffer) > 96:
                        if DEBUG_RAW:
                            print("drop hex:", self._bytes_to_hex(self._buffer))
                        self._buffer = b""

            time.sleep_ms(1)

        return None

    def _find_frame_end(self):
        positions = []
        for end_byte in (b"#", b"\r", b"\n"):
            index = self._buffer.find(end_byte)
            if index >= 0:
                positions.append(index)
        return min(positions) if positions else -1

    def _parse_frame(self, frame):
        """
        正常帧：D=0.447m,565#
        错误帧：E=256
        """
        if not frame:
            return None

        error_start = frame.find("E=")
        distance_start = frame.find("D=")

        if error_start >= 0 and (distance_start < 0 or error_start < distance_start):
            frame = frame[error_start:]
            error_text = frame[2:].strip()
            return {
                "ok": False,
                "error": int(error_text) if error_text.isdigit() else error_text,
                "raw": frame,
            }

        if distance_start < 0:
            return None

        frame = frame[distance_start:]
        payload = frame[2:].strip()
        signal = None

        if "," in payload:
            distance_text, signal_text = payload.split(",", 1)
            signal_text = signal_text.replace("#", "").strip()
            if signal_text.isdigit():
                signal = int(signal_text)
        else:
            distance_text = payload

        distance_text = distance_text.replace("m", "").replace("#", "").strip()

        try:
            distance_m = float(distance_text)
        except ValueError:
            return None

        return {
            "ok": True,
            "distance_m": distance_m,
            "distance_mm": int(distance_m * 1000),
            "signal": signal,
            "raw": frame,
        }

    def _bytes_to_text(self, data):
        chars = []
        for byte in data:
            if 32 <= byte <= 126:
                chars.append(chr(byte))
        return "".join(chars)

    def _bytes_to_hex(self, data):
        return " ".join("%02X" % byte for byte in data)


def make_px4_frame(distance_mm):
    """生成 AA 55 DIST_H DIST_L 00 0D 0A 距离帧。"""
    if distance_mm < 0 or distance_mm > 0xFFFF:
        return None

    dist_h = (distance_mm >> 8) & 0xFF
    dist_l = distance_mm & 0xFF
    return bytes((0xAA, 0x55, dist_h, dist_l, 0x00, 0x0D, 0x0A))


class PX4DistanceSender:
    """按指定 7 字节格式把距离发送给 PX4。"""

    def __init__(
        self,
        uart_id=PX4_UART_ID,
        tx_pin=PX4_TX_PIN,
        baudrate=PX4_BAUDRATE,
    ):
        # PX4 这里只需要 ESP32 发数据，所以只配置 TX。
        # 格式是 115200, 8N1。
        self.uart = UART(
            uart_id,
            baudrate=baudrate,
            bits=8,
            parity=None,
            stop=1,
            tx=Pin(tx_pin),
            timeout=20,
            timeout_char=5,
        )

    def send_distance_mm(self, distance_mm):
        """
        发送 7 字节距离帧：

        AA 55 DIST_H DIST_L 00 0D 0A

        距离(mm) = (DIST_H << 8) | DIST_L
        """
        frame = make_px4_frame(distance_mm)
        if frame is None:
            return False

        if not self._write_frame(frame):
            return False

        return frame

    def send_invalid(self):
        """可选：发送 0xFFFF 表示无效距离。默认主程序不使用。"""
        frame = make_px4_frame(0xFFFF)
        if not self._write_frame(frame):
            return False

        return frame

    def _write_frame(self, frame):
        try:
            sent_bytes = self.uart.write(frame)
        except Exception as error:
            print("PX4 UART send failed:", error)
            return False

        if sent_bytes != len(frame):
            accepted_bytes = 0 if sent_bytes is None else sent_bytes
            print(
                "PX4 UART send incomplete: %d/%d bytes"
                % (accepted_bytes, len(frame))
            )
            return False

        return True


def bytes_to_hex(data):
    return " ".join("%02X" % byte for byte in data)


def main():
    print("L1 -> ESP32 -> PX4 distance bridge")
    print(
        "L1 UART%d TX=GPIO%d RX=GPIO%d baud=%d"
        % (L1_UART_ID, L1_TX_PIN, L1_RX_PIN, L1_BAUDRATE)
    )
    print(
        "PX4 UART%d TX=GPIO%d baud=%d"
        % (PX4_UART_ID, PX4_TX_PIN, PX4_BAUDRATE)
    )
    print("L1 sample: 20Hz, period: %d ms" % L1_SAMPLE_PERIOD_MS)
    print("PX4 send period: %d ms" % PX4_SEND_PERIOD_MS)

    sensor = L1DistanceSensor()
    px4 = PX4DistanceSender()

    # 启动时先停一次，再清空旧数据。
    sensor.stop()
    sensor.drain_until_quiet()
    time.sleep_ms(500)

    # 开启连续测量。
    sensor.start_continuous(fast=USE_FAST_CONTINUOUS)
    print("L1 mode:", "iFACM" if USE_FAST_CONTINUOUS else "iACM")

    latest_distance = None
    latest_update_ms = None
    last_print_ms = time.ticks_ms()
    last_px4_send_ms = time.ticks_ms()
    last_px4_debug_print_ms = time.ticks_ms()
    last_px4_frame = None
    last_px4_distance_mm = None

    while True:
        # 高频读取 UART。读到多帧时只保留最新一帧。
        result = sensor.read_latest_distance()
        now = time.ticks_ms()

        if result is not None:
            latest_distance = result
            latest_update_ms = now

        # 按固定频率发送给 PX4。
        # 这里只发送最新有效距离；如果数据过期或传感器报错，默认不发帧。
        if time.ticks_diff(now, last_px4_send_ms) >= PX4_SEND_PERIOD_MS:
            last_px4_send_ms = now

            distance_is_fresh = (
                latest_update_ms is not None
                and time.ticks_diff(now, latest_update_ms) <= DATA_STALE_MS
            )

            if (
                PX4_TEST_FIXED_DISTANCE_MM is not None
                or (
                    distance_is_fresh
                    and latest_distance is not None
                    and latest_distance["ok"]
                )
            ):
                if PX4_TEST_FIXED_DISTANCE_MM is not None:
                    distance_mm = PX4_TEST_FIXED_DISTANCE_MM
                else:
                    distance_mm = latest_distance["distance_mm"]

                sent_frame = px4.send_distance_mm(distance_mm)
                if sent_frame:
                    last_px4_frame = sent_frame
                    last_px4_distance_mm = distance_mm
                else:
                    last_px4_frame = None
                    last_px4_distance_mm = None
            elif SEND_INVALID_FRAME:
                sent_frame = px4.send_invalid()
                if sent_frame:
                    last_px4_frame = sent_frame
                    last_px4_distance_mm = 0xFFFF
                else:
                    last_px4_frame = None
                    last_px4_distance_mm = None
            else:
                # 不保留旧帧，避免调试输出看起来像仍在发送过期距离。
                last_px4_frame = None
                last_px4_distance_mm = None

        if (
            DEBUG_PRINT_PX4_FRAME
            and last_px4_frame is not None
            and time.ticks_diff(now, last_px4_debug_print_ms)
            >= PX4_DEBUG_PRINT_PERIOD_MS
        ):
            last_px4_debug_print_ms = now
            print(
                "PX4 frame: %s, distance=%s mm"
                % (bytes_to_hex(last_px4_frame), last_px4_distance_mm)
            )

        # 打印降频，避免 Thonny 控制台积压造成假延迟。
        if time.ticks_diff(now, last_print_ms) >= PRINT_PERIOD_MS:
            last_print_ms = now

            if latest_update_ms is None:
                print("L1 no data")
            elif time.ticks_diff(now, latest_update_ms) > DATA_STALE_MS:
                print("L1 stale data")
            elif latest_distance["ok"]:
                age_ms = time.ticks_diff(now, latest_update_ms)
                msg = "L1 latest: %d mm, %.3f m, signal: %s, age: %d ms"
                print(msg % (
                    latest_distance["distance_mm"],
                    latest_distance["distance_m"],
                    latest_distance["signal"],
                    age_ms,
                ))
            else:
                print("L1 error: %s raw: %s" % (
                    latest_distance["error"],
                    latest_distance["raw"],
                ))

        # 10ms 检查一次 UART，比 L1 的 50ms 采样周期更快，能及时拿到新帧。
        time.sleep_ms(10)


if __name__ == "__main__":
    main()
