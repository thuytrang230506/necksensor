"""
head_angle_monitor_ble.py
Đo góc cúi đầu lâm sàng — 2 MPU6050 (T1-T3 + Chỏm đầu)

Thay đổi so với v3 (Serial):
  [B1] Thay pyserial → bleak (BLE async library)
  [B2] Tự động scan và kết nối thiết bị BLE theo tên "MPU6050_HEAD"
  [B3] BLE notify callback thay thế readline()
  [B4] Reconnect tự động khi mất BLE
  [B5] Thread-safe bridge giữa asyncio (BLE) và tkinter/matplotlib (GUI)

Giữ nguyên hoàn toàn:
  - CRC8 validation
  - AdaptiveMadgwick
  - SensorPipeline
  - Calibration
  - Matplotlib plot

Cài dependencies:
  pip install bleak numpy pandas matplotlib

QUAN TRỌNG: bleak chạy trên asyncio, matplotlib chạy trên main thread.
  → Dùng threading.Thread để chạy asyncio loop riêng, giao tiếp qua queue.
"""

import asyncio
import threading
import time
import math
import os
import queue
import signal
import sys

# Force unbuffered stdout — mọi print() flush ngay lập tức
# reconfigure() là cách chuẩn Python 3.7+, không side effect
try:
    sys.stdout.reconfigure(line_buffering=True)
    sys.stderr.reconfigure(line_buffering=True)
except AttributeError:
    # Fallback: override builtins.print để luôn flush=True
    import builtins
    _orig = builtins.print
    def _print(*a, **kw):
        kw.setdefault('flush', True)
        _orig(*a, **kw)
    builtins.print = _print

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation
from collections import deque
from datetime import datetime

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

# ══════════════════════════════════════════════════════════════
# CẤU HÌNH
# ══════════════════════════════════════════════════════════════
# Tên thiết bị BLE — phải khớp với BLE_DEVICE_NAME trong .ino
BLE_DEVICE_NAME     = "MPU6050_HEAD"

# UUID Nordic UART Service — phải khớp với .ino
SERVICE_UUID        = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
CHAR_UUID_TX        = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # Notify: ESP32 → PC
CHAR_UUID_RX        = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # Write:  PC → ESP32

SAMPLE_RATE_HZ  = 50           # Khớp với ESP32 (giảm từ 100 xuống 50 cho BLE)
CALIB_SECONDS   = 3
PLOT_WINDOW_S   = 15
LERP_ALPHA      = 0.25  # UI smoothing: 0.0=không mượt, 1.0=raw, 0.25 là điểm cân bằng tốt
OUTPUT_DIR      = "recordings"

# Ngưỡng lâm sàng (CROM)
CLINICAL_PITCH_MAX =  50.0
CLINICAL_PITCH_MIN = -50.0
CLINICAL_ROLL_MAX  =  45.0
CLINICAL_ROLL_MIN  = -45.0

# Adaptive Madgwick
BETA_MIN      = 0.02    # Tăng từ 0.006 → 0.02: accel correction không bao giờ tắt hoàn toàn
BETA_MAX      = 0.08
ACCEL_THR     = 0.08
ZERO_VEL_THR  = 0.008   # rad/s — ngưỡng coi gyro = 0 để Zero Velocity Update (ZUPT)


# ══════════════════════════════════════════════════════════════
# CRC8 — giữ nguyên
# ══════════════════════════════════════════════════════════════
def crc8(data: str) -> int:
    crc = 0x00
    for b in data.encode("ascii"):
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) if (crc & 0x80) else (crc << 1)
        crc &= 0xFF
    return crc


def validate_and_parse(line: str):
    """
    Parse 1 dòng CSV. Trả về list[float] 15 phần tử nếu hợp lệ, None nếu không.
    """
    parts = line.split(",")
    if len(parts) != 16:
        return None
    try:
        payload      = ",".join(parts[:15])
        expected_crc = int(parts[15])
        actual_crc   = crc8(payload)
        if expected_crc != actual_crc:
            return None
        return list(map(float, parts[:15]))
    except (ValueError, IndexError):
        return None


# ══════════════════════════════════════════════════════════════
# ADAPTIVE MADGWICK — giữ nguyên hoàn toàn
# ══════════════════════════════════════════════════════════════
class AdaptiveMadgwick:
    """
    Madgwick filter với 2 cải tiến chống drift:
    1. BETA_MIN tăng lên 0.02 — accel correction luôn đủ mạnh
    2. ZUPT (Zero Velocity Update) — khi gyro gần 0, zero-out hoàn toàn
       để ngăn bias tích lũy trong lúc sensor đứng yên
    """
    def __init__(self, freq=100.0, beta_min=BETA_MIN, beta_max=BETA_MAX,
                 accel_thr=ACCEL_THR, zupt_thr=ZERO_VEL_THR):
        self.freq     = freq
        self.bmin     = beta_min
        self.bmax     = beta_max
        self.athr     = accel_thr
        self.zupt_thr = zupt_thr
        # Dùng list 4 float thay np.array → tránh allocation mỗi update
        self.q        = [1.0, 0.0, 0.0, 0.0]
        self.beta     = beta_max

    def _adapt_beta(self, ax, ay, az):
        dev       = abs(math.sqrt(ax*ax + ay*ay + az*az) - 1.0)
        alpha     = min(dev / self.athr, 1.0)
        self.beta = self.bmin + (1.0 - alpha) * (self.bmax - self.bmin)

    def update(self, gx, gy, gz, ax, ay, az, dt=None):
        if dt is None:
            dt = 1.0 / self.freq
        self._adapt_beta(ax, ay, az)
        beta = self.beta
        q0, q1, q2, q3 = self.q

        # ZUPT: nếu gyro gần 0 trên cả 3 trục → sensor đứng yên
        # Bỏ qua tích phân gyro, chỉ chạy accel correction
        # Ngăn bias nhỏ tích lũy thành drift lớn theo thời gian
        gyro_mag = math.sqrt(gx*gx + gy*gy + gz*gz)
        if gyro_mag < self.zupt_thr:
            gx = gy = gz = 0.0

        n = math.sqrt(ax*ax + ay*ay + az*az)
        if n < 1e-6:
            # Accel không tin cậy — chỉ propagate gyro
            q0 += 0.5 * (-q1*gx - q2*gy - q3*gz) * dt
            q1 += 0.5 * ( q0*gx + q2*gz - q3*gy) * dt
            q2 += 0.5 * ( q0*gy - q1*gz + q3*gx) * dt
            q3 += 0.5 * ( q0*gz + q1*gy - q2*gx) * dt
        else:
            ax /= n; ay /= n; az /= n
            q0q0 = q0*q0; q1q1 = q1*q1; q2q2 = q2*q2; q3q3 = q3*q3
            s0 = 4*q0*q2q2 + 2*q2*ax + 4*q0*q1q1 - 2*q1*ay
            s1 = (4*q1*q3q3 - 2*q3*ax + 4*q0q0*q1 - 2*q0*ay
                  - 4*q1 + 8*q1*q1q1 + 8*q1*q2q2 + 4*q1*az)
            s2 = (4*q0q0*q2 + 2*q0*ax + 4*q2*q3q3 - 2*q3*ay
                  - 4*q2 + 8*q2*q1q1 + 8*q2*q2q2 + 4*q2*az)
            s3 = 4*q1q1*q3 - 2*q1*ax + 4*q2q2*q3 - 2*q2*ay
            sn = math.sqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3)
            if sn > 1e-6:
                s0 /= sn; s1 /= sn; s2 /= sn; s3 /= sn
            q0 += (0.5*(-q1*gx - q2*gy - q3*gz) - beta*s0) * dt
            q1 += (0.5*( q0*gx + q2*gz - q3*gy) - beta*s1) * dt
            q2 += (0.5*( q0*gy - q1*gz + q3*gx) - beta*s2) * dt
            q3 += (0.5*( q0*gz + q1*gy - q2*gx) - beta*s3) * dt

        # Normalize — dùng scalar math thay vì numpy để tránh allocation
        qn = math.sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3)
        self.q = [q0/qn, q1/qn, q2/qn, q3/qn]
        return self.q[:]   # shallow copy đủ dùng

    def get_q(self):   return self.q[:]
    def reset(self):   self.q = [1.0, 0.0, 0.0, 0.0]


# ══════════════════════════════════════════════════════════════
# QUATERNION UTILITIES — giữ nguyên
# ══════════════════════════════════════════════════════════════
def q_inv(q):
    # Conjugate = inverse với unit quaternion, dùng tuple tránh allocation
    return (q[0], -q[1], -q[2], -q[3])

def q_mul(q, r):
    q0,q1,q2,q3 = q; r0,r1,r2,r3 = r
    return (
        q0*r0 - q1*r1 - q2*r2 - q3*r3,
        q0*r1 + q1*r0 + q2*r3 - q3*r2,
        q0*r2 - q1*r3 + q2*r0 + q3*r1,
        q0*r3 + q1*r2 - q2*r1 + q3*r0,
    )

def q_to_euler(q):
    q0,q1,q2,q3 = q
    pitch = math.asin(max(-1.0, min(1.0, 2*(q0*q2 - q3*q1)))) * 180.0/math.pi
    roll  = math.atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1*q1 + q2*q2)) * 180.0/math.pi
    return pitch, roll

def relative_pitch_roll(q_base, q_head):
    q_rel = q_mul(q_inv(q_base), q_head)
    # Đảm bảo phần thực dương (canonical form) — tránh flip đột ngột 180°
    if q_rel[0] < 0:
        q_rel = (-q_rel[0], -q_rel[1], -q_rel[2], -q_rel[3])
    return q_to_euler(q_rel)


# ══════════════════════════════════════════════════════════════
# SENSOR PIPELINE — giữ nguyên
# ══════════════════════════════════════════════════════════════
class SensorPipeline:
    """
    Pipeline với online gyro bias tracking:
    - Trong lúc ZUPT (sensor đứng yên), cập nhật bias liên tục
      bằng EMA (exponential moving average) với alpha rất nhỏ
    - Bias bám theo nhiệt độ và điều kiện môi trường thay đổi
    - Không làm lệch bias trong lúc sensor đang chuyển động
    """
    BIAS_ALPHA = 2e-4   # EMA alpha cho bias update khi ZUPT — đủ chậm để không bị noisy

    def __init__(self, freq=100.0):
        self.madgwick   = AdaptiveMadgwick(freq=freq)
        self.gyro_bias  = [0.0, 0.0, 0.0]
        self.last_ts_us = None

    def process(self, gx, gy, gz, ax, ay, az, ts_us: float):
        # Trừ bias tích lũy
        gx -= self.gyro_bias[0]
        gy -= self.gyro_bias[1]
        gz -= self.gyro_bias[2]

        # Online bias update: chỉ chạy khi ZUPT (gyro gần 0)
        # EMA cực chậm → bias tracking mà không làm nhiễu chuyển động thật
        gyro_mag = math.sqrt(gx*gx + gy*gy + gz*gz)
        if gyro_mag < ZERO_VEL_THR:
            a = self.BIAS_ALPHA
            self.gyro_bias[0] += a * gx
            self.gyro_bias[1] += a * gy
            self.gyro_bias[2] += a * gz

        dt = None
        if self.last_ts_us is not None:
            raw_dt = (ts_us - self.last_ts_us) * 1e-6
            if 0.005 <= raw_dt <= 0.1:
                dt = raw_dt
        self.last_ts_us = ts_us
        return self.madgwick.update(gx, gy, gz, ax, ay, az, dt)

    def get_q(self):   return self.madgwick.get_q()
    def reset(self):
        self.madgwick.reset()
        self.last_ts_us = None


# ══════════════════════════════════════════════════════════════
# [B1][B2][B3][B4] BLE READER — thay thế SerialReader
#
# Kiến trúc:
#   - BleReader.start() → spawn thread riêng chạy asyncio event loop
#   - asyncio loop: scan BLE → connect → đăng ký notify → nhận data
#   - Data được parse và đẩy vào queue.Queue (thread-safe)
#   - Main thread (matplotlib) đọc từ queue như cũ
# ══════════════════════════════════════════════════════════════
class BLEReader:
    def __init__(self, data_queue: queue.Queue):
        self.dq         = data_queue
        self.ready      = threading.Event()
        self.error      = None
        self.dropped    = 0
        self.crc_errors = 0
        self._running   = False
        self._thread    = None
        self._loop      = None
        self._client    = None
        # Buffer tích lũy bytes BLE (vì BLE có thể gửi 1 dòng thành nhiều packet)
        self._buf       = ""

    def start(self):
        self._running = True
        self._thread  = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        # Chỉ set flag, KHÔNG gọi coroutine từ thread ngoài.
        # _ble_main tự thoát vòng lặp khi thấy _running=False.
        if self._thread:
            self._thread.join(timeout=3)

    def _run_loop(self):
        """Chạy asyncio event loop trong thread riêng."""
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._ble_main())
        finally:
            self._loop.close()

    async def _scan_device(self) -> str | None:
        """Scan BLE và trả về địa chỉ MAC của thiết bị có tên BLE_DEVICE_NAME."""
        print(f"[BLE] Đang scan thiết bị '{BLE_DEVICE_NAME}'...")
        try:
            device = await BleakScanner.find_device_by_name(
                BLE_DEVICE_NAME, timeout=10.0
            )
            if device:
                print(f"[BLE] Tìm thấy: {device.name} @ {device.address}")
                return device.address
            else:
                print(f"[BLE] Không tìm thấy '{BLE_DEVICE_NAME}' trong 10s")
                return None
        except BleakError as e:
            print(f"[BLE] Lỗi scan: {e}")
            return None

    def _notify_handler(self, sender, data: bytearray):
        """
        Callback nhận notify từ ESP32.
        Tích lũy vào buffer vì BLE có thể cắt dòng giữa chừng.
        """
        self._buf += data.decode("utf-8", "ignore")
        # Tách từng dòng hoàn chỉnh (kết thúc bằng \n)
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            line = line.strip()
            if not line:
                continue
            if line.startswith(("READY:", "HEADER:")):
                print(f"[ESP32] {line}")
                if line.startswith("READY:"):
                    self.ready.set()   # Báo hiệu Python đã sẵn sàng nhận data
                continue
            if line.startswith(("ERROR:", "WARN:")):
                print(f"[ESP32] {line}")
                continue

            # Parse và validate CRC
            parsed = validate_and_parse(line)
            if parsed is None:
                self.crc_errors += 1
                return

            # Đẩy vào queue
            if self.dq.full():
                self.dropped += 1
                try:
                    self.dq.get_nowait()
                except queue.Empty:
                    pass
            try:
                self.dq.put_nowait(parsed)
            except queue.Full:
                self.dropped += 1

    async def _ble_main(self):
        """Vòng lặp chính: scan → connect → nhận data → reconnect."""
        while self._running:
            address = await self._scan_device()
            if address is None:
                if not self.ready.is_set():
                    self.error = f"Không tìm thấy thiết bị BLE '{BLE_DEVICE_NAME}'. Kiểm tra ESP32 đã bật chưa."
                    self.ready.set()
                    return
                await asyncio.sleep(3)
                continue

            try:
                client = BleakClient(address)
                self._client = client
                await client.connect()
                print(f"[BLE] Đã kết nối tới {address}")

                mtu = client.mtu_size
                print(f"[BLE] MTU = {mtu} bytes")
                if mtu < 100:
                    print(f"[BLE] ⚠ MTU nhỏ ({mtu}), dữ liệu có thể bị phân mảnh")

                await client.start_notify(CHAR_UUID_TX, self._notify_handler)
                print("[BLE] Đã đăng ký notify, đang chờ data...", flush=True)

                # Set ready ngay sau khi notify đăng ký thành công
                # Không chờ READY: từ ESP32 — tránh bị block 20s nếu ESP32 gửi chậm
                if not self.ready.is_set():
                    self.ready.set()

                # Chờ cho đến khi stop() được gọi hoặc mất kết nối
                while self._running and client.is_connected:
                    await asyncio.sleep(0.1)

            except BleakError as e:
                print(f"[BLE] Lỗi kết nối: {e}")
                if not self.ready.is_set():
                    self.error = str(e)
                    self.ready.set()
                    return
            finally:
                # Dọn dẹp an toàn — bọc từng bước trong try riêng
                # vì WinRT có thể đã giải phóng handle trước
                try:
                    if self._client:
                        await self._client.stop_notify(CHAR_UUID_TX)
                except Exception:
                    pass
                try:
                    if self._client and self._client.is_connected:
                        await self._client.disconnect()
                except Exception:
                    pass
                self._client = None

            if self._running:
                print("[BLE] Thử reconnect sau 2s...")
                await asyncio.sleep(2)


# ══════════════════════════════════════════════════════════════
# CALIBRATION — giữ nguyên hoàn toàn
# ══════════════════════════════════════════════════════════════
def calibrate(p1: SensorPipeline, p2: SensorPipeline,
              dq: queue.Queue, calib_s: float):
    n = int(calib_s * SAMPLE_RATE_HZ)
    print(f"\n{'═'*55}")
    print(f"  CALIBRATION: YÊU CẦU BỆNH NHÂN GIỮ YÊN TRONG {calib_s}s")
    print(f"{'═'*55}")

    samples = []
    for i in range(n):
        while dq.empty():
            time.sleep(0.001)
        samples.append(dq.get())
        bar = int((i+1)/n * 40)
        print(f"\r  [{'█'*bar}{'░'*(40-bar)}] {i+1}/{n}", end="", flush=True)

    print()
    arr = np.array(samples)

    p1.gyro_bias = np.mean(arr[:, 4:7], axis=0)
    p2.gyro_bias = np.mean(arr[:, 10:13], axis=0)

    std1 = np.std(arr[:, 4:7], axis=0)
    std2 = np.std(arr[:, 10:13], axis=0)
    BIAS_STD_WARN = 0.005
    if np.any(std1 > BIAS_STD_WARN) or np.any(std2 > BIAS_STD_WARN):
        print(f"\n  ⚠ CẢNH BÁO: Sensor bị rung trong lúc calibrate.")
        print(f"    Std T13:  {np.round(std1, 4)} rad/s")
        print(f"    Std Head: {np.round(std2, 4)} rad/s")

    print(f"\n  Bias T13 : {np.round(p1.gyro_bias, 4)} rad/s")
    print(f"  Bias Head: {np.round(p2.gyro_bias, 4)} rad/s")

    print("  Warmup Madgwick filter...")
    p1.reset(); p2.reset()

    CONVERGE_TOL = 0.0005
    MAX_ROUNDS   = 15
    for rnd in range(MAX_ROUNDS):
        q1_prev = p1.get_q().copy()
        q2_prev = p2.get_q().copy()
        for v in samples:
            p1.process(v[4],v[5],v[6], v[1],v[2],v[3], v[0])
            p2.process(v[10],v[11],v[12], v[7],v[8],v[9], v[0])
        d1 = np.linalg.norm(p1.get_q() - q1_prev)
        d2 = np.linalg.norm(p2.get_q() - q2_prev)
        print(f"    Round {rnd+1:2d}: ΔQ = [{d1:.6f}, {d2:.6f}]", end="")
        if d1 < CONVERGE_TOL and d2 < CONVERGE_TOL:
            print(" ✓ HỘI TỤ"); break
        print()
    else:
        print(f"\n  ⚠ Chưa hội tụ sau {MAX_ROUNDS} vòng — tiếp tục với state hiện tại.")

    qr1 = p1.get_q()
    qr2 = p2.get_q()
    print(f"\n  Quaternion ref T13 : {np.round(qr1, 5)}")
    print(f"  Quaternion ref Head: {np.round(qr2, 5)}")
    print(f"{'═'*55}\n")
    return qr1, qr2


# ══════════════════════════════════════════════════════════════
# GRACEFUL SHUTDOWN — giữ nguyên
# ══════════════════════════════════════════════════════════════
_rows_ref     = []
_csv_path_ref = ""

def _emergency_save(sig, frame):
    print("\n\n[!] Nhận tín hiệu dừng — đang lưu dữ liệu...")
    _do_save()
    sys.exit(0)

def _do_save():
    if _rows_ref:
        df = pd.DataFrame(_rows_ref)
        df.to_csv(_csv_path_ref, index=False)
        print(f"[*] Đã lưu {len(df)} mẫu → {_csv_path_ref}")
        print(f"    Pitch: {df.rel_pitch_deg.max():.1f}° / {df.rel_pitch_deg.min():.1f}°")
        print(f"    Roll:  {df.rel_roll_deg.max():.1f}° / {df.rel_roll_deg.min():.1f}°")
    else:
        print("[!] Không có dữ liệu để lưu.")


# ══════════════════════════════════════════════════════════════
# MAIN — thay SerialReader → BLEReader, còn lại giữ nguyên
# ══════════════════════════════════════════════════════════════
def main():
    global _rows_ref, _csv_path_ref

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    sid      = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(OUTPUT_DIR, f"head_angle_{sid}.csv")
    _csv_path_ref = csv_path

    signal.signal(signal.SIGINT,  _emergency_save)
    signal.signal(signal.SIGTERM, _emergency_save)

    pipe_t13  = SensorPipeline(freq=SAMPLE_RATE_HZ)
    pipe_head = SensorPipeline(freq=SAMPLE_RATE_HZ)

    dq     = queue.Queue(maxsize=500)
    reader = BLEReader(dq)    # ← Chỗ duy nhất khác biệt so với v3
    reader.start()

    print("[*] Đang tìm ESP32 qua BLE...", flush=True)
    connected = reader.ready.wait(timeout=20)
    if not connected:
        print("[LỖI] Timeout 20s — không kết nối được BLE. Kiểm tra ESP32.", flush=True)
        reader.stop()
        return

    if reader.error:
        print(f"[LỖI] {reader.error}")
        reader.stop()
        return

    qr1, qr2 = calibrate(pipe_t13, pipe_head, dq, CALIB_SECONDS)

    rows = _rows_ref
    t0   = time.time()

    N   = PLOT_WINDOW_S * SAMPLE_RATE_HZ
    t_b = deque(maxlen=N)
    p_b = deque(maxlen=N)
    r_b = deque(maxlen=N)
    # Giá trị UI trước để LERP — chỉ dùng cho vẽ, CSV vẫn là raw
    ui_pitch = [0.0]   # list để closure có thể ghi vào
    ui_roll  = [0.0]

    # ── PLOT — giữ nguyên ────────────────────────────────────
    plt.style.use("dark_background")
    fig, (axP, axR) = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
    fig.patch.set_facecolor("#0d1117")
    for ax in (axP, axR):
        ax.set_facecolor("#161b22")

    fig.suptitle(f"GÓC CÚI ĐẦU LÂM SÀNG  ·  {sid}  [BLE]",
                 fontsize=12, fontweight="bold", color="#c9d1d9", y=0.98)

    def mk_axis(ax, ylo, yhi, rlo, rhi, ylabel, zone_color, line_color):
        ax.set_ylabel(ylabel, color="#8b949e", fontsize=9)
        ax.set_ylim(ylo, yhi)
        ax.axhline(0, color="#30363d", lw=1.0, ls="--", zorder=1)
        ax.axhspan(rlo, rhi, alpha=0.06, color=zone_color, zorder=0)
        ax.axhline(rhi, color=zone_color, lw=0.8, ls=":", alpha=0.7, zorder=1)
        ax.axhline(rlo, color=zone_color, lw=0.8, ls=":", alpha=0.7, zorder=1)
        ln, = ax.plot([], [], color=line_color, lw=1.6, zorder=2)
        ax.tick_params(colors="#8b949e", labelsize=8)
        ax.spines[:].set_color("#30363d")
        ax.grid(True, alpha=0.08, color="#8b949e")
        return ln

    lP = mk_axis(axP, -80, 80, CLINICAL_PITCH_MIN, CLINICAL_PITCH_MAX,
                 "Pitch °\n(+ Flexion)", "#3fb950", "#58a6ff")
    lR = mk_axis(axR, -60, 60, CLINICAL_ROLL_MIN,  CLINICAL_ROLL_MAX,
                 "Roll °\n(+ Phải)", "#d29922", "#ff7b72")
    axR.set_xlabel("Thời gian (s)", color="#8b949e", fontsize=9)

    status_text = fig.text(
        0.02, 0.01,
        "Pitch: --°  |  Roll: --°  |  Dropped: 0  |  CRC Err: 0  |  [BLE]",
        fontsize=9, color="#c9d1d9", fontfamily="monospace",
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#161b22",
                  edgecolor="#30363d", alpha=0.95)
    )

    fig.text(0.5, 0.01,
             "Nhấn  Z  để đặt lại góc 0° (Tare)  |  Nhấn  S  để lưu snapshot",
             fontsize=8, color="#8b949e", ha="center",
             bbox=dict(boxstyle="round,pad=0.3", facecolor="#161b22",
                       edgecolor="#30363d", alpha=0.8))

    norm_patch_p = mpatches.Patch(color="#3fb950", alpha=0.15, label=f"Normal ±{CLINICAL_PITCH_MAX}°")
    norm_patch_r = mpatches.Patch(color="#d29922", alpha=0.15, label=f"Normal ±{CLINICAL_ROLL_MAX}°")
    axP.legend(handles=[norm_patch_p], loc="upper right", fontsize=7,
               facecolor="#161b22", edgecolor="#30363d", labelcolor="#8b949e")
    axR.legend(handles=[norm_patch_r], loc="upper right", fontsize=7,
               facecolor="#161b22", edgecolor="#30363d", labelcolor="#8b949e")

    def on_key_press(event):
        nonlocal qr1, qr2
        if event.key.lower() == "z":
            qr1 = pipe_t13.get_q()
            qr2 = pipe_head.get_q()
            print("\n[Tare] Góc 0° đã được đặt lại.")
        elif event.key.lower() == "s" and rows:
            snap_path = os.path.join(OUTPUT_DIR, f"snapshot_{sid}_{int(time.time())}.csv")
            pd.DataFrame(rows).to_csv(snap_path, index=False)
            print(f"\n[Snapshot] Lưu {len(rows)} mẫu → {snap_path}")

    fig.canvas.mpl_connect("key_press_event", on_key_press)

    def update(_):
        done = 0
        while not dq.empty() and done < 20:   # Giảm từ 30 → 20 (50Hz thay 100Hz)
            v = dq.get(); done += 1

            ts_us = v[0]
            ax1, ay1, az1 = v[1], v[2], v[3]
            gx1, gy1, gz1 = v[4], v[5], v[6]
            ax2, ay2, az2 = v[7], v[8], v[9]
            gx2, gy2, gz2 = v[10], v[11], v[12]
            T1, T2        = v[13], v[14]

            q1 = pipe_t13.process(gx1, gy1, gz1, ax1, ay1, az1, ts_us)
            q2 = pipe_head.process(gx2, gy2, gz2, ax2, ay2, az2, ts_us)

            q1_adj = q_mul(q_inv(qr1), q1)
            q2_adj = q_mul(q_inv(qr2), q2)
            rp, rr = relative_pitch_roll(q1_adj, q2_adj)

            # Dùng timestamp từ ESP32 (µs) thay time.time()
            # → không bị jitter từ Windows scheduler, đơn vị nhất quán
            tn = ts_us * 1e-6   # chuyển µs → s
            # LERP smoothing CHỈ cho UI — CSV lưu rp/rr thô
            ui_pitch[0] = ui_pitch[0] + LERP_ALPHA * (rp - ui_pitch[0])
            ui_roll[0]  = ui_roll[0]  + LERP_ALPHA * (rr - ui_roll[0])
            t_b.append(tn); p_b.append(ui_pitch[0]); r_b.append(ui_roll[0])

            rows.append({
                "timestamp_s"   : round(tn, 4),
                "rel_pitch_deg" : round(rp, 3),
                "rel_roll_deg"  : round(rr, 3),
                "q1w": round(q1[0],5), "q1x": round(q1[1],5),
                "q1y": round(q1[2],5), "q1z": round(q1[3],5),
                "q2w": round(q2[0],5), "q2x": round(q2[1],5),
                "q2y": round(q2[2],5), "q2z": round(q2[3],5),
                "temp1_C"       : round(T1, 2),
                "temp2_C"       : round(T2, 2),
                "madgwick_beta1": round(pipe_t13.madgwick.beta, 4),
                "madgwick_beta2": round(pipe_head.madgwick.beta, 4),
            })

        if not t_b:
            return lP, lR

        ta = np.array(t_b); pa = np.array(p_b); ra = np.array(r_b)
        lP.set_data(ta, pa); lR.set_data(ta, ra)
        xm = max(0.0, ta[-1] - PLOT_WINDOW_S)
        axP.set_xlim(xm, xm + PLOT_WINDOW_S)
        axR.set_xlim(xm, xm + PLOT_WINDOW_S)

        cp = pa[-1]; cr = ra[-1]
        wp = " ⚠" if abs(cp) > abs(CLINICAL_PITCH_MAX) else ""
        wr = " ⚠" if abs(cr) > abs(CLINICAL_ROLL_MAX)  else ""

        status_text.set_text(
            f"Pitch: {cp:+6.1f}°{wp}   |   Roll: {cr:+6.1f}°{wr}"
            f"   |   Dropped: {reader.dropped}   |   CRC Err: {reader.crc_errors}"
            f"   |   [BLE]"
        )
        lP.set_color("#ff7b72" if abs(cp) > abs(CLINICAL_PITCH_MAX) else "#58a6ff")
        lR.set_color("#ff7b72" if abs(cr) > abs(CLINICAL_ROLL_MAX)  else "#e3b341")

        return lP, lR

    ani = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    print(f"[*] Đang đo qua BLE. Nhấn Z để Tare, S để Snapshot.")
    print(f"[*] Đóng cửa sổ hoặc Ctrl+C để lưu và thoát.")
    print(f"[*] CSV sẽ lưu tại: {csv_path}\n")

    try:
        plt.tight_layout(rect=[0, 0.04, 1, 0.97])
        plt.show()
    except KeyboardInterrupt:
        pass

    reader.stop()
    _do_save()


if __name__ == "__main__":
    main()