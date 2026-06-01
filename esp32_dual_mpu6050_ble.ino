/*
 * ═══════════════════════════════════════════════════════════════
 * esp32_dual_mpu6050_ble.ino
 * Đọc 2 MPU6050 qua I2C, stream dữ liệu qua BLE UART (Nordic UART Service)
 * Tối ưu cho ESP32-C3
 *
 * Thay đổi so với v3 (Serial):
 *   - Bỏ Serial.print/println cho data → thay bằng BLE notify
 *   - Thêm BLEDevice, BLEServer, BLECharacteristic
 *   - Giữ Serial cho debug (tắt bằng #define DEBUG 0 nếu cần)
 *   - Giảm tốc độ gửi xuống còn 50Hz nếu MTU nhỏ (xem NOTE bên dưới)
 *
 * NOTE về BLE throughput:
 *   BLE 4.x mặc định MTU = 23 bytes → payload tối đa 20 bytes/packet
 *   Một dòng CSV ~120 chars → phải dùng MTU lớn hơn hoặc tăng connection interval.
 *   ESP32 hỗ trợ MTU lên tới 517 bytes. Python side (bleak) sẽ negotiate tự động.
 *   Nếu kết nối không ổn định, giảm SAMPLE_RATE_HZ xuống 50.
 *
 * Library cần cài (Arduino Library Manager):
 *   - ESP32 BLE Arduino (có sẵn khi cài ESP32 board package)
 * ═══════════════════════════════════════════════════════════════
 */

#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>   // Descriptor cho notify/indicate

#define DEBUG 1   // 1 = in debug ra Serial, 0 = tắt

// ── Cấu hình chân I2C cho ESP32-C3 ───────────────────────────
#define I2C_SDA 4
#define I2C_SCL 5

// ── Địa chỉ I2C ──────────────────────────────────────────────
#define MPU_ADDR_T13   0x68
#define MPU_ADDR_HEAD  0x69

// ── Thanh ghi MPU6050 ─────────────────────────────────────────
#define REG_PWR_MGMT_1  0x6B
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_ACCEL_XOUT  0x3B
#define REG_TEMP_OUT    0x41
#define REG_GYRO_XOUT   0x43
#define REG_WHO_AM_I    0x75
#define REG_INT_STATUS  0x3A
#define REG_USER_CTRL   0x6A
#define REG_FIFO_EN     0x23

// ── Scale factors ─────────────────────────────────────────────
#define ACCEL_SCALE  (1.0f / 16384.0f)
#define GYRO_SCALE   (1.0f / 131.0f * 0.017453293f)   // rad/s

#define SAMPLE_RATE_HZ  50                             // Giảm xuống 50Hz cho BLE ổn định
#define SAMPLE_US       (1000000UL / SAMPLE_RATE_HZ)

// ── BLE Nordic UART Service (NUS) UUIDs ──────────────────────
// UUID chuẩn của Nordic UART Service — Python dùng UUID này để tìm thiết bị
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // ESP32 → Phone (notify)
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // Phone → ESP32 (write)

#define BLE_DEVICE_NAME "MPU6050_HEAD"   // Tên hiển thị khi scan BLE

// ── Struct ───────────────────────────────────────────────────
struct RawData {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  int16_t temp;
};

// ── BLE Objects ──────────────────────────────────────────────
BLEServer          *pServer         = nullptr;
BLECharacteristic  *pTxCharacteristic = nullptr;
bool                deviceConnected = false;
bool                oldConnected    = false;

// ── CRC8 (polynomial 0x07) ───────────────────────────────────
uint8_t crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++)
      crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : (crc << 1);
  }
  return crc;
}

// ── BLE Server Callbacks ──────────────────────────────────────
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pServer) override {
    deviceConnected = true;
    // Yêu cầu MTU lớn để chứa đủ 1 dòng CSV (~130 bytes)
    // Client (Python/bleak) sẽ negotiate, ESP32 chấp nhận tới 517
    #if DEBUG
      Serial.println("[BLE] Client đã kết nối");
    #endif
  }

  void onDisconnect(BLEServer *pServer) override {
    deviceConnected = false;
    #if DEBUG
      Serial.println("[BLE] Client đã ngắt kết nối");
    #endif
  }
};

// ── Callback nhận lệnh từ Python (RX) ────────────────────────
// Hiện tại chỉ log, có thể mở rộng sau (ví dụ: nhận lệnh "TARE")
class MyRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) override {
    #if DEBUG
      String val = pCharacteristic->getValue();   // Arduino String, không phải std::string
      if (val.length() > 0) {
        Serial.print("[BLE RX] Nhận: ");
        Serial.println(val);
      }
    #endif
  }
};

// ─────────────────────────────────────────────────────────────
bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// ─────────────────────────────────────────────────────────────
bool initMPU(uint8_t addr) {
  #if DEBUG
    Serial.print("  -> [DEBUG] Dang init MPU o dia chi 0x");
    Serial.println(addr, HEX);
  #endif

  if (!writeReg(addr, REG_PWR_MGMT_1, 0x80)) {
    #if DEBUG
      Serial.println("    [FAIL] Khong the gui lenh Reset");
    #endif
    return false;
  }
  delay(150);

  if (!writeReg(addr, REG_PWR_MGMT_1, 0x01)) {
    #if DEBUG
      Serial.println("    [FAIL] Khong the set Clock PLL");
    #endif
    return false;
  }
  delay(50);

  if (!writeReg(addr, REG_SMPLRT_DIV, 0x09)) return false;
  if (!writeReg(addr, REG_CONFIG,      0x04)) return false;
  if (!writeReg(addr, REG_GYRO_CFG,   0x00)) return false;
  if (!writeReg(addr, REG_ACCEL_CFG,  0x00)) return false;
  if (!writeReg(addr, REG_USER_CTRL,  0x00)) return false;
  if (!writeReg(addr, REG_FIFO_EN,    0x00)) return false;

  Wire.beginTransmission(addr);
  Wire.write(REG_WHO_AM_I);
  if (Wire.endTransmission() != 0) return false;

  Wire.requestFrom(addr, (uint8_t)1);
  if (!Wire.available()) return false;

  uint8_t whoami = Wire.read();
  #if DEBUG
    Serial.print("    [OK] WHO_AM_I = 0x");
    Serial.println(whoami, HEX);
  #endif

  return true;
}

// ─────────────────────────────────────────────────────────────
bool readMPU(uint8_t addr, RawData &d) {
  Wire.beginTransmission(addr);
  Wire.write(REG_ACCEL_XOUT);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t n = Wire.requestFrom(addr, (uint8_t)14);
  if (n < 14) return false;

  d.ax   = (int16_t)(Wire.read() << 8 | Wire.read());
  d.ay   = (int16_t)(Wire.read() << 8 | Wire.read());
  d.az   = (int16_t)(Wire.read() << 8 | Wire.read());
  d.temp = (int16_t)(Wire.read() << 8 | Wire.read());
  d.gx   = (int16_t)(Wire.read() << 8 | Wire.read());
  d.gy   = (int16_t)(Wire.read() << 8 | Wire.read());
  d.gz   = (int16_t)(Wire.read() << 8 | Wire.read());
  return true;
}

// ── Gửi 1 dòng data qua BLE notify ──────────────────────────
void sendDataBLE(uint32_t ts_us,
                 float ax1, float ay1, float az1, float gx1, float gy1, float gz1,
                 float ax2, float ay2, float az2, float gx2, float gy2, float gz2,
                 float t1,  float t2) {
  if (!deviceConnected) return;

  char buf[200];
  int len = snprintf(buf, sizeof(buf),
    "%lu,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.2f,%.2f",
    (unsigned long)ts_us,
    ax1, ay1, az1, gx1, gy1, gz1,
    ax2, ay2, az2, gx2, gy2, gz2,
    t1, t2);

  uint8_t crc = crc8((uint8_t*)buf, len);

  // Nối CRC vào cuối → thành dòng hoàn chỉnh
  char fullLine[220];
  int fullLen = snprintf(fullLine, sizeof(fullLine), "%s,%u\n", buf, crc);

  // BLE notify — nếu MTU đủ lớn (>= fullLen) thì gửi 1 lần
  // Nếu MTU nhỏ (20 bytes) thì cần chunk, nhưng bleak thường negotiate MTU lớn
  pTxCharacteristic->setValue((uint8_t*)fullLine, fullLen);
  pTxCharacteristic->notify();
}

// ── BLE init ─────────────────────────────────────────────────
void initBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  // Tăng MTU tối đa lên 517 bytes để chứa đủ payload CSV
  BLEDevice::setMTU(517);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  // TX Characteristic: ESP32 → Python (NOTIFY)
  pTxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_TX,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pTxCharacteristic->addDescriptor(new BLE2902());

  // RX Characteristic: Python → ESP32 (WRITE)
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_RX,
    BLECharacteristic::PROPERTY_WRITE
  );
  pRxCharacteristic->setCallbacks(new MyRxCallbacks());

  pService->start();

  // Bắt đầu quảng bá (advertising)
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);   // Giúp iOS kết nối nhanh hơn
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  #if DEBUG
    Serial.println("[BLE] Đang quảng bá, chờ kết nối...");
    Serial.print("[BLE] Tên thiết bị: ");
    Serial.println(BLE_DEVICE_NAME);
  #endif
}

// ─────────────────────────────────────────────────────────────
void setup() {
  #if DEBUG
    Serial.begin(115200);
    delay(1000);
    Serial.println("[BOOT] Khởi động ESP32 BLE MPU6050");
  #endif

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  delay(250);

  bool ok1 = initMPU(MPU_ADDR_T13);
  bool ok2 = initMPU(MPU_ADDR_HEAD);

  if (!ok1 || !ok2) {
    #if DEBUG
      Serial.print("[ERROR] Sensor init: ");
      Serial.print(ok1 ? "T13_OK" : "T13_FAIL");
      Serial.print(",");
      Serial.println(ok2 ? "HEAD_OK" : "HEAD_FAIL");
    #endif
    while (1) delay(1000);
  }

  #if DEBUG
    Serial.println("[SENSOR] Cả 2 MPU6050 OK");
  #endif

  initBLE();
}

// ─────────────────────────────────────────────────────────────
static uint8_t err_streak = 0;
#define MAX_ERR_STREAK 5

void loop() {
  // Xử lý trạng thái reconnect: sau khi client disconnect → restart advertising
  if (!deviceConnected && oldConnected) {
    delay(500);
    pServer->startAdvertising();
    #if DEBUG
      Serial.println("[BLE] Restart advertising...");
    #endif
    oldConnected = false;
  }
  if (deviceConnected && !oldConnected) {
    oldConnected = true;
    // Gửi READY message để Python biết ESP32 đã sẵn sàng
    const char *readyMsg = "READY:DUAL_MPU6050:50HZ:GYRO250:DLPF20:CRC8\n";
    pTxCharacteristic->setValue((uint8_t*)readyMsg, strlen(readyMsg));
    pTxCharacteristic->notify();
    delay(10);
    const char *headerMsg = "HEADER:t_us,ax1,ay1,az1,gx1,gy1,gz1,ax2,ay2,az2,gx2,gy2,gz2,temp1,temp2,crc8\n";
    pTxCharacteristic->setValue((uint8_t*)headerMsg, strlen(headerMsg));
    pTxCharacteristic->notify();
  }

  // Sampling loop
  static uint32_t lastUs = 0;
  uint32_t now = micros();
  if (now - lastUs < SAMPLE_US) return;
  lastUs = now;

  RawData d1, d2;
  bool ok1 = readMPU(MPU_ADDR_T13,  d1);
  bool ok2 = readMPU(MPU_ADDR_HEAD, d2);

  if (!ok1 || !ok2) {
    err_streak++;
    if (err_streak >= MAX_ERR_STREAK) {
      #if DEBUG
        Serial.println("[WARN] Sensor read fail, reinit...");
      #endif
      initMPU(MPU_ADDR_T13);
      initMPU(MPU_ADDR_HEAD);
      err_streak = 0;
    }
    return;
  }
  err_streak = 0;

  float ax1 = d1.ax * ACCEL_SCALE, ay1 = d1.ay * ACCEL_SCALE, az1 = d1.az * ACCEL_SCALE;
  float gx1 = d1.gx * GYRO_SCALE,  gy1 = d1.gy * GYRO_SCALE,  gz1 = d1.gz * GYRO_SCALE;
  float ax2 = d2.ax * ACCEL_SCALE, ay2 = d2.ay * ACCEL_SCALE, az2 = d2.az * ACCEL_SCALE;
  float gx2 = d2.gx * GYRO_SCALE,  gy2 = d2.gy * GYRO_SCALE,  gz2 = d2.gz * GYRO_SCALE;

  float temp1 = d1.temp / 340.0f + 36.53f;
  float temp2 = d2.temp / 340.0f + 36.53f;

  sendDataBLE(now,
              ax1, ay1, az1, gx1, gy1, gz1,
              ax2, ay2, az2, gx2, gy2, gz2,
              temp1, temp2);
}
