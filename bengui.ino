#include <SPI.h>
#include <LoRa.h>
#include <TinyGPS++.h>
#include <SoftwareSerial.h>
#include <DHT.h>
#include <Wire.h>
#include <MPU6050.h>
#include <MAX30105.h>
#include <heartRate.h>

// ==========================================
// ĐỊNH NGHĨA CHÂN
// ==========================================
#define LORA_SS 10
#define LORA_RST 9
#define LORA_DIO0 2
#define GPS_RX 5
#define GPS_TX 6
#define DHT_PIN 7
#define DHT_TYPE DHT22

// ==========================================
// STRUCT DỮ LIỆU BINARY (17 bytes)
// ==========================================
struct __attribute__((packed)) LoRaPacket {
  uint16_t counter;      // 2 bytes: packet counter
  int16_t temp;         // 2 bytes: nhiệt độ x10 (25.5°C = 255)
  uint16_t humid;       // 2 bytes: độ ẩm x10 (60.2% = 602)
  int32_t lat;          // 4 bytes: vĩ độ x1000000
  int32_t lon;          // 4 bytes: kinh độ x1000000
  int16_t ax;           // 2 bytes: accel X
  uint8_t hr;           // 1 byte: heart rate
  int8_t rssi;          // 1 byte: RSSI placeholder (set 0)
  // TỔNG: 18 bytes
};

// ==========================================
// KHỞI TẠO ĐỐI TƯỢNG
// ==========================================
TinyGPSPlus gps;
SoftwareSerial gpsSerial(GPS_RX, GPS_TX);
DHT dht(DHT_PIN, DHT_TYPE);
MPU6050 mpu(0x68);
MAX30105 particleSensor;

// ==========================================
// BIẾN TRẠNG THÁI
// ==========================================
bool mpuAvailable = false;
bool maxAvailable = false;
byte mpuAddress = 0x68;

// MAX30102
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute;
int beatAvg;

// MPU6050 Filter
const int MPU_SAMPLES = 5;
int16_t axBuffer[MPU_SAMPLES] = {0};
int16_t ayBuffer[MPU_SAMPLES] = {0};
int16_t azBuffer[MPU_SAMPLES] = {0};
int16_t gxBuffer[MPU_SAMPLES] = {0};
int16_t gyBuffer[MPU_SAMPLES] = {0};
int16_t gzBuffer[MPU_SAMPLES] = {0};
int mpuIndex = 0;

// Gyro Offset
int16_t gxOffset = 0;
int16_t gyOffset = 0;
int16_t gzOffset = 0;
bool gyroCalibrated = false;

// Timing
unsigned long lastSend = 0;
const long sendInterval = 10000;  // 10 giây
int packetCounter = 0;

// ==========================================
// LƯU GIÁ TRỊ ĐÃ GỬI (CHO DELTA COMPRESSION)
// ==========================================
struct SensorCache {
  float lastTemp = NAN;
  float lastHum = NAN;
  int lastHR = 0;
  int16_t lastAx = 0;
} cache;

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(9600);
  gpsSerial.begin(9600);
  dht.begin();
  Wire.begin();
  delay(100);
  
  Serial.println(F("===================================="));
  Serial.println(F("  Binary LoRa Transmitter v2.0"));
  Serial.println(F("  Packet Size: 18 bytes"));
  Serial.println(F("===================================="));
  Serial.println();
  
  // Khởi tạo LoRa với thông số tối ưu
  Serial.print(F("[LoRa] "));
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(433E6)) {
    Serial.println(F("FAILED!"));
    while (1);
  }
  
  // THÔNG SỐ TỐI ƯU: Tăng tốc độ, giữ tầm xa hợp lý
  LoRa.setSpreadingFactor(10);      // Giảm từ 12 -> 10
  LoRa.setSignalBandwidth(250E3);   // Tăng từ 125kHz -> 250kHz
  LoRa.setCodingRate4(5);
  LoRa.setSyncWord(0x12);
  LoRa.setTxPower(20);
  
  Serial.println(F("OK"));
  Serial.println(F("  SF: 10, BW: 250kHz"));
  Serial.println(F("  Speed: ~1758 bps (6x faster)"));
  Serial.println();
  
  // Scan I2C
  scanI2C();
  
  // Khởi tạo MPU6050
  initMPU6050();
  
  // Khởi tạo MAX30102
  Serial.print(F("[MAX30102] "));
  if (particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    particleSensor.setup();
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeGreen(0);
    maxAvailable = true;
    Serial.println(F("OK"));
  } else {
    Serial.println(F("FAILED (Skip)"));
    maxAvailable = false;
  }
  
  Serial.println(F("[DHT22] OK"));
  Serial.println(F("[GPS] Waiting signal..."));
  Serial.println();
  
  // Calibrate Gyro
  if (mpuAvailable) {
    calibrateGyro();
  }
  
  delay(1000);
}

// ==========================================
// LOOP
// ==========================================
void loop() {
  // Đọc GPS liên tục
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }
  
  // Đọc MAX30102 liên tục
  if (maxAvailable) {
    long irValue = particleSensor.getIR();
    if (checkForBeat(irValue) == true) {
      long delta = millis() - lastBeat;
      lastBeat = millis();
      beatsPerMinute = 60 / (delta / 1000.0);
      
      if (beatsPerMinute < 255 && beatsPerMinute > 20) {
        rates[rateSpot++] = (byte)beatsPerMinute;
        rateSpot %= RATE_SIZE;
        
        beatAvg = 0;
        for (byte x = 0; x < RATE_SIZE; x++)
          beatAvg += rates[x];
        beatAvg /= RATE_SIZE;
      }
    }
  }
  
  // Gửi dữ liệu định kỳ
  if (millis() - lastSend > sendInterval) {
    readAndSendBinary();
    lastSend = millis();
  }
}

// ==========================================
// HÀM ĐỌC VÀ GỬI BINARY
// ==========================================
void readAndSendBinary() {
  Serial.println();
  Serial.println(F("===================================="));
  Serial.print(F("  PACKET #"));
  Serial.println(packetCounter);
  Serial.println(F("===================================="));
  
  // Đọc DHT22
  float temp = dht.readTemperature();
  float hum = dht.readHumidity();
  
  Serial.print(F("Temp: "));
  if (!isnan(temp)) {
    Serial.print(temp, 1);
    Serial.print(F(" C"));
  } else {
    Serial.print(F("N/A"));
  }
  
  Serial.print(F("  Humid: "));
  if (!isnan(hum)) {
    Serial.print(hum, 1);
    Serial.println(F(" %"));
  } else {
    Serial.println(F("N/A"));
  }
  
  // Đọc GPS
  Serial.print(F("GPS: "));
  if (gps.location.isValid()) {
    Serial.print(gps.location.lat(), 6);
    Serial.print(F(", "));
    Serial.print(gps.location.lng(), 6);
    Serial.print(F(" (Sat: "));
    Serial.print(gps.satellites.value());
    Serial.println(F(")"));
  } else {
    Serial.print(F("Waiting (Sat: "));
    Serial.print(gps.satellites.value());
    Serial.println(F(")"));
  }
  
  // Đọc MPU6050
  int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  if (mpuAvailable) {
    int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;
    mpu.getMotion6(&rawAx, &rawAy, &rawAz, &rawGx, &rawGy, &rawGz);
    
    // Moving average filter
    axBuffer[mpuIndex] = rawAx;
    ayBuffer[mpuIndex] = rawAy;
    azBuffer[mpuIndex] = rawAz;
    gxBuffer[mpuIndex] = rawGx - gxOffset;
    gyBuffer[mpuIndex] = rawGy - gyOffset;
    gzBuffer[mpuIndex] = rawGz - gzOffset;
    mpuIndex = (mpuIndex + 1) % MPU_SAMPLES;
    
    // Tính trung bình
    long axSum = 0, aySum = 0, azSum = 0;
    for (int i = 0; i < MPU_SAMPLES; i++) {
      axSum += axBuffer[i];
      aySum += ayBuffer[i];
      azSum += azBuffer[i];
    }
    ax = axSum / MPU_SAMPLES;
    ay = aySum / MPU_SAMPLES;
    az = azSum / MPU_SAMPLES;
    
    Serial.print(F("Accel X: "));
    Serial.print(ax);
    Serial.print(F("  Y: "));
    Serial.print(ay);
    Serial.print(F("  Z: "));
    Serial.println(az);
  }
  
  // Đọc MAX30102
  long irValue = 0;
  if (maxAvailable) {
    irValue = particleSensor.getIR();
    Serial.print(F("Heart Rate: "));
    if (irValue > 50000 && beatAvg > 0) {
      Serial.print(beatAvg);
      Serial.println(F(" BPM"));
    } else {
      Serial.println(F("N/A (No finger)"));
    }
  }
  
  // Kiểm tra có thay đổi đáng kể không
  bool hasChange = checkSignificantChange(temp, hum, beatAvg, ax);
  
  if (hasChange || (packetCounter % 6 == 0)) {
    // Gửi binary packet
    sendBinaryPacket(temp, hum, ax, beatAvg);
    
    // Cập nhật cache
    cache.lastTemp = temp;
    cache.lastHum = hum;
    cache.lastHR = beatAvg;
    cache.lastAx = ax;
  } else {
    Serial.println(F("No significant change -> SKIP"));
  }
  
  Serial.println(F("===================================="));
  Serial.println();
}

// ==========================================
// KIỂM TRA THAY ĐỔI ĐÁNG KỂ
// ==========================================
bool checkSignificantChange(float temp, float hum, int hr, int16_t ax) {
  // Gói đầu tiên luôn gửi
  if (packetCounter == 0) return true;
  
  // Kiểm tra nhiệt độ thay đổi > 0.5°C
  if (!isnan(temp) && !isnan(cache.lastTemp)) {
    if (abs(temp - cache.lastTemp) > 0.5) return true;
  }
  
  // Kiểm tra độ ẩm thay đổi > 2%
  if (!isnan(hum) && !isnan(cache.lastHum)) {
    if (abs(hum - cache.lastHum) > 2.0) return true;
  }
  
  // Kiểm tra nhịp tim thay đổi > 5 BPM
  if (hr > 0 && cache.lastHR > 0) {
    if (abs(hr - cache.lastHR) > 5) return true;
  }
  
  // Kiểm tra gia tốc thay đổi > 500
  if (abs(ax - cache.lastAx) > 500) return true;
  
  return false;
}

// ==========================================
// GỬI BINARY PACKET
// ==========================================
void sendBinaryPacket(float temp, float hum, int16_t ax, int hr) {
  LoRaPacket pkt;
  
  // Điền dữ liệu
  pkt.counter = packetCounter;
  pkt.temp = isnan(temp) ? -9999 : (int16_t)(temp * 10);
  pkt.humid = isnan(hum) ? 0 : (uint16_t)(hum * 10);
  
  if (gps.location.isValid()) {
    pkt.lat = (int32_t)(gps.location.lat() * 1000000);
    pkt.lon = (int32_t)(gps.location.lng() * 1000000);
  } else {
    pkt.lat = 0;
    pkt.lon = 0;
  }
  
  pkt.ax = ax;
  pkt.hr = (hr > 0 && hr < 255) ? (uint8_t)hr : 0;
  pkt.rssi = 0;  // Placeholder
  
  // Gửi binary
  LoRa.beginPacket();
  LoRa.write((uint8_t*)&pkt, sizeof(pkt));
  LoRa.endPacket();
  
  Serial.print(F(">>> SENT BINARY: "));
  Serial.print(sizeof(pkt));
  Serial.println(F(" bytes"));
  
  // Debug info
  Serial.print(F("  Data: P="));
  Serial.print(pkt.counter);
  Serial.print(F(" T="));
  Serial.print(pkt.temp / 10.0);
  Serial.print(F(" H="));
  Serial.print(pkt.humid / 10.0);
  Serial.print(F(" AX="));
  Serial.print(pkt.ax);
  Serial.print(F(" HR="));
  Serial.println(pkt.hr);
  
  packetCounter++;
}

// ==========================================
// HÀM SCAN I2C
// ==========================================
void scanI2C() {
  Serial.println(F("[I2C Scan]"));
  byte devices = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  0x"));
      if (addr < 16) Serial.print(F("0"));
      Serial.print(addr, HEX);
      if (addr == 0x68) Serial.print(F(" (MPU6050)"));
      if (addr == 0x57) Serial.print(F(" (MAX30102)"));
      Serial.println();
      devices++;
    }
  }
  if (devices == 0) Serial.println(F("  No devices found"));
  Serial.println();
}

// ==========================================
// HÀM KHỞI TẠO MPU6050
// ==========================================
void initMPU6050() {
  Serial.print(F("[MPU6050] "));
  
  Wire.beginTransmission(0x68);
  byte error = Wire.endTransmission();
  
  if (error == 0) {
    // Wake up MPU6050
    Wire.beginTransmission(0x68);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();
    delay(50);
    
    mpu.initialize();
    delay(100);
    mpu.setSleepEnabled(false);
    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
    
    mpuAvailable = true;
    Serial.println(F("OK"));
  } else {
    Serial.println(F("FAILED"));
  }
}

// ==========================================
// HÀM CALIBRATE GYRO
// ==========================================
void calibrateGyro() {
  Serial.println(F("[Gyro Calibration]"));
  Serial.println(F("  Keep sensor STILL for 3s..."));
  
  const int samples = 500;
  long gxSum = 0, gySum = 0, gzSum = 0;
  
  delay(1000);
  
  for (int i = 0; i < samples; i++) {
    int16_t gx, gy, gz;
    mpu.getRotation(&gx, &gy, &gz);
    gxSum += gx;
    gySum += gy;
    gzSum += gz;
    delay(5);
  }
  
  gxOffset = gxSum / samples;
  gyOffset = gySum / samples;
  gzOffset = gzSum / samples;
  gyroCalibrated = true;
  
  Serial.print(F("  Offset: GX="));
  Serial.print(gxOffset);
  Serial.print(F(" GY="));
  Serial.print(gyOffset);
  Serial.print(F(" GZ="));
  Serial.println(gzOffset);
  Serial.println();
}