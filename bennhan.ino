#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_ST77xx.h>
#include <WiFi.h>
#include <HTTPClient.h>

// ==========================================
// CẤU HÌNH WIFI & SERVER
// ==========================================
const char* ssid     = "Bolero home 2";
const char* password = "1234512345";
const char* serverName = "http://192.168.12.130/api/add_data.php"; 

// ==========================================
// CẤU HÌNH PHẦN CỨNG
// ==========================================
#define TFT_CS   5
#define TFT_DC   2
#define TFT_RST  4
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

#define LORA_SS    15
#define LORA_RST   14
#define LORA_DIO0  27
#define LORA_FREQ  433E6
#define LORA_SF    10      // Giảm từ 12 -> 10
#define LORA_BW    250E3   // Tăng từ 125kHz -> 250kHz
#define LORA_CR    5
#define LORA_SW    0x12

// ==========================================
// BẢNG MÀU
// ==========================================
#define C_BG           0x0841
#define C_CARD         0x1082
#define C_PRIMARY      0x07FF
#define C_SUCCESS      0x07E0
#define C_WARNING      0xFD20
#define C_DANGER       0xF800
#define C_TEXT_PRIMARY 0xFFFF
#define C_TEXT_SECONDARY 0x8410
#define C_HEADER       0x4A69
#define C_DIVIDER      0x2945

// ==========================================
// STRUCT BINARY PACKET (18 bytes)
// ==========================================
struct __attribute__((packed)) LoRaPacket {
  uint16_t counter;      // 2 bytes
  int16_t temp;         // 2 bytes (x10)
  uint16_t humid;       // 2 bytes (x10)
  int32_t lat;          // 4 bytes (x1000000)
  int32_t lon;          // 4 bytes (x1000000)
  int16_t ax;           // 2 bytes
  uint8_t hr;           // 1 byte
  int8_t rssi;          // 1 byte (will be updated)
};

// ==========================================
// STRUCT DỮ LIỆU HIỂN THỊ
// ==========================================
struct SensorData {
  int packetCounter = 0;
  float temperature = NAN;
  float humidity = NAN;
  double latitude = NAN;
  double longitude = NAN;
  int16_t accelX = 0;
  int heartRate = 0;
  int rssi = -120;
  float snr = 0;
  unsigned long lastUpdate = 0;
  bool hasData = false;
};

SensorData data;
volatile bool httpBusy = false;

// ==========================================
// KHAI BÁO HÀM
// ==========================================
void setupWifi();
void sendToServer();
void receiveBinaryPacket(int packetSize);
void drawModernInterface();
void updateDisplayValues();
void drawCard(int x, int y, int w, int h, uint16_t color);
void drawIconTemp(int x, int y, uint16_t color);
void drawIconHumidity(int x, int y, uint16_t color);
void drawIconHeart(int x, int y, uint16_t color);
void drawIconSignal(int x, int y, int bars, uint16_t color);
void drawIconWiFi(int x, int y, bool connected, uint16_t color);
void tryReconnectWiFi();
void drawSplashScreen();
void animateStartup();

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== BINARY LORA RECEIVER v2.0 ===");

  // Khởi tạo TFT
  pinMode(TFT_CS, OUTPUT); 
  digitalWrite(TFT_CS, HIGH);
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  
  drawSplashScreen();
  animateStartup();

  // Kết nối WiFi
  setupWifi();

  // Khởi tạo LoRa
  pinMode(LORA_SS, OUTPUT); 
  digitalWrite(LORA_SS, HIGH);
  pinMode(LORA_RST, OUTPUT); 
  digitalWrite(LORA_RST, LOW);
  delay(10);
  digitalWrite(LORA_RST, HIGH); 
  delay(50);

  SPI.begin(18, 19, 23, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("[ERROR] LoRa init failed!");
    tft.fillScreen(C_DANGER);
    tft.setTextColor(C_TEXT_PRIMARY);
    tft.setCursor(20, 60);
    tft.setTextSize(1);
    tft.print("LoRa ERROR!");
    while (1);
  }

  // THÔNG SỐ PHẢI GIỐNG BÊN GỬI
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setSyncWord(LORA_SW);
  LoRa.receive();
  
  Serial.println("[OK] LoRa ONLINE");
  Serial.print("  SF: "); Serial.print(LORA_SF);
  Serial.print(", BW: "); Serial.print(LORA_BW / 1000);
  Serial.println(" kHz");

  delay(500);
  drawModernInterface();
}

// ==========================================
// LOOP
// ==========================================
unsigned long lastWiFiCheck = 0;
unsigned long lastUIUpdate = 0;

void loop() {
  // Kiểm tra WiFi định kỳ
  if (millis() - lastWiFiCheck > 5000) {
    lastWiFiCheck = millis();
    tryReconnectWiFi();
  }

  // Nhận dữ liệu LoRa BINARY
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    // Chỉ nhận packet đúng kích thước
    if (packetSize == sizeof(LoRaPacket)) {
      receiveBinaryPacket(packetSize);
      updateDisplayValues();
      lastUIUpdate = millis();
    } else {
      Serial.print("[WARN] Invalid packet size: ");
      Serial.println(packetSize);
    }
  }

  // Kiểm tra timeout
  if (data.hasData && (millis() - data.lastUpdate > 15000)) {
    drawCard(2, 22, 156, 20, C_DANGER);
    tft.setTextColor(C_TEXT_PRIMARY);
    tft.setTextSize(1);
    tft.setCursor(40, 28);
    tft.print("SIGNAL LOST");
  }

  // Cập nhật WiFi icon
  if (millis() - lastUIUpdate > 1000) {
    lastUIUpdate = millis();
    drawIconWiFi(140, 4, WiFi.status() == WL_CONNECTED, C_PRIMARY);
  }
}

// ==========================================
// HÀM NHẬN BINARY PACKET
// ==========================================
void receiveBinaryPacket(int packetSize) {
  LoRaPacket pkt;
  
  // Đọc binary data
  LoRa.readBytes((uint8_t*)&pkt, sizeof(pkt));
  
  // Lấy RSSI và SNR
  data.rssi = LoRa.packetRssi();
  data.snr = LoRa.packetSnr();
  
  // Giải mã dữ liệu
  data.packetCounter = pkt.counter;
  
  // Nhiệt độ: -9999 = không có dữ liệu
  if (pkt.temp != -9999) {
    data.temperature = pkt.temp / 10.0;
  } else {
    data.temperature = NAN;
  }
  
  // Độ ẩm: 0 = không có dữ liệu
  if (pkt.humid > 0) {
    data.humidity = pkt.humid / 10.0;
  } else {
    data.humidity = NAN;
  }
  
  // GPS: 0 = không có dữ liệu
  if (pkt.lat != 0 && pkt.lon != 0) {
    data.latitude = pkt.lat / 1000000.0;
    data.longitude = pkt.lon / 1000000.0;
  } else {
    data.latitude = NAN;
    data.longitude = NAN;
  }
  
  // Accelerometer
  data.accelX = pkt.ax;
  
  // Heart Rate: 0 = không có dữ liệu
  data.heartRate = (pkt.hr > 0) ? pkt.hr : 0;
  
  data.lastUpdate = millis();
  data.hasData = true;
  
  // Debug print
  Serial.println("\n=== BINARY PACKET RECEIVED ===");
  Serial.print("Size: "); Serial.print(packetSize); Serial.println(" bytes");
  Serial.print("Packet: "); Serial.println(data.packetCounter);
  Serial.print("Temp: "); Serial.print(data.temperature, 1); Serial.println(" C");
  Serial.print("Humid: "); Serial.print(data.humidity, 1); Serial.println(" %");
  Serial.print("GPS: ");
  if (!isnan(data.latitude)) {
    Serial.print(data.latitude, 6);
    Serial.print(", ");
    Serial.println(data.longitude, 6);
  } else {
    Serial.println("N/A");
  }
  Serial.print("AccelX: "); Serial.println(data.accelX);
  Serial.print("HR: "); Serial.print(data.heartRate); Serial.println(" BPM");
  Serial.print("RSSI: "); Serial.print(data.rssi); Serial.println(" dBm");
  Serial.print("SNR: "); Serial.print(data.snr); Serial.println(" dB");
  Serial.println("==============================");
  
  // Gửi lên server
  sendToServer();
  
  // Quay lại chế độ nhận
  LoRa.receive();
}

// ==========================================
// HÀM WIFI
// ==========================================
void setupWifi() {
  tft.fillRect(0, 100, 160, 20, C_BG);
  tft.setTextColor(C_TEXT_SECONDARY);
  tft.setTextSize(1);
  tft.setCursor(10, 105);
  tft.print("Connecting WiFi...");
  
  delay(10);
  Serial.print("Connecting to WiFi: ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);
  
  int retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 20) {
    delay(500);
    Serial.print(".");
    tft.fillCircle(80 + (retry % 3) * 10, 115, 2, C_PRIMARY);
    retry++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[OK] WiFi Connected.");
    Serial.print("IP: "); 
    Serial.println(WiFi.localIP());
    
    tft.fillRect(0, 100, 160, 20, C_BG);
    tft.setTextColor(C_SUCCESS);
    tft.setCursor(20, 105);
    tft.print("WiFi Connected!");
    delay(1000);
  } else {
    Serial.println("\n[ERROR] WiFi Failed.");
    tft.fillRect(0, 100, 160, 20, C_BG);
    tft.setTextColor(C_DANGER);
    tft.setCursor(20, 105);
    tft.print("WiFi Failed!");
    delay(1000);
  }
}

void tryReconnectWiFi() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Reconnecting...");
    WiFi.disconnect();
    WiFi.begin(ssid, password);
    
    int t = 0;
    while (WiFi.status() != WL_CONNECTED && t < 8) {
      delay(500);
      Serial.print(".");
      t++;
    }
    
    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\n[WiFi] Reconnected.");
    }
  }
}

// ==========================================
// HÀM GỬI DỮ LIỆU
// ==========================================
void sendToServer() {
  if (WiFi.status() != WL_CONNECTED || httpBusy) {
    return;
  }

  String sPacket = String(data.packetCounter);
  String sTemp = isnan(data.temperature) ? String("") : String(data.temperature, 1);
  String sHum  = isnan(data.humidity) ? String("") : String(data.humidity, 1);
  String sLat  = isnan(data.latitude) ? String("") : String(data.latitude, 6);
  String sLon  = isnan(data.longitude) ? String("") : String(data.longitude, 6);
  String sHR   = String(data.heartRate);
  String sAX   = String(data.accelX);
  String sRSSI = String(data.rssi);
  
  String postData = "packet_counter=" + sPacket
                  + "&temperature=" + sTemp
                  + "&humidity=" + sHum
                  + "&latitude=" + sLat
                  + "&longitude=" + sLon
                  + "&heartRate=" + sHR
                  + "&accelX=" + sAX
                  + "&rssi=" + sRSSI;

  HTTPClient http;
  httpBusy = true;
  
  if (http.begin(serverName)) {
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    int httpCode = http.POST(postData);
    
    if (httpCode > 0) {
      Serial.print("SERVER: ");
      Serial.println(httpCode);
    }
    http.end();
  }
  
  httpBusy = false;
}

// ==========================================
// HÀM VẼ GIAO DIỆN (GIỮ NGUYÊN)
// ==========================================
void drawSplashScreen() {
  tft.fillScreen(C_BG);
  tft.setTextSize(2);
  tft.setTextColor(C_PRIMARY);
  tft.setCursor(20, 40);
  tft.print("LoRa");
  tft.setTextSize(1);
  tft.setTextColor(C_TEXT_SECONDARY);
  tft.setCursor(25, 65);
  tft.print("Binary v2.0");
  tft.setCursor(35, 75);
  tft.print("18 bytes");
  tft.setCursor(50, 100);
  tft.print("Fast!");
}

void animateStartup() {
  for (int i = 0; i < 3; i++) {
    tft.fillCircle(60 + i * 15, 115, 3, C_PRIMARY);
    delay(200);
  }
  delay(500);
}

void drawModernInterface() {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 160, 18, C_HEADER);
  tft.drawFastHLine(0, 18, 160, C_PRIMARY);
  tft.setTextSize(1);
  tft.setTextColor(C_TEXT_PRIMARY);
  tft.setCursor(4, 5);
  tft.print("LoRa Binary RX");
  drawIconWiFi(140, 4, false, C_TEXT_SECONDARY);
  drawCard(2, 22, 156, 20, C_CARD);
  tft.setTextColor(C_TEXT_SECONDARY);
  tft.setCursor(8, 28);
  tft.print("Waiting signal...");
  drawCard(2, 46, 76, 38, C_CARD);
  drawIconTemp(8, 52, C_DANGER);
  tft.setCursor(8, 75);
  tft.print("TEMP");
  drawCard(82, 46, 76, 38, C_CARD);
  drawIconHumidity(88, 52, C_PRIMARY);
  tft.setCursor(88, 75);
  tft.print("HUMID");
  drawCard(2, 88, 76, 38, C_CARD);
  drawIconHeart(8, 94, C_DANGER);
  tft.setCursor(8, 117);
  tft.print("BPM");
  drawCard(82, 88, 76, 38, C_CARD);
  drawIconSignal(88, 96, 0, C_SUCCESS);
  tft.setCursor(88, 117);
  tft.print("RSSI");
}

void updateDisplayValues() {
  drawCard(2, 22, 156, 20, C_SUCCESS);
  tft.setTextColor(C_TEXT_PRIMARY);
  tft.setTextSize(1);
  tft.setCursor(8, 28);
  tft.print("PKT:");
  tft.print(data.packetCounter);
  tft.print(" AX:");
  tft.print(data.accelX);
  
  if (!isnan(data.temperature)) {
    uint16_t tempColor = (data.temperature > 38) ? C_DANGER : C_SUCCESS;
    tft.fillRect(26, 50, 48, 20, C_CARD);
    tft.setTextSize(2);
    tft.setTextColor(tempColor);
    tft.setCursor(28, 52);
    tft.print(data.temperature, 1);
    tft.setTextSize(1);
    tft.print("C");
  }
  
  if (!isnan(data.humidity)) {
    tft.fillRect(106, 50, 48, 20, C_CARD);
    tft.setTextSize(2);
    tft.setTextColor(C_PRIMARY);
    tft.setCursor(108, 52);
    tft.print((int)data.humidity);
    tft.setTextSize(1);
    tft.print("%");
  }
  
  if (data.heartRate > 0) {
    uint16_t hrColor = (data.heartRate > 100) ? C_WARNING : C_SUCCESS;
    tft.fillRect(26, 92, 48, 20, C_CARD);
    tft.setTextSize(2);
    tft.setTextColor(hrColor);
    tft.setCursor(28, 94);
    tft.print(data.heartRate);
  }
  
  int bars = 0;
  if (data.rssi > -60) bars = 4;
  else if (data.rssi > -85) bars = 3;
  else if (data.rssi > -100) bars = 2;
  else if (data.rssi > -115) bars = 1;
  
  tft.fillRect(88, 94, 66, 20, C_CARD);
  drawIconSignal(88, 96, bars, C_SUCCESS);
  tft.setTextSize(1);
  tft.setTextColor(C_TEXT_SECONDARY);
  tft.setCursor(110, 100);
  tft.print(data.rssi);
  tft.print("dBm");
}

// HÀM VẼ COMPONENTS (GIỮ NGUYÊN)
void drawCard(int x, int y, int w, int h, uint16_t color) {
  tft.fillRoundRect(x, y, w, h, 4, color);
  tft.drawRoundRect(x, y, w, h, 4, C_DIVIDER);
}

void drawIconTemp(int x, int y, uint16_t color) {
  tft.fillCircle(x + 4, y + 14, 4, color);
  tft.fillRect(x + 2, y, 5, 14, color);
  tft.drawRect(x + 1, y, 7, 14, color);
  tft.drawFastVLine(x + 4, y + 4, 8, C_BG);
}

void drawIconHumidity(int x, int y, uint16_t color) {
  tft.fillTriangle(x + 5, y, x, y + 10, x + 10, y + 10, color);
  tft.fillCircle(x + 5, y + 8, 4, color);
}

void drawIconHeart(int x, int y, uint16_t color) {
  tft.fillCircle(x + 3, y + 2, 3, color);
  tft.fillCircle(x + 7, y + 2, 3, color);
  tft.fillTriangle(x, y + 3, x + 10, y + 3, x + 5, y + 10, color);
}

void drawIconSignal(int x, int y, int bars, uint16_t color) {
  for (int i = 0; i < 4; i++) {
    uint16_t barColor = (i < bars) ? color : C_DIVIDER;
    int barHeight = (i + 1) * 3;
    tft.fillRect(x + (i * 5), y + 12 - barHeight, 3, barHeight, barColor);
  }
}

void drawIconWiFi(int x, int y, bool connected, uint16_t color) {
  uint16_t wifiColor = connected ? color : C_TEXT_SECONDARY;
  tft.drawCircle(x + 4, y + 8, 2, wifiColor);
  tft.drawCircle(x + 4, y + 8, 4, wifiColor);
  tft.drawCircle(x + 4, y + 8, 6, wifiColor);
  if (!connected) {
    tft.drawLine(x, y, x + 8, y + 8, C_DANGER);
  }
}