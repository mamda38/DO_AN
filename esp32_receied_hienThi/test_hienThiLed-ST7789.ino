#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <XPT2046_Touchscreen.h>
#include <esp_now.h>
#include <WiFi.h>

// ================= PIN DEFINITIONS (ESP32 Standard) =================
// Bạn hãy sửa lại các chân này nếu dùng board khác (như S3)
#define TFT_MOSI 23
#define TFT_SCLK 18
#define TFT_CS   5
#define TFT_DC   16
#define TFT_RST  17

// Touch Pins (XPT2046)
#define TOUCH_CS   33
#define TOUCH_IRQ  34
#define TOUCH_MOSI 23 // Dùng chung SPI với màn hình
#define TOUCH_MISO 19
#define TOUCH_CLK  18

// Screen Size
#define TFT_WIDTH  240
#define TFT_HEIGHT 320

// ================= DATA STRUCTURE =================
// PHẢI GIỐNG HỆT CODE SENDER (XIAO ESP32S3)
typedef struct __attribute__((packed)) {
  uint8_t device_id;      // 1 or 2
  uint8_t state;          // 0 = OFF, 1 = ON
  float confidence;       // Confidence score
  char label[32];         // Command label
  uint32_t timestamp;     // Timestamp
  uint8_t checksum;       // Checksum
} espnow_message_t;

espnow_message_t incomingMessage;
volatile bool newDataReceived = false;

// ================= OBJECTS =================
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);

// ================= STATE VARIABLES =================
bool dev1State = false;
bool dev2State = false;
String lastCommand = "Waiting...";
float lastConfidence = 0.0;

// Colors
#define COLOR_BG        ST77XX_BLACK
#define COLOR_CARD_BG   0x2124 // Dark Gray
#define COLOR_ON        ST77XX_GREEN
#define COLOR_OFF       ST77XX_RED
#define COLOR_TEXT      ST77XX_WHITE

// ================= FUNCTIONS =================

// Hàm vẽ một "Card" thiết bị
void drawDeviceCard(int x, int y, int w, int h, String name, bool state) {
  uint16_t statusColor = state ? COLOR_ON : COLOR_OFF;
  String statusText = state ? "ON" : "OFF";

  // Vẽ khung
  tft.fillRoundRect(x, y, w, h, 10, COLOR_CARD_BG);
  tft.drawRoundRect(x, y, w, h, 10, statusColor);

  // Vẽ tên thiết bị
  tft.setTextColor(COLOR_TEXT);
  tft.setTextSize(2);
  tft.setCursor(x + 15, y + 15);
  tft.print(name);

  // Vẽ trạng thái (Hình tròn màu)
  tft.fillCircle(x + w - 30, y + 22, 10, statusColor);

  // Vẽ chữ trạng thái to ở giữa
  tft.setTextSize(3);
  tft.setTextColor(statusColor);
  int textWidth = statusText.length() * 18; // Ước lượng độ rộng
  tft.setCursor(x + (w - textWidth)/2, y + 60);
  tft.print(statusText);
}

// Hàm vẽ thông tin Log (Lệnh vừa nhận)
void drawLogInfo() {
  tft.fillRect(0, 240, 240, 80, COLOR_BG); // Xóa vùng cũ
  
  tft.setTextSize(1);
  tft.setTextColor(0xAD55); // Light Grey
  tft.setCursor(10, 250);
  tft.print("Last Command:");
  
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(10, 265);
  tft.print(lastCommand);
  
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(10, 290);
  tft.print("Conf: ");
  tft.print(lastConfidence * 100, 1);
  tft.print("%");
}

// Hàm vẽ toàn bộ UI (dùng khi khởi động hoặc reset)
void drawFullUI() {
  tft.fillScreen(COLOR_BG);
  
  // Header
  tft.fillRect(0, 0, 240, 40, 0x0010); // Dark Blue Header
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(25, 12);
  tft.print("AI CONTROL HUB");
  
  // Device 1 Card
  drawDeviceCard(20, 60, 200, 100, "Device 1", dev1State);
  
  // Device 2 Card
  drawDeviceCard(20, 170, 200, 100, "Device 2", dev2State); // Y = 60 + 100 + 10 padding
  
  drawLogInfo();
}

// Hàm cập nhật chỉ phần thay đổi (tránh nháy màn hình)
void updateUI() {
  if (incomingMessage.device_id == 1) {
    drawDeviceCard(20, 60, 200, 100, "Device 1", dev1State);
  } else if (incomingMessage.device_id == 2) {
    drawDeviceCard(20, 170, 200, 100, "Device 2", dev2State);
  }
  drawLogInfo();
}

// Callback khi nhận dữ liệu ESP-NOW
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  if (len != sizeof(espnow_message_t)) {
    Serial.println("Error: Wrong data size");
    return;
  }
  
  memcpy(&incomingMessage, incomingData, sizeof(espnow_message_t));
  
  // Cập nhật biến trạng thái
  if (incomingMessage.device_id == 1) {
    dev1State = incomingMessage.state;
  } else if (incomingMessage.device_id == 2) {
    dev2State = incomingMessage.state;
  }
  
  lastCommand = String(incomingMessage.label);
  lastConfidence = incomingMessage.confidence;
  
  // Bật cờ để loop xử lý hiển thị
  newDataReceived = true;
  
  // Debug Serial
  Serial.printf("Recv: Dev %d -> %s (%s)\n", 
                incomingMessage.device_id, 
                incomingMessage.state ? "ON" : "OFF", 
                incomingMessage.label);
}

void setup() {
  Serial.begin(115200);
  
  // 1. Init Màn hình
  tft.init(240, 320); // Init ST7789 240x320
  tft.setRotation(0); // Portrait
  tft.fillScreen(ST77XX_BLACK);
  
  // 2. Init Touch (nếu cần dùng sau này)
  // XPT2046 cần SPI riêng hoặc chung nhưng phải đúng chân MISO
  SPI.begin(TFT_SCLK, TOUCH_MISO, TFT_MOSI, TFT_CS); 
  ts.begin();
  ts.setRotation(0); 

  // 3. Init WiFi & ESP-NOW
  WiFi.mode(WIFI_STA);
  Serial.print("Mac Address Receiver: ");
  Serial.println(WiFi.macAddress()); // <--- COPY ĐỊA CHỈ NÀY VÀO CODE SENDER
  
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    tft.setCursor(10, 100);
    tft.print("ESP-NOW Error!");
    return;
  }
  
  // Đăng ký hàm nhận
  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));

  // Vẽ UI ban đầu
  drawFullUI();
}

void loop() {
  // Kiểm tra nếu có dữ liệu mới thì cập nhật màn hình
  if (newDataReceived) {
    updateUI();
    newDataReceived = false;
  }
  
  // (Optional) Xử lý cảm ứng ở đây nếu muốn điều khiển ngược lại
  if (ts.touched()) {
    TS_Point p = ts.getPoint();
    // Serial.printf("Touch: %d, %d\n", p.x, p.y);
    // Có thể thêm tính năng chạm để reset hoặc toggle
  }
  
  delay(10); // Giảm tải CPU
}