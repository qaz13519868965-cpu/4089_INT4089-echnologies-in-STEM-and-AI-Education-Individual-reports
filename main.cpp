#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

// WiFi配置
const char* ssid = "K70";
const char* password = "1145141919";

// ESP32-CAM引脚配置
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23  
#define PCLK_GPIO_NUM     22

#define LED_BUILTIN        2
#define FLASH_LED          4

// 全局变量
WebServer server(80);
bool camera_ready = false;
bool wifi_connected = false;
unsigned long frame_count = 0;
unsigned long request_count = 0;
unsigned long system_start_time = 0;

bool initCamera() {
  Serial.println("🔧 初始化ESP32-CAM摄像头...");
  
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_LATEST;
  
  // YOLOv8优化配置
  if(psramFound()){
    config.frame_size = FRAMESIZE_VGA;      // 640x480
    config.jpeg_quality = 10;               // 高质量
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    Serial.println("📐 PSRAM配置: VGA(640x480)");
  } else {
    config.frame_size = FRAMESIZE_QVGA;     // 320x240
    config.jpeg_quality = 12;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    Serial.println("📐 DRAM配置: QVGA(320x240)");
  }
  
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("❌ 摄像头初始化失败: 0x%x\n", err);
    return false;
  }
  
  // 摄像头优化设置 - 支持180度旋转
  sensor_t * s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 1);        // 垂直翻转
    s->set_hmirror(s, 1);      // 水平镜像 (配合vflip实现180度旋转)
    s->set_brightness(s, 0);   // 标准亮度
    s->set_contrast(s, 0);     // 标准对比度
    s->set_saturation(s, 0);   // 标准饱和度
  }
  
  return true;
}

void connectWiFi() {
  Serial.println("🌐 连接WiFi...");
  
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(1000);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    wifi_connected = true;
    Serial.println("\n✅ WiFi连接成功!");
    Serial.printf("📍 IP地址: %s\n", WiFi.localIP().toString().c_str());
  }
}

void setupWebServer() {
  // 主页
  server.on("/", HTTP_GET, []() {
    String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
    html += "<title>ESP32-CAM Human Tracking</title>";
    html += "<style>body{font-family:Arial;text-align:center;padding:20px;background:#f0f8ff}";
    html += ".container{max-width:600px;margin:0 auto;background:white;padding:20px;border-radius:10px}";
    html += ".status{padding:15px;margin:10px;border-radius:8px;background:#e8f5e8}";
    html += "</style></head><body>";
    html += "<div class='container'>";
    html += "<h1>🎥 ESP32-CAM Human Tracking System</h1>";
    html += "<div class='status'>";
    html += "<h3>System Status</h3>";
    html += "<p>Camera: " + String(camera_ready ? "✅ Ready" : "❌ Error") + "</p>";
    html += "<p>IP Address: " + WiFi.localIP().toString() + "</p>";
    html += "<p>Requests: " + String(request_count) + "</p>";
    html += "<p>Frames: " + String(frame_count) + "</p>";
    html += "</div>";
    html += "<p><strong>Python use this IP:</strong> " + WiFi.localIP().toString() + "</p>";
    html += "<button onclick='window.open(\"/frame\")'>📷 Test Frame</button>";
    html += "</div></body></html>";
    
    server.send(200, "text/html", html);
  });
  
  // Python专用单帧端点
  server.on("/frame", HTTP_GET, []() {
    request_count++;
    
    if (!camera_ready) {
      server.send(503, "text/plain", "Camera not ready");
      return;
    }
    
    camera_fb_t * fb = esp_camera_fb_get();
    if (!fb) {
      server.send(500, "text/plain", "Capture failed");
      return;
    }
    
    // HTTP头设置
    server.sendHeader("Content-Type", "image/jpeg");
    server.sendHeader("Content-Length", String(fb->len));
    server.sendHeader("Cache-Control", "no-cache");
    server.sendHeader("Connection", "close");
    server.sendHeader("Access-Control-Allow-Origin", "*");
    
    // 发送图像
    server.send_P(200, "image/jpeg", (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    
    frame_count++;
  });
  
  // 30秒定时照片端点
  server.on("/photo", HTTP_GET, []() {
    if (!camera_ready) {
      server.send(503, "text/plain", "Camera not ready");
      return;
    }
    
    camera_fb_t * fb = esp_camera_fb_get();
    if (!fb) {
      server.send(500, "text/plain", "Photo capture failed");
      return;
    }
    
    server.sendHeader("Content-Type", "image/jpeg");
    server.sendHeader("Content-Disposition", "attachment; filename=timed_photo.jpg");
    server.send_P(200, "image/jpeg", (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    
    Serial.println("📸 Timed photo sent to Python");
  });
  
  // 状态API
  server.on("/status", HTTP_GET, []() {
    String status = "{";
    status += "\"camera_ready\":" + String(camera_ready ? "true" : "false") + ",";
    status += "\"wifi_connected\":" + String(wifi_connected ? "true" : "false") + ",";
    status += "\"requests\":" + String(request_count) + ",";
    status += "\"frames\":" + String(frame_count) + ",";
    status += "\"uptime\":" + String((millis() - system_start_time) / 1000) + ",";
    status += "\"ip\":\"" + WiFi.localIP().toString() + "\"";
    status += "}";
    
    server.sendHeader("Content-Type", "application/json");
    server.send(200, "application/json", status);
  });
}

void setup() {
  Serial.begin(115200);
  delay(3000);
  
  system_start_time = millis();
  
  Serial.println("\n" + String('=', 50));
  Serial.println("🎥 ESP32-CAM Human Tracking System");
  Serial.println("📡 For Python YOLOv8 + Arduino Servo");
  Serial.println(String('=', 50));
  
  // GPIO初始化
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(FLASH_LED, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  
  // 摄像头初始化
  camera_ready = initCamera();
  if (camera_ready) {
    digitalWrite(LED_BUILTIN, HIGH);
    Serial.println("✅ Camera system ready");
  }
  
  // WiFi连接
  connectWiFi();
  
  if (wifi_connected) {
    setupWebServer();
    server.begin();
    
    Serial.println(String('=', 50));
    Serial.println("🎉 ESP32-CAM system ready!");
    Serial.println("📍 Python use this IP: " + WiFi.localIP().toString());
    Serial.println("🔗 Frame endpoint: http://" + WiFi.localIP().toString() + "/frame");
    Serial.println("📸 Photo endpoint: http://" + WiFi.localIP().toString() + "/photo");
    Serial.println(String('=', 50));
  }
}

void loop() {
  if (wifi_connected) {
    server.handleClient();
  }
  
  // LED心跳
  static unsigned long lastHeartbeat = 0;
  if (millis() - lastHeartbeat > 2000) {
    if (camera_ready) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }
    lastHeartbeat = millis();
  }
  
  delay(10);
}
