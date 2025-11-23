#include <Servo.h>
#include <SoftwareSerial.h>

// 舵机对象
Servo panServo;
Servo tiltServo;

// 舵机引脚
#define PAN_SERVO_PIN 9
#define TILT_SERVO_PIN 10

// ESP32通信
#define ESP32_RX_PIN 2
#define ESP32_TX_PIN 3
SoftwareSerial ESP32Serial(ESP32_RX_PIN, ESP32_TX_PIN);

// 舵机参数
int panAngle = 90;
int tiltAngle = 90;
int servoSpeed = 2;  // 移动速度控制

// 状态指示LED
#define STATUS_LED_PIN 13

void setup() {
  Serial.begin(115200);
  ESP32Serial.begin(115200);
  
  Serial.println("=== Arduino Servo Controller ===");
  
  // 初始化舵机
  panServo.attach(PAN_SERVO_PIN);
  tiltServo.attach(TILT_SERVO_PIN);
  
  // 复位舵机到中心位置
  panServo.write(90);
  tiltServo.write(90);
  
  // 状态LED
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);
  
  delay(1000);
  Serial.println("✓ Servo controller ready");
  ESP32Serial.println("ARDUINO_READY");
}

void loop() {
  // 检查ESP32命令
  if (ESP32Serial.available()) {
    String command = ESP32Serial.readStringUntil('\n');
    command.trim();
    processCommand(command);
  }
  
  // 检查串口监视器命令
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    processCommand(command);
  }
  
  delay(10);
}

void processCommand(String command) {
  Serial.println("Received: " + command);
  
  if (command.startsWith("SERVO:")) {
    // 格式: SERVO:pan,tilt
    int commaIndex = command.indexOf(',');
    if (commaIndex > 0) {
      int newPan = command.substring(6, commaIndex).toInt();
      int newTilt = command.substring(commaIndex + 1).toInt();
      
      moveServos(newPan, newTilt);
      
      ESP32Serial.println("SERVO_OK:" + String(panAngle) + "," + String(tiltAngle));
      Serial.println("✓ Servo moved: Pan=" + String(panAngle) + "°, Tilt=" + String(tiltAngle) + "°");
    }
  }
  else if (command == "RESET_SERVOS") {
    moveServos(90, 90);
    ESP32Serial.println("RESET_OK");
    Serial.println("✓ Servos reset to center");
  }
  else if (command == "STATUS") {
    ESP32Serial.println("STATUS:PAN=" + String(panAngle) + ",TILT=" + String(tiltAngle));
    Serial.println("Current: Pan=" + String(panAngle) + "°, Tilt=" + String(tiltAngle) + "°");
  }
  else if (command.startsWith("SPEED:")) {
    servoSpeed = command.substring(6).toInt();
    servoSpeed = constrain(servoSpeed, 1, 10);
    Serial.println("✓ Speed set to: " + String(servoSpeed));
  }
  else {
    ESP32Serial.println("ERROR:UNKNOWN_COMMAND");
    Serial.println("❌ Unknown command: " + command);
  }
  
  // 指示LED闪烁
  digitalWrite(STATUS_LED_PIN, LOW);
  delay(50);
  digitalWrite(STATUS_LED_PIN, HIGH);
}

void moveServos(int targetPan, int targetTilt) {
  // 限制角度范围
  targetPan = constrain(targetPan, 30, 150);
  targetTilt = constrain(targetTilt, 60, 120);
  
  // 平滑移动
  while (panAngle != targetPan || tiltAngle != targetTilt) {
    // 水平舵机
    if (panAngle < targetPan) {
      panAngle = min(panAngle + servoSpeed, targetPan);
    } else if (panAngle > targetPan) {
      panAngle = max(panAngle - servoSpeed, targetPan);
    }
    
    // 垂直舵机
    if (tiltAngle < targetTilt) {
      tiltAngle = min(tiltAngle + servoSpeed, targetTilt);
    } else if (tiltAngle > targetTilt) {
      tiltAngle = max(tiltAngle - servoSpeed, targetTilt);
    }
    
    // 应用角度
    panServo.write(panAngle);
    tiltServo.write(tiltAngle);
    
    delay(20);  // 控制移动速度
  }
}
