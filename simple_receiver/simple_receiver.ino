#include <WiFi.h>
#include <esp_now.h>
#include <ESP32Servo.h>

const uint8_t trustedTransmitter[] = {0x58, 0xE6, 0xC5, 0x14, 0xE1, 0x40};
const uint8_t receiverMac[] = {0xD0, 0xEF, 0x76, 0x47, 0xD6, 0x34};

// Center calibration values tuned from the millivolt joystick data
const uint32_t CENTER_X = 1580;
const uint32_t CENTER_Y = 1760;
const uint32_t DEADZONE = 200;

enum AdKeyEventType : uint8_t {
  ADKEY_NONE = 0,
  ADKEY_SINGLE_CLICK,
  ADKEY_DOUBLE_CLICK,
  ADKEY_LONG_PRESS
};

// Joystick, IMU, and button-event data structure for ESP-NOW
typedef struct {
  // Joystick
  uint32_t xVal;
  uint32_t yVal;
  bool buttonPressed;
  // MPU6050 IMU (accelerometer and gyroscope)
  int16_t accelX, accelY, accelZ;
  int16_t gyroX, gyroY, gyroZ;
  // AdKey event data
  uint8_t adkeyButton;
  uint8_t adkeyEventType;
  // Receiver target MAC
  uint8_t targetMac[6];
} ControlData;

const char* adkeyEventName(uint8_t type) {
  switch (type) {
    case ADKEY_SINGLE_CLICK: return "single-click";
    case ADKEY_DOUBLE_CLICK: return "double-click";
    case ADKEY_LONG_PRESS: return "long-press";
    default: return "none";
  }
}

struct AdKeyState {
  uint8_t button;
  uint8_t eventType;
};

AdKeyState previousAdKey = {0xFF, ADKEY_NONE};

void onDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
  if (info == nullptr || data == nullptr) {
    return;
  }

  if (memcmp(info->src_addr, trustedTransmitter, 6) != 0) {
    Serial.println("Warning: Unauthorized transmitter blocked!");
    return;
  }

  if (len == sizeof(ControlData)) {
    ControlData controlData;
    memcpy(&controlData, data, sizeof(ControlData));

    if (memcmp(controlData.targetMac, receiverMac, 6) != 0) {
      return;
    }

    String direction = "Center";

    if (controlData.xVal < CENTER_X - DEADZONE && controlData.yVal < CENTER_Y - DEADZONE) {
      direction = "Up-Left";
    } else if (controlData.xVal < CENTER_X - DEADZONE && controlData.yVal > CENTER_Y + DEADZONE) {
      direction = "Down-Left";
    } else if (controlData.xVal > CENTER_X + DEADZONE && controlData.yVal < CENTER_Y - DEADZONE) {
      direction = "Up-Right";
    } else if (controlData.xVal > CENTER_X + DEADZONE && controlData.yVal > CENTER_Y + DEADZONE) {
      direction = "Down-Right";
    } else if (controlData.xVal < CENTER_X - DEADZONE) {
      direction = "Left";
    } else if (controlData.xVal > CENTER_X + DEADZONE) {
      direction = "Right";
    } else if (controlData.yVal < CENTER_Y - DEADZONE) {
      direction = "Up";
    } else if (controlData.yVal > CENTER_Y + DEADZONE) {
      direction = "Down";
    }

    Serial.print("Joystick - X: ");
    Serial.print(controlData.xVal);
    Serial.print("  Y: ");
    Serial.print(controlData.yVal);
    Serial.print(" | Direction: ");
    Serial.print(direction); 
    Serial.print("  | Joy Button: ");
    Serial.print(controlData.buttonPressed ? "PRESSED" : "released");

    Serial.print("  Accel: ");
    Serial.print((float)controlData.accelX / 100.0, 2);
    Serial.print(", ");
    Serial.print((float)controlData.accelY / 100.0, 2);
    Serial.print(", ");
    Serial.print((float)controlData.accelZ / 100.0, 2);

    Serial.print("  AdKey: current=");
    if (controlData.adkeyEventType == ADKEY_NONE) {
      Serial.print("none");
    } else {
      Serial.print("button ");
      Serial.print(controlData.adkeyButton);
      Serial.print(" ");
      Serial.print(adkeyEventName(controlData.adkeyEventType));
    }

    Serial.print(" | previous=");
    if (previousAdKey.eventType == ADKEY_NONE) {
      Serial.print("none");
    } else {
      Serial.print("button ");
      Serial.print(previousAdKey.button);
      Serial.print(" ");
      Serial.print(adkeyEventName(previousAdKey.eventType));
    }

    Serial.println();

    if (controlData.adkeyEventType != ADKEY_NONE) {
      previousAdKey.button = controlData.adkeyButton;
      previousAdKey.eventType = controlData.adkeyEventType;
    }
  } else {
    Serial.print("Unexpected packet size: ");
    Serial.println(len);
  }
}

void setup() {
  Serial.begin(115200);

  // Wait up to 2 seconds for Serial Monitor to open, then proceed anyway
  uint32_t startTime = millis();
  while (!Serial && (millis() - startTime < 2000)) {
    delay(10);
  }

  WiFi.mode(WIFI_STA);

  Serial.println("Starting ESP-NOW receiver...");

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    return;
  }

  // Register callback using new signature
  esp_now_register_recv_cb(onDataRecv);

  Serial.println("Receiver ready - awaiting joystick and IMU data...");
}

void loop() {
  // Nothing needed here
}