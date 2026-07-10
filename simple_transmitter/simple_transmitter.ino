#include <WiFi.h>
#include <esp_now.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

const int pinVRx = A0;   // Joystick VRx
const int pinVRy = A1;   // Joystick VRy
const int pinSW  = D3;   // Joystick button
const int ADPIN = A2;    // AdKey input pin

// Receiver MAC addresses. Add one row per receiver as you get them.
const uint8_t receiverAddresses[][6] = {
  {0xD0, 0xEF, 0x76, 0x47, 0xD6, 0x34},  // Replace with receiver 1 MAC
  {0x11, 0x22, 0x33, 0x44, 0x55, 0x66},  // Add receiver 2 here later
};
const uint8_t receiverCount = sizeof(receiverAddresses) / sizeof(receiverAddresses[0]);
const uint8_t* activeTargetMac = receiverAddresses[0];
uint8_t activeReceiverIndex = 0;
bool awaitingReceiverSelection = false;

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

class AdKeyReader {
public:
  enum EventType {
    NONE,
    SINGLE_CLICK,
    DOUBLE_CLICK,
    LONG_PRESS
  };

  struct Event {
    EventType type;
    int8_t key;
  };

  AdKeyReader(uint8_t pin)
    : _pin(pin), _rawKey(-1), _stableKey(-1), _activeKey(-1),
      _rawKeyChangedAt(0), _pressStartedAt(0), _lastReleaseAt(0),
      _pendingClickKey(-1), _holdReported(false), _eventPending(false) {}

  void begin() {
    analogReadResolution(12);
  }

  void update() {
    uint32_t now = millis();
    int8_t rawKey = readRawKey();

    if (rawKey != _rawKey) {
      _rawKey = rawKey;
      _rawKeyChangedAt = now;
    } else if (_stableKey != rawKey && now - _rawKeyChangedAt >= DEBOUNCE_MS) {
      _stableKey = rawKey;
      handleStableKeyChange(_stableKey, now);
    }

    if (_activeKey >= 0 && !_holdReported && now - _pressStartedAt >= LONG_PRESS_MS) {
      queueEvent(LONG_PRESS, _activeKey);
      _holdReported = true;
    }

    if (_pendingClickKey >= 0 && _activeKey == -1 && now - _lastReleaseAt >= DOUBLE_CLICK_MS) {
      queueEvent(SINGLE_CLICK, _pendingClickKey);
      _pendingClickKey = -1;
    }
  }

  bool available() const {
    return _eventPending;
  }

  Event readEvent() {
    _eventPending = false;
    return _pendingEvent;
  }

private:
  static constexpr int NO_PRESS_THRESHOLD = 3050;
  static constexpr int ADC_THRESHOLDS[10] = {
    200,   // button 0
    520,   // button 1
    820,   // button 2
    1020,  // button 3
    1450,  // button 4
    1800,  // button 5
    2050,  // button 6
    2500,  // button 7
    2800,  // button 8
    3050   // button 9
  };
  static constexpr uint32_t DEBOUNCE_MS = 30;
  static constexpr uint32_t DOUBLE_CLICK_MS = 500;
  static constexpr uint32_t LONG_PRESS_MS = 800;

  uint8_t _pin;
  uint32_t _adcValue;
  int8_t _rawKey;
  int8_t _stableKey;
  int8_t _activeKey;
  uint32_t _rawKeyChangedAt;
  uint32_t _pressStartedAt;
  uint32_t _lastReleaseAt;
  int8_t _pendingClickKey;
  bool _holdReported;
  bool _eventPending;
  Event _pendingEvent;

  int8_t readRawKey() {
    _adcValue = analogRead(_pin);
    if (_adcValue > NO_PRESS_THRESHOLD) {
      return -1;
    }
    for (uint8_t i = 0; i < 10; i++) {
      if (_adcValue <= ADC_THRESHOLDS[i]) {
        return i;
      }
    }
    return -1;
  }

  void handleStableKeyChange(int8_t key, uint32_t now) {
    if (_activeKey == -1 && key >= 0) {
      _activeKey = key;
      _pressStartedAt = now;
      _holdReported = false;
    } else if (_activeKey >= 0 && key == -1) {
      uint32_t duration = now - _pressStartedAt;
      if (!_holdReported) {
        if (duration >= LONG_PRESS_MS) {
          queueEvent(LONG_PRESS, _activeKey);
        } else {
          if (_pendingClickKey >= 0) {
            if (_pendingClickKey == _activeKey && now - _lastReleaseAt <= DOUBLE_CLICK_MS) {
              queueEvent(DOUBLE_CLICK, _activeKey);
              _pendingClickKey = -1;
            } else {
              queueEvent(SINGLE_CLICK, _pendingClickKey);
              _pendingClickKey = -1;
              _pendingClickKey = _activeKey;
              _lastReleaseAt = now;
            }
          } else {
            _pendingClickKey = _activeKey;
            _lastReleaseAt = now;
          }
        }
      }
      _activeKey = -1;
    } else if (_activeKey >= 0 && key >= 0 && key != _activeKey) {
      if (_pendingClickKey >= 0 && now - _lastReleaseAt < DOUBLE_CLICK_MS) {
        queueEvent(SINGLE_CLICK, _pendingClickKey);
        _pendingClickKey = -1;
      }
      _activeKey = key;
      _pressStartedAt = now;
      _holdReported = false;
    }
  }

  void queueEvent(EventType type, int8_t key) {
    if (!_eventPending) {
      _pendingEvent.type = type;
      _pendingEvent.key = key;
      _eventPending = true;
    }
  }
};

AdKeyReader adkey(ADPIN);
AdKeyReader::Event previousEvent = {AdKeyReader::NONE, -1};

void setActiveReceiver(uint8_t receiverNumber) {
  if (receiverNumber < 1 || receiverNumber > receiverCount) {
    return;
  }

  activeReceiverIndex = receiverNumber - 1;
  activeTargetMac = receiverAddresses[activeReceiverIndex];
  Serial.print("Switched to receiver ");
  Serial.println(activeReceiverIndex + 1);
}

const char* eventName(AdKeyReader::EventType type) {
  switch (type) {
    case AdKeyReader::SINGLE_CLICK: return "single-click";
    case AdKeyReader::DOUBLE_CLICK: return "double-click";
    case AdKeyReader::LONG_PRESS: return "long-press";
    default: return "none";
  }
}

Adafruit_MPU6050 mpu;

// New-style callback for ESP32 Arduino Core 3.x
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.print("Last Packet Send Status: ");
  if (status == ESP_NOW_SEND_SUCCESS) {
    Serial.println("Success");
  } else {
    Serial.println("Fail");
  }
}

void addReceiverPeers() {
  for (uint8_t i = 0; i < receiverCount; i++) {
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, receiverAddresses[i], 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.print("Failed to add peer ");
      Serial.println(i);
      return;
    }
  }
}

void handleAdKeyEvents(AdKeyReader::Event &latestEvent) {
  latestEvent = {AdKeyReader::NONE, -1};

  adkey.update();
  if (adkey.available()) {
    latestEvent = adkey.readEvent();
  }

  if (latestEvent.type == AdKeyReader::LONG_PRESS) {
    if (latestEvent.key == 0) {
      awaitingReceiverSelection = true;
      Serial.println("Receiver selection pending...");
    } else if (awaitingReceiverSelection) {
      setActiveReceiver(static_cast<uint8_t>(latestEvent.key));
      awaitingReceiverSelection = false;
    }
  } else if (latestEvent.type != AdKeyReader::NONE) {
    awaitingReceiverSelection = false;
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

  Serial.println("Starting ESP-NOW transmitter...");

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    return;
  }

  // Register send callback
  esp_now_register_send_cb(OnDataSent);

  // Register all receiver peers
  addReceiverPeers();

  Serial.println("Transmitter ready.");

  // Buttons use internal pull-up
  pinMode(pinSW, INPUT_PULLUP);
  adkey.begin();

  // Initialize MPU6050
  Wire.begin(22, 23); 
  if (!mpu.begin()) {
    Serial.println("MPU6050 not found!");
    while (1) delay(100);
  }
  Serial.println("MPU6050 initialized.");
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  Serial.println("Joystick and IMU test starting...");
}

void loop() {
  AdKeyReader::Event latestEvent = {AdKeyReader::NONE, -1};
  handleAdKeyEvents(latestEvent);

  // Read joystick values
  ControlData controlData;
  controlData.xVal = analogReadMilliVolts(pinVRx);
  controlData.yVal = analogReadMilliVolts(pinVRy);
  controlData.buttonPressed = (digitalRead(pinSW) == LOW);
  
  // Read MPU6050 sensor data
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  
  // Convert to int16_t (scale by 100 to preserve some precision)
  controlData.accelX = (int16_t)(a.acceleration.x * 100);
  controlData.accelY = (int16_t)(a.acceleration.y * 100);
  controlData.accelZ = (int16_t)(a.acceleration.z * 100);
  controlData.gyroX = (int16_t)(g.gyro.x * 100);
  controlData.gyroY = (int16_t)(g.gyro.y * 100);
  controlData.gyroZ = (int16_t)(g.gyro.z * 100);
  controlData.adkeyButton = (latestEvent.type == AdKeyReader::NONE) ? 0xFF : static_cast<uint8_t>(latestEvent.key);
  controlData.adkeyEventType = (latestEvent.type == AdKeyReader::NONE) ? ADKEY_NONE :
    (latestEvent.type == AdKeyReader::SINGLE_CLICK ? ADKEY_SINGLE_CLICK :
     latestEvent.type == AdKeyReader::DOUBLE_CLICK ? ADKEY_DOUBLE_CLICK : ADKEY_LONG_PRESS);
  memcpy(controlData.targetMac, activeTargetMac, 6);

  // Send control data to the currently selected receiver only
  esp_now_send((uint8_t*)activeTargetMac, (uint8_t*)&controlData, sizeof(controlData));

  // Debug output
  Serial.print("AdKey: current=");
  if (controlData.adkeyEventType == ADKEY_NONE) {
    Serial.print("none");
  } else {
    Serial.print("button ");
    Serial.print(controlData.adkeyButton);
    Serial.print(" ");
    Serial.print(eventName(latestEvent.type));
  }

  Serial.print(" | receiver=");
  Serial.print(activeReceiverIndex + 1);
  Serial.print(" | previous=");
  if (previousEvent.type == AdKeyReader::NONE) {
    Serial.print("none");
  } else {
    Serial.print("button ");
    Serial.print(previousEvent.key);
    Serial.print(" ");
    Serial.print(eventName(previousEvent.type));
  }

  Serial.println();
  if (latestEvent.type != AdKeyReader::NONE) {
    previousEvent = latestEvent;
  }

  delay(10);
}
