#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

#define SERVO_FREQ 50 

// Define your two servo channels
const uint8_t SERVO_0 = 0;
const uint8_t SERVO_1 = 1;

// Define the servo angle limits used throughout the sketch
const int SERVO_0_UP_ANGLE = 90;
const int SERVO_0_DOWN_ANGLE = 149;
const int SERVO_1_UP_ANGLE = 90;
const int SERVO_1_DOWN_ANGLE = 34;

// Verified hardware parameters
const int USMIN = 500;
const int USMAX = 2500;
const int DEADBAND_US = 5;

// Separate position trackers for deadband compliance
int lastPulseUs0 = 0;
int lastPulseUs1 = 0;

void setup() {
  Serial.begin(9600);
  pwm.begin();
  
  // Calibrated clock frequency for your PCA9685 board
  pwm.setOscillatorFrequency(26500000); 
  pwm.setPWMFreq(SERVO_FREQ); 
  
  // Initialize servos to their starting positions immediately at boot
  setServoAngle(SERVO_0, SERVO_0_DOWN_ANGLE, lastPulseUs0);
  setServoAngle(SERVO_1, SERVO_1_DOWN_ANGLE, lastPulseUs1);
  delay(1000); // Give them time to reach the start positions
}

// Updated helper function to handle unique channel deadbands
void setServoAngle(uint8_t channel, int angle, int &lastPulseUs) {
  angle = constrain(angle, 0, 180);
  int pulseUs = map(angle, 0, 180, USMIN, USMAX);
  
  if (abs(pulseUs - lastPulseUs) >= DEADBAND_US) {
    pwm.writeMicroseconds(channel, pulseUs);
    lastPulseUs = pulseUs;
  }
}

void loop() {
  // === PHASE 1: MOVE IN UNISON TO 90 DEGREES ===
  // Servo 0 drops from the down angle to the up angle
  // Servo 1 climbs from the down angle to the up angle
  int steps0 = abs(SERVO_0_DOWN_ANGLE - SERVO_0_UP_ANGLE);
  int steps1 = abs(SERVO_1_DOWN_ANGLE - SERVO_1_UP_ANGLE);
  int steps = max(steps0, steps1);

  for (int step = 0; step <= steps; step++) {
    int angle0 = SERVO_0_DOWN_ANGLE + (SERVO_0_UP_ANGLE - SERVO_0_DOWN_ANGLE) * step / steps;
    int angle1 = SERVO_1_DOWN_ANGLE + (SERVO_1_UP_ANGLE - SERVO_1_DOWN_ANGLE) * step / steps;

    setServoAngle(SERVO_0, angle0, lastPulseUs0);
    setServoAngle(SERVO_1, angle1, lastPulseUs1);

    delay(20); // Controls the speed of the unison movement (lower = faster)
  }

  // Wings are up when the servos reach the up angles
  Serial.print("Wings up: servo0=");
  Serial.print(SERVO_0_UP_ANGLE);
  Serial.print(" deg, servo1=");
  Serial.print(SERVO_1_UP_ANGLE);
  Serial.println(" deg");

  // Hold at up positions for 3 seconds
  delay(3000);


  // === PHASE 2: MOVE BACK TO STARTING POSITIONS ===
  // Servo 0 climbs from the up angle back to the down angle
  // Servo 1 drops from the up angle back to the down angle
  for (int step = 0; step <= steps; step++) {
    int angle0 = SERVO_0_UP_ANGLE + (SERVO_0_DOWN_ANGLE - SERVO_0_UP_ANGLE) * step / steps;
    int angle1 = SERVO_1_UP_ANGLE + (SERVO_1_DOWN_ANGLE - SERVO_1_UP_ANGLE) * step / steps;

    setServoAngle(SERVO_0, angle0, lastPulseUs0);
    setServoAngle(SERVO_1, angle1, lastPulseUs1);

    delay(20);
  }

  // Wings are down when the servos return to the down angles
  Serial.print("Wings down: servo0=");
  Serial.print(SERVO_0_DOWN_ANGLE);
  Serial.print(" deg, servo1=");
  Serial.print(SERVO_1_DOWN_ANGLE);
  Serial.println(" deg");

  // Hold at starting positions for 3 seconds before repeating loop
  delay(3000);
}
