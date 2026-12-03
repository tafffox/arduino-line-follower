#include <Wire.h>
#include <LiquidCrystal.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
Adafruit_MPU6050 mpu;

// ========================================
// MOTOR AND SENSOR CONFIGURATION
// ========================================

const bool LEFT_MOTOR_INVERT = false;
const bool RIGHT_MOTOR_INVERT = true;

const bool LEFT_SENSOR_ACTIVE_LOW = true;
const bool RIGHT_SENSOR_ACTIVE_LOW = true;

// Toggle 340cm 3-second stop inside pure Line Tracking mode
const bool ENABLE_340_STOP_IN_LINE_MODE = true;

// Toggle line following before and after the ramp in Mode 2 (Ramp + 360)
const bool RAMP_APPROACH_LINE_FOLLOW = false;   // false = drive straight onto ramp
const bool RAMP_POST_EXIT_LINE_FOLLOW = true;   // false = stay straight after ramp too

const int IN1 = A3;
const int IN2 = 2;
const int ENA = 11;

const int IN3 = A1;
const int IN4 = A2;
const int ENB = 3;

const int DIG_L = 12;
const int DIG_R = 13;

const int trigPin = A4;
const int echoPin = A5;

// ========================================
// GROUP E34 REQUIREMENTS
// ========================================

const float targetDistanceCm = 340.0;
const float targetRotation = 360.0;

const unsigned long timedStopMs = 3000;
const unsigned long rampStopMs = 4000;
const unsigned long rotationTimeoutMs = 20000;

// ========================================
// RELIABLE LINE TRACKING SPEEDS (OLD TUNING)
// ========================================

const int kickSpeed = 175;
const int baseSpeed = 200;
const int gentleOuter = 200;
const int gentleInner = 0;

const unsigned long kickMs = 50;
const unsigned long normalHoldMs = 2000;
const unsigned long finishHoldMs = 100;

// ========================================
// RAMP & TEST SPEEDS
// ========================================

const int rampApproachSpeed = 255;
const int uphillSpeed = 255;
const int crestSpeed = 255;
const int downhillSpeed = 100;
const int rotationLeftSpeed = -200;
const int rotationRightSpeed = 200;
const int testSpeed = 220;

// ========================================
// ULTRASONIC
// ========================================

const float stopDistance = 15.0;
unsigned long lastUltrasonicMs = 0;
float obstacleDistance = 999.0;

// ========================================
// LINE FOLLOWING VARIABLES
// ========================================

int lastDir = 0;
bool finished = false;
bool finishLcdDrawn = false;

unsigned long lastLineSeenMs = 0;
unsigned long allBlackStartMs = 0;
unsigned long straightStartMs = 0;

// ========================================
// MPU6050 & RAMP VARIABLES
// ========================================

float pitch = 0.0;
float filteredPitch = 0.0;
float yaw = 0.0;

float gyroOffset = 0.0;
float pitchOffset = 0.0;

unsigned long lastMpuTime = 0;
unsigned long lastMpuReadMs = 0;

const float uphillBoostThreshold = 6.5;
const float uphillThreshold = 8.0;
const float flatThreshold = 3.0;
const float topFlatThreshold = 4.5;
const unsigned long stableAngleMs = 300;
const unsigned long topStableMs = 80;

float maxRampAngle = 0.0;

bool climbedRamp = false;
bool reachedTop = false;
bool rotationStarted = false;
bool rotationDone = false;
bool rotationFailed = false;
bool downhillDetected = false;
bool rampExited = false;

unsigned long topStartMs = 0;
unsigned long rotationStartMs = 0;
unsigned long uphillStartMs = 0;
unsigned long flatStartMs = 0;
unsigned long downhillStartMs = 0;
unsigned long exitFlatStartMs = 0;

float rotationStartYaw = 0.0;
float rotationAngle = 0.0;

// ========================================
// TIME AND DISTANCE
// ========================================

unsigned long runStartMs = 0;
unsigned long finishTimeMs = 0;
unsigned long lastDistMs = 0;
unsigned long lastLcdUpdate = 0;

float distanceCm = 0.0;
float postRampDistance = 0.0;

bool distanceStopStarted = false;
bool distanceStopDone = false;
unsigned long distanceStopStartMs = 0;

const float speedCmPerSecAtFullPwm = 45.0;

int previousLeftCmd = 0;
int previousRightCmd = 0;

// ========================================
// MODE SELECTION
// ========================================
// 0 = 1.Line Tracking (Pure reliable tracking)
// 1 = 2.Ramp + 360    (Lead-in tracking -> straight climb -> 360 -> post-ramp)
// 2 = 3.Bluetooth
// 3 = 4.Hardware Test
// 4 = 5.Obstacle Stop

int mode = 0;

byte degreeSymbol[8] = {
  B00110,
  B01001,
  B01001,
  B00110,
  B00000,
  B00000,
  B00000,
  B00000
};

// ========================================
// MOTOR CONTROL
// ========================================

void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  previousLeftCmd = leftSpeed;
  previousRightCmd = rightSpeed;

  if (LEFT_MOTOR_INVERT) leftSpeed = -leftSpeed;
  if (RIGHT_MOTOR_INVERT) rightSpeed = -rightSpeed;

  // LEFT MOTOR
  if (leftSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, leftSpeed);
  } else if (leftSpeed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -leftSpeed);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  // RIGHT MOTOR
  if (rightSpeed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, rightSpeed);
  } else if (rightSpeed < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -rightSpeed);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void stopMotors() {
  setMotors(0, 0);
}

// ========================================
// LCD & TRACKING HELPERS
// ========================================

void clearRow(int row) {
  lcd.setCursor(0, row);
  lcd.print("                ");
  lcd.setCursor(0, row);
}

void resetTracking() {
  lastDir = 0;
  allBlackStartMs = 0;
  straightStartMs = 0;
  lastLineSeenMs = millis();
}

// ========================================
// CORE LINE FOLLOWING (UNTOUCHED RELIABLE LOGIC)
// ========================================

void followLineCore(bool leftBlack, bool rightBlack, unsigned long now, bool allowFinish) {
  int leftCmd = 0;
  int rightCmd = 0;

  if (leftBlack && rightBlack) {
    straightStartMs = 0;

    if (allowFinish) {
      if (allBlackStartMs == 0) allBlackStartMs = now;

      if (now - allBlackStartMs >= finishHoldMs) {
        finished = true;
        finishTimeMs = now;
        stopMotors();
        return;
      }
    } else {
      allBlackStartMs = 0;
    }

    leftCmd = 70;
    rightCmd = 70;

  } else {
    allBlackStartMs = 0;

    if (!leftBlack && !rightBlack) {
      if (lastDir != 0 && (now - lastLineSeenMs < normalHoldMs)) {
        straightStartMs = 0;
        if (lastDir == -1) {
          leftCmd = gentleInner;
          rightCmd = gentleOuter;
        } else {
          leftCmd = gentleOuter;
          rightCmd = gentleInner;
        }
      } else {
        lastDir = 0;
        if (straightStartMs == 0) straightStartMs = now;
        int spd = (now - straightStartMs < kickMs) ? kickSpeed : baseSpeed;
        leftCmd = spd;
        rightCmd = spd;
      }

    } else if (leftBlack && !rightBlack) {
      straightStartMs = 0;
      lastDir = -1;
      lastLineSeenMs = now;
      leftCmd = gentleInner;
      rightCmd = gentleOuter;

    } else {
      straightStartMs = 0;
      lastDir = 1;
      lastLineSeenMs = now;
      leftCmd = gentleOuter;
      rightCmd = gentleInner;
    }
  }

  setMotors(leftCmd, rightCmd);
}

// ========================================
// DISTANCE ESTIMATION & 340CM STOP
// ========================================

void updateDistance(unsigned long now) {
  if (finished) return;
  if (now - lastDistMs < 10) return;

  float dt = (now - lastDistMs) / 1000.0f;
  lastDistMs = now;

  // Do not count 360 rotation as forward travel
  if (mode == 1 && reachedTop && !rotationDone) return;

  float avgForwardPwm = max(0.0f, (previousLeftCmd + previousRightCmd) / 2.0f);
  float stepDistance = (avgForwardPwm / 255.0f) * speedCmPerSecAtFullPwm * dt;

  distanceCm += stepDistance;
  if (rampExited) {
    postRampDistance += stepDistance;
  }
}

bool handleDistanceStop(unsigned long now, float activeDistance) {
  if (distanceStopDone) return false;

  if (!distanceStopStarted && activeDistance >= targetDistanceCm) {
    distanceStopStarted = true;
    distanceStopStartMs = now;
    stopMotors();
    resetTracking();
  }

  if (distanceStopStarted) {
    if (now - distanceStopStartMs < timedStopMs) {
      stopMotors();
      return true;
    } else {
      distanceStopDone = true;
      resetTracking();
      return false;
    }
  }

  return false;
}

// ========================================
// ULTRASONIC DISTANCE
// ========================================

float getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);
  if (duration == 0) return -1.0;

  float distance = duration * 0.0343 / 2.0;
  if (distance > 400.0) return 401.0;
  return distance;
}

// ========================================
// MPU6050 & RAMP FUNCTIONS
// ========================================

void setupMPU() {
  stopMotors();

  lcd.clear();
  lcd.print("Starting MPU6050");

  if (!mpu.begin()) {
    lcd.clear();
    lcd.print("MPU NOT FOUND");
    while (true) {
      stopMotors();
      delay(100);
    }
  }

#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif

  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  lcd.clear();
  lcd.print("Calibrating...");
  lcd.setCursor(0, 1);
  lcd.print("Keep car flat!");

  sensors_event_t a, g, temp;
  gyroOffset = 0.0;
  pitchOffset = 0.0;

  for (int i = 0; i < 500; i++) {
    mpu.getEvent(&a, &g, &temp);
    gyroOffset += g.gyro.z;

    float ax = a.acceleration.x;
    float ay = a.acceleration.y;
    float az = a.acceleration.z;
    pitchOffset += atan2(-ay, sqrt(ax * ax + az * az)) * 180.0 / PI;
    delay(5);
  }

  gyroOffset /= 500.0;
  pitchOffset /= 500.0;
  yaw = 0.0;
  filteredPitch = 0.0;

  lcd.clear();
  lcd.print("Calibration Done");
  delay(1000);

  lastMpuTime = micros();
  lastMpuReadMs = millis();
}

void updateMPU(unsigned long now) {
  if (now - lastMpuReadMs < 10) return;
  lastMpuReadMs = now;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  unsigned long currentTime = micros();
  float dt = (currentTime - lastMpuTime) / 1000000.0;
  lastMpuTime = currentTime;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;

  pitch = atan2(-ay, sqrt(ax * ax + az * az)) * 180.0 / PI;
  pitch = -(pitch - pitchOffset);
  filteredPitch = 0.7 * filteredPitch + 0.3 * pitch;

  float gyroZ = g.gyro.z - gyroOffset;
  yaw += gyroZ * 180.0 / PI * dt;
}

void detectRamp(unsigned long now) {
  if (reachedTop) return;

  if (filteredPitch >= uphillThreshold) {
    if (uphillStartMs == 0) uphillStartMs = now;
    if (now - uphillStartMs >= stableAngleMs) climbedRamp = true;
  } else {
    uphillStartMs = 0;
  }

  if (climbedRamp && filteredPitch > maxRampAngle) {
    maxRampAngle = filteredPitch;
  }

  if (climbedRamp && filteredPitch <= topFlatThreshold) {
    if (flatStartMs == 0) flatStartMs = now;
    if (now - flatStartMs >= topStableMs) {
      reachedTop = true;
      topStartMs = now;
      setMotors(-140, -140);
      delay(60);
      stopMotors();
      resetTracking();
    }
  } else {
    flatStartMs = 0;
  }
}

bool handleRampRotation(unsigned long now) {
  if (!reachedTop) return false;

  if (rotationFailed) {
    stopMotors();
    return true;
  }

  if (rotationDone) return false;

  if (now - topStartMs < rampStopMs) {
    stopMotors();
    return true;
  }

  if (!rotationStarted) {
    rotationStarted = true;
    rotationStartYaw = yaw;
    rotationStartMs = now;
    rotationAngle = 0.0;
  }

  rotationAngle = abs(yaw - rotationStartYaw);

  if (rotationAngle >= targetRotation) {
    stopMotors();
    rotationDone = true;
    resetTracking();
    return true;
  }

  if (now - rotationStartMs >= rotationTimeoutMs) {
    stopMotors();
    rotationFailed = true;
    return true;
  }

  if (rotationAngle >= 320.0) {
    setMotors(-130, 130);
  } else {
    setMotors(rotationLeftSpeed, rotationRightSpeed);
  }

  return true;
}

void detectRampExit(unsigned long now) {
  if (!rotationDone || rampExited) return;

  if (!downhillDetected) {
    if (filteredPitch <= -uphillThreshold) {
      if (downhillStartMs == 0) downhillStartMs = now;
      if (now - downhillStartMs >= stableAngleMs) downhillDetected = true;
    } else {
      downhillStartMs = 0;
    }
  }

  if (downhillDetected && abs(filteredPitch) <= flatThreshold) {
    if (exitFlatStartMs == 0) exitFlatStartMs = now;
    if (now - exitFlatStartMs >= stableAngleMs) {
      rampExited = true;
      postRampDistance = 0.0;
      resetTracking();
    }
  } else {
    exitFlatStartMs = 0;
  }
}

// ========================================
// MODE 0: PURE LINE TRACKING
// ========================================

void drawLineLCD(unsigned long now) {
  if (finished && finishLcdDrawn) return;
  if (!finished && (now - lastLcdUpdate < 200)) return;
  lastLcdUpdate = now;

  unsigned long endMs = finished ? finishTimeMs : now;
  float elapsedSec = (endMs - runStartMs) / 1000.0;

  clearRow(0);
  lcd.print("T:");
  lcd.print(elapsedSec, 1);
  lcd.print("s D:");
  lcd.print((int)distanceCm);
  lcd.print("cm");

  clearRow(1);
  if (finished) {
    lcd.print("FINISHED!");
    finishLcdDrawn = true;
  } else if (distanceStopStarted && !distanceStopDone) {
    unsigned long elapsed = now - distanceStopStartMs;
    lcd.print("STOP:");
    lcd.print((elapsed < timedStopMs) ? (timedStopMs - elapsed) / 1000.0 : 0.0, 1);
    lcd.print("s");
  } else if (distanceStopDone) {
    lcd.print("340cm STOP DONE");
  } else {
    lcd.print("Line Tracking");
  }
}

void runLineTrackMode(bool leftBlack, bool rightBlack, unsigned long now) {
  if (finished) {
    stopMotors();
    drawLineLCD(now);
    return;
  }

  if (ENABLE_340_STOP_IN_LINE_MODE && handleDistanceStop(now, distanceCm)) {
    drawLineLCD(now);
    return;
  }

  followLineCore(leftBlack, rightBlack, now, true);
  drawLineLCD(now);
}

// ========================================
// MODE 1: RAMP + 360 (SEPARATED)
// ========================================

void drawRampLCD(unsigned long now) {
  if (finished && finishLcdDrawn) return;
  if (!finished && (now - lastLcdUpdate < 200)) return;
  lastLcdUpdate = now;

  unsigned long endMs = finished ? finishTimeMs : now;
  float elapsedSec = (endMs - runStartMs) / 1000.0;

  clearRow(0);
  lcd.print("T:");
  lcd.print(elapsedSec, 1);
  lcd.print(" D:");
  lcd.print(rampExited ? (int)postRampDistance : (int)distanceCm);
  lcd.print("cm");

  clearRow(1);
  if (finished) {
    lcd.print("FINISHED!");
    finishLcdDrawn = true;
  } else if (rotationFailed) {
    lcd.print("ROTATE FAILED");
  } else if (distanceStopStarted && !distanceStopDone) {
    unsigned long elapsed = now - distanceStopStartMs;
    lcd.print("STOP:");
    lcd.print((elapsed < timedStopMs) ? (timedStopMs - elapsed) / 1000.0 : 0.0, 1);
    lcd.print("s");
  } else if (reachedTop && !rotationStarted) {
    unsigned long elapsed = now - topStartMs;
    lcd.print("STOP:");
    lcd.print((elapsed < rampStopMs) ? (rampStopMs - elapsed) / 1000.0 : 0.0, 1);
    lcd.print("s");
  } else if (rotationStarted && !rotationDone) {
    lcd.print("Rotate:");
    lcd.print(rotationAngle, 1);
    lcd.write(byte(0));
  } else if (rampExited) {
    lcd.print(distanceStopDone ? "E34 STOP DONE" : "Target:340cm");
  } else if (rotationDone) {
    lcd.print("Ramp:");
    lcd.print(maxRampAngle, 1);
    lcd.write(byte(0));
  } else {
    lcd.print("Pitch:");
    lcd.print(filteredPitch, 1);
    lcd.write(byte(0));
    if (climbedRamp) lcd.print(" UP");
  }
}

void runRampMode(bool leftBlack, bool rightBlack, unsigned long now) {
  if (finished) {
    stopMotors();
    drawRampLCD(now);
    return;
  }

  updateMPU(now);
  detectRamp(now);

  if (handleRampRotation(now)) {
    drawRampLCD(now);
    return;
  }

  detectRampExit(now);

  if (rampExited && handleDistanceStop(now, postRampDistance)) {
    drawRampLCD(now);
    return;
  }

  // 1. Before reaching top of ramp
  if (!reachedTop) {
    if (climbedRamp && filteredPitch < uphillBoostThreshold) {
      setMotors(crestSpeed, crestSpeed);
      resetTracking();
    } else if (climbedRamp || filteredPitch >= uphillBoostThreshold) {
      setMotors(uphillSpeed, uphillSpeed);
      resetTracking();
    } else if (RAMP_APPROACH_LINE_FOLLOW) {
      followLineCore(leftBlack, rightBlack, now, false);
    } else {
      setMotors(rampApproachSpeed, rampApproachSpeed);
      resetTracking();
    }

  // 2. After 360° turn, driving off the top and down the ramp
  } else if (rotationDone && !rampExited) {
    setMotors(downhillSpeed, downhillSpeed);
    resetTracking();

  // 3. Flat ground after exiting the ramp
  } else if (rampExited) {
    if (RAMP_POST_EXIT_LINE_FOLLOW) {
      bool allowFinish = distanceStopDone;
      followLineCore(leftBlack, rightBlack, now, allowFinish);
    } else {
      setMotors(baseSpeed, baseSpeed);
    }
  }

  drawRampLCD(now);
}

// ========================================
// MODE 2: BLUETOOTH
// ========================================

void runBluetoothMode() {
  static bool headerDrawn = false;
  if (!headerDrawn) {
    lcd.setCursor(0, 0);
    lcd.print("BT Mode Active  ");
    headerDrawn = true;
  }

  while (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == '\n' || cmd == '\r') continue;

    switch (cmd) {
      case 'F':
      case 'f': setMotors(175, 175); break;
      case 'B':
      case 'b': setMotors(-175, -175); break;
      case 'L':
      case 'l': setMotors(-175, 175); break;
      case 'R':
      case 'r': setMotors(175, -175); break;
      case 'S':
      case 's': stopMotors(); break;
      default: stopMotors(); continue;
    }

    clearRow(1);
    lcd.print("Command: ");
    lcd.print(cmd);
  }
}

// ========================================
// MODE 3: HARDWARE TEST
// ========================================

void runHardwareTest(bool leftBlack, bool rightBlack, unsigned long now) {
  int btn = analogRead(A0);

  if (btn < 60) setMotors(testSpeed, -testSpeed);                       // RIGHT
  else if (btn >= 60 && btn < 210) setMotors(testSpeed, testSpeed);     // UP
  else if (btn >= 210 && btn < 400) setMotors(-testSpeed, -testSpeed);  // DOWN
  else if (btn >= 400 && btn < 620) setMotors(-testSpeed, testSpeed);   // LEFT
  else stopMotors();

  if (now - lastLcdUpdate >= 150) {
    lastLcdUpdate = now;
    lcd.setCursor(0, 0);
    lcd.print("B:");
    lcd.print(btn);
    lcd.print(" L:");
    lcd.print(leftBlack ? "B" : "W");
    lcd.print(" R:");
    lcd.print(rightBlack ? "B" : "W");
    lcd.print("   ");

    lcd.setCursor(0, 1);
    lcd.print("Digital Mode    ");
  }
}

// ========================================
// MODE 4: ULTRASONIC OBSTACLE STOP
// ========================================

void runObstacleMode(bool leftBlack, bool rightBlack, unsigned long now) {
  if (finished) {
    stopMotors();
    if (!finishLcdDrawn) {
      clearRow(0);
      lcd.print("T:");
      lcd.print((finishTimeMs - runStartMs) / 1000.0, 1);
      lcd.print("s D:");
      lcd.print((int)distanceCm);
      lcd.print("cm");
      clearRow(1);
      lcd.print("FINISHED!");
      finishLcdDrawn = true;
    }
    return;
  }

  if (now - lastUltrasonicMs >= 60) {
    lastUltrasonicMs = now;
    obstacleDistance = getDistance();
  }

  if (obstacleDistance < 0 || obstacleDistance <= stopDistance) {
    stopMotors();
    resetTracking();

    if (now - lastLcdUpdate >= 200) {
      lastLcdUpdate = now;
      clearRow(0);
      lcd.print("OBSTACLE STOP");
      clearRow(1);
      if (obstacleDistance < 0) {
        lcd.print("No ECHO");
      } else {
        lcd.print("Range:");
        lcd.print(obstacleDistance, 1);
        lcd.print("cm");
      }
    }
    return;
  }

  followLineCore(leftBlack, rightBlack, now, true);

  if (finished) {
    clearRow(0);
    lcd.print("T:");
    lcd.print((finishTimeMs - runStartMs) / 1000.0, 1);
    lcd.print("s D:");
    lcd.print((int)distanceCm);
    lcd.print("cm");
    clearRow(1);
    lcd.print("FINISHED!");
    finishLcdDrawn = true;
    return;
  }

  if (now - lastLcdUpdate >= 200) {
    lastLcdUpdate = now;
    clearRow(0);
    lcd.print("T:");
    lcd.print((now - runStartMs) / 1000.0, 1);
    lcd.print("s D:");
    lcd.print((int)distanceCm);
    lcd.print("cm");
    clearRow(1);
    lcd.print("Range:");
    lcd.print(obstacleDistance, 1);
    lcd.print("cm");
  }
}

// ========================================
// SETUP
// ========================================

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(DIG_L, INPUT);
  pinMode(DIG_R, INPUT);

  stopMotors();

  lcd.begin(16, 2);
  lcd.createChar(0, degreeSymbol);

  lcd.clear();
  lcd.print("Line Follower");
  lcd.setCursor(0, 1);
  lcd.print("Zun Yi & Andy");
  delay(1000);

  int previousMode = -1;
  while (true) {
    int btn = analogRead(A0);

    if (mode != previousMode) {
      lcd.clear();
      delay(5);
      lcd.setCursor(0, 0);
      lcd.print("UP/DN SEL:OK");
      lcd.setCursor(0, 1);

      if (mode == 0) lcd.print("1.Line Tracking");
      else if (mode == 1) lcd.print("2.Ramp + 360");
      else if (mode == 2) lcd.print("3.Bluetooth");
      else if (mode == 3) lcd.print("4.Hardware Test");
      else lcd.print("5.Obstacle");

      previousMode = mode;
    }

    if (btn >= 70 && btn < 210) {
      mode = (mode + 1) % 5;
      delay(250);
    } else if (btn >= 210 && btn < 400) {
      mode = (mode + 4) % 5;
      delay(250);
    } else if (btn >= 620 && btn <= 880) {
      delay(200);
      break;
    }
  }

  // Only initialise the sensor needed for the selected mode (A4/A5 shared)
  if (mode == 1) {
    setupMPU();
  } else if (mode == 4) {
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);
    digitalWrite(trigPin, LOW);
    obstacleDistance = 999.0;
  }

  if (mode != 3) {
    for (int i = 3; i > 0; i--) {
      lcd.clear();
      lcd.print("Starting in:");
      lcd.print(i);
      delay(1000);
    }
  }

  lcd.clear();
  runStartMs = millis();
  lastDistMs = runStartMs;
  lastMpuTime = micros();
  lastMpuReadMs = runStartMs;
  resetTracking();
}

// ========================================
// MAIN LOOP
// ========================================

void loop() {
  unsigned long now = millis();

  bool leftBlack = LEFT_SENSOR_ACTIVE_LOW ? (digitalRead(DIG_L) == LOW) : (digitalRead(DIG_L) == HIGH);
  bool rightBlack = RIGHT_SENSOR_ACTIVE_LOW ? (digitalRead(DIG_R) == LOW) : (digitalRead(DIG_R) == HIGH);

  if (mode == 0 || mode == 1 || mode == 4) {
    updateDistance(now);
  }

  if (mode == 0) {
    runLineTrackMode(leftBlack, rightBlack, now);
  } else if (mode == 1) {
    runRampMode(leftBlack, rightBlack, now);
  } else if (mode == 2) {
    runBluetoothMode();
  } else if (mode == 3) {
    runHardwareTest(leftBlack, rightBlack, now);
  } else {
    runObstacleMode(leftBlack, rightBlack, now);
  }
}