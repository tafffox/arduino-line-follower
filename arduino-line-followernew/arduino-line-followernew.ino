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

const bool LEFT_SENSOR_ACTIVE_LOW = false;
const bool RIGHT_SENSOR_ACTIVE_LOW = true;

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

const int groupNumber = 34;

const float targetDistanceCm = 340.0;
const float targetRotation = 360.0;

const unsigned long timedStopMs = 3000;
const unsigned long rampStopMs = 4000;
const unsigned long rotationTimeoutMs = 20000;

// ========================================
// MOTOR SPEEDS
// ========================================

int kickSpeed = 175;
int baseSpeed = 100;
int gentleOuter = 175;
int gentleLeftRev = 0;
int pivotOuter = 255;
int pivotLeftRev = -160;
int testSpeed = 220;

const int uphillSpeed = 175;
const int rotationLeftSpeed = -160;
const int rotationRightSpeed = 175;

// ========================================
// ULTRASONIC
// ========================================

const float stopDistance = 15.0;
const float slowDistance = 30.0;
const float resumeDistance = 20.0;

const int slowSpeed = 80;
int obstacleSpeedLiit = 255;

bool obstacleStop = false;

unsigned long lastUltrasonicMs = 0;
float obstacleDistance = -1.0;

// ========================================
// LINE FOLLOWING VARIABLES
// ========================================

int lastDir = 0;

bool sharp90 = false;
bool recovering = false;
bool finished = false;

unsigned long blackStartMs = 0;
unsigned long lastLineSeenMs = 0;
unsigned long allBlackStartMs = 0;
unsigned long straightStartMs = 0;

const unsigned long kickMs = 50;
const unsigned long normalHoldMs = 2000;
const unsigned long sharp90HoldMs = 1200;
const unsigned long sharpTriggerMs = 99999;
const unsigned long finishHoldMs = 200;

// ========================================
// MPU6050 VARIABLES
// ========================================

float pitch = 0.0;
float filteredPitch = 0.0;
float yaw = 0.0;

float gyroOffset = 0.0;
float pitchOffset = 0.0;

unsigned long lastMpuTime = 0;

const float uphillThreshold = 8.0;
const float flatThreshold = 3.0;

float maxRampAngle = 0.0;

bool climbedRamp = false;
bool reachedTop = false;
bool rotationStarted = false;
bool rotationDone = false;
bool rotationFailed = false;

unsigned long topStartMs = 0;
unsigned long rotationStartMs = 0;

float rotationStartYaw = 0.0;
float rotationAngle = 0.0;

// Ramp detection stability

unsigned long uphillStartMs = 0;
unsigned long flatStartMs = 0;

const unsigned long stableAngleMs = 300;

// ========================================
// POST-RAMP DISTANCE VARIABLES
// ========================================

bool downhillDetected = false;
bool rampExited = false;

float postRampDistance = 0.0;

bool distanceStopStarted = false;
bool distanceStopDone = false;

unsigned long distanceStopStartMs = 0;
unsigned long downhillStartMs = 0;
unsigned long exitFlatStartMs = 0;

// ========================================
// TIME AND DISTANCE
// ========================================

unsigned long runStartMs = 0;
unsigned long lastStepMs = 0;
unsigned long lastLcdUpdate = 0;

float distanceCm = 0.0;

const float speedCmPerSecAtFullPwm = 45.0;

int previousLeftCmd = 0;
int previousRightCmd = 0;

// ========================================
// MODE SELECTION
// ========================================

// 0 = Line Tracking + Ramp
// 1 = Bluetooth
// 2 = Hardware Test
// 3 = Ultrasonic Obstacle

int mode = 0;

// ========================================
// CUSTOM DEGREE SYMBOL
// ========================================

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

  // Protect damaged right motor channel
  // if (rightSpeed < 0) rightSpeed = 0;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  //Redce speed in obstacle mode only
  if (mode == 3) {
    leftSpeed = constrain(
      leftSpeed,
      -obstacleSpeedLimit,
      obstacleSpeedLimit
    );

    rightSpeed = constrain(
      rightSpeeed,
      0,
      obstacleSpeedLimit
    );
  }

  previousLeftCmd = leftSpeed;
  previousRightCmd = rightSpeed;

  if (LEFT_MOTOR_INVERT)
    leftSpeed = -leftSpeed;

  if (RIGHT_MOTOR_INVERT)
    rightSpeed = -rightSpeed;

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
// CLEAR ONE LCD ROW
// ========================================

void clearRow(int row) {

  lcd.setCursor(0, row);
  lcd.print(" ");
  lcd.setCursor(0, row);
}

// ========================================
// RESET TRACKING VARIABLES
// ========================================

void resetTracking() {

  lastDir = 0;
  sharp90 = false;
  recovering = false;

  blackStartMs = 0;
  allBlackStartMs = 0;
  straightStartMs = 0;

  lastLineSeenMs = millis();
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

  unsigned long duration =
    pulseIn(echoPin, HIGH, 45000UL);

  if (duration == 0) {
    return -1.0;
  }

  //Calculate distance in CM
  float distance = duration * 0.0343 / 2.0;

  //Object outside measuring range
  if (distane > 400.0) {
    return 401.0;
  }

  return distance;

}

// ========================================
// MPU6050 INITIALISATION
// ========================================

void setupMPU() {

  stopMotors();

  lcd.clear();
  lcd.print("Starting MPU6050");

  if (!mpu.begin()) {

    lcd.clear();
    lcd.print("MPU NOT FOUND");

    Serial.println("MPU6050 not found!");

    while (true) {

      stopMotors();
      delay(100);
    }
  }

  mpu.setAccelerometerRange(
    MPU6050_RANGE_2_G);

  mpu.setGyroRange(
    MPU6050_RANGE_250_DEG);

  mpu.setFilterBandwidth(
    MPU6050_BAND_21_HZ);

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

    pitchOffset += atan2(
                     -ay,
                     sqrt(ax * ax + az * az))
                   * 180.0 / PI;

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
}

// ========================================
// UPDATE MPU6050 READINGS
// ========================================

void updateMPU() {

  sensors_event_t a, g, temp;

  mpu.getEvent(&a, &g, &temp);

  unsigned long currentTime = micros();

  float dt =
    (currentTime - lastMpuTime)
    / 1000000.0;

  lastMpuTime = currentTime;

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;

  // Corrected Y-axis pitch calculation

  pitch = atan2(
            -ay,
            sqrt(ax * ax + az * az))
          * 180.0 / PI;

  pitch = -(pitch - pitchOffset);

  // Reduce vibration and sudden changes

  filteredPitch =
    0.9 * filteredPitch
    + 0.1 * pitch;

  // Calculate yaw in degrees

  float gyroZ = g.gyro.z - gyroOffset;

  yaw += gyroZ * 180.0 / PI * dt;
}

// ========================================
// RAMP DETECTION
// ========================================

void detectRamp(unsigned long now) {

  if (reachedTop) return;

  // Detect uphill for at least 300ms

  if (filteredPitch >= uphillThreshold) {

    if (uphillStartMs == 0) {

      uphillStartMs = now;
    }

    if (now - uphillStartMs
        >= stableAngleMs) {

      climbedRamp = true;
    }

  } else {

    uphillStartMs = 0;
  }

  // Record maximum ramp angle

  if (climbedRamp && filteredPitch > maxRampAngle) {

    maxRampAngle = filteredPitch;
  }

  // Detect flat surface at top

  if (climbedRamp && abs(filteredPitch) <= flatThreshold) {

    if (flatStartMs == 0) {

      flatStartMs = now;
    }

    if (now - flatStartMs
        >= stableAngleMs) {

      reachedTop = true;
      topStartMs = now;

      stopMotors();
      resetTracking();
    }

  } else {

    flatStartMs = 0;
  }
}

// ========================================
// FOUR-SECOND STOP AND 360 ROTATION
// ========================================

bool handleRampRotation(unsigned long now) {

  if (!reachedTop) return false;

  if (rotationFailed) {

    stopMotors();
    return true;
  }

  if (rotationDone) return false;

  // Stop for four seconds

  if (now - topStartMs < rampStopMs) {

    stopMotors();
    return true;
  }

  // Start rotation

  if (!rotationStarted) {

    rotationStarted = true;

    rotationStartYaw = yaw;
    rotationStartMs = now;
    rotationAngle = 0.0;
  }

  rotationAngle =
    abs(yaw - rotationStartYaw);

  // Check completed rotation

  if (rotationAngle >= targetRotation) {

    stopMotors();

    rotationDone = true;

    resetTracking();

    return true;
  }

  // Safety timeout

  if (now - rotationStartMs
      >= rotationTimeoutMs) {

    stopMotors();

    rotationFailed = true;

    return true;
  }

  // Slow down near the end

  if (rotationAngle >= 320.0) {

    setMotors(-130, 145);

  } else {

    setMotors(
      rotationLeftSpeed,
      rotationRightSpeed);
  }

  return true;
}

// ========================================
// DETECT EXIT FROM RAMP
// ========================================

void detectRampExit(unsigned long now) {

  if (!rotationDone || rampExited) return;

  // Detect downhill section

  if (!downhillDetected) {

    if (filteredPitch <= -uphillThreshold) {

      if (downhillStartMs == 0) {

        downhillStartMs = now;
      }

      if (now - downhillStartMs
          >= stableAngleMs) {

        downhillDetected = true;
      }

    } else {

      downhillStartMs = 0;
    }
  }

  // Detect flat ground after downhill

  if (downhillDetected && abs(filteredPitch) <= flatThreshold) {

    if (exitFlatStartMs == 0) {

      exitFlatStartMs = now;
    }

    if (now - exitFlatStartMs
        >= stableAngleMs) {

      rampExited = true;

      postRampDistance = 0.0;
    }

  } else {

    exitFlatStartMs = 0;
  }
}

// ========================================
// ESTIMATED DISTANCE
// ========================================

void updateDistance(float dt) {

  if (mode != 0 && mode != 3) return;

  // Do not count rotation as forward travel

  if (mode == 0 && reachedTop && !rotationDone) {

    return;
  }

  float avgForwardPwm = max(
    0.0,
    (previousLeftCmd + previousRightCmd)
      / 2.0);

  float stepDistance =
    (avgForwardPwm / 255.0)
    * speedCmPerSecAtFullPwm
    * dt;

  distanceCm += stepDistance;

  if (rampExited) {

    postRampDistance += stepDistance;
  }
}

// ========================================
// E34: 340CM AND THREE-SECOND STOP
// ========================================

bool handleDistanceStop(unsigned long now) {

  if (!rampExited || distanceStopDone) {

    return false;
  }

  if (!distanceStopStarted && postRampDistance >= targetDistanceCm) {

    distanceStopStarted = true;

    distanceStopStartMs = now;

    stopMotors();
    resetTracking();
  }

  if (distanceStopStarted) {

    if (now - distanceStopStartMs
        < timedStopMs) {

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
// ORIGINAL LINE FOLLOWING LOGIC
// ========================================

void followLine(
  bool leftBlack,
  bool rightBlack,
  unsigned long now) {

  int leftCmd = 0;
  int rightCmd = 0;

  if (finished) {

    stopMotors();
    return;
  }

  // BOTH SENSORS BLACK

  if (leftBlack && rightBlack) {

    straightStartMs = 0;

    // Do not finish before E34 tasks complete

    bool finishAllowed =
      (mode == 3) || distanceStopDone;

    if (finishAllowed) {

      if (allBlackStartMs == 0) {

        allBlackStartMs = now;
      }

      if (now - allBlackStartMs
          >= finishHoldMs) {

        finished = true;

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

    // BOTH SENSORS WHITE

    if (!leftBlack && !rightBlack) {

      blackStartMs = 0;

      unsigned long holdLimit =
        sharp90
          ? sharp90HoldMs
          : normalHoldMs;

      if (lastDir != 0 && now - lastLineSeenMs < holdLimit) {

        straightStartMs = 0;

        if (sharp90) {

          recovering = true;

          if (lastDir == -1) {

            leftCmd = pivotLeftRev;
            rightCmd = pivotOuter;

          } else {

            leftCmd = pivotOuter;
            rightCmd = 0;
          }

        } else {

          if (lastDir == -1) {

            leftCmd = gentleLeftRev;
            rightCmd = gentleOuter;

          } else {

            leftCmd = gentleOuter;
            rightCmd = 0;
          }
        }

      } else {

        lastDir = 0;
        sharp90 = false;
        recovering = false;

        if (straightStartMs == 0) {

          straightStartMs = now;
        }

        int spd;

        if (mode == 0 && filteredPitch >= uphillThreshold) {
          spd = uphillSpeed;
        } else {
          spd = (now - straightStartMs < kickMs)
               ? kickspeed
               : baseSpeed  ;
        }

        leftCmd = spd;
        rightCmd = spd;
      }

      // LEFT SENSOR BLACK

    } else if (leftBlack && !rightBlack) {

      straightStartMs = 0;

      if (recovering) {

        sharp90 = false;
        recovering = false;
        blackStartMs = now;
      }

      if (lastDir != -1) {

        lastDir = -1;
        blackStartMs = now;
        sharp90 = false;

      } else if (
        now - blackStartMs >= sharpTriggerMs) {

        sharp90 = true;
      }

      lastLineSeenMs = now;

      if (sharp90) {

        leftCmd = pivotLeftRev;
        rightCmd = pivotOuter;

      } else {

        leftCmd = gentleLeftRev;
        rightCmd = gentleOuter;
      }

      // RIGHT SENSOR BLACK

    } else {

      straightStartMs = 0;

      if (recovering) {

        sharp90 = false;
        recovering = false;
        blackStartMs = now;
      }

      if (lastDir != 1) {

        lastDir = 1;
        blackStartMs = now;
        sharp90 = false;

      } else if (
        now - blackStartMs >= sharpTriggerMs) {

        sharp90 = true;
      }

      lastLineSeenMs = now;

      if (sharp90) {

        leftCmd = pivotOuter;
        rightCmd = 0;

      } else {

        leftCmd = gentleOuter;
        rightCmd = 0;
      }
    }
  }

  setMotors(leftCmd, rightCmd);
}

// ========================================
// LCD: TIME, DISTANCE, ANGLE AND STATUS
// ========================================

void updateTrackLCD(unsigned long now) {

  if (now - lastLcdUpdate < 200) return;

  lastLcdUpdate = now;

  float elapsedSec =
    (now - runStartMs) / 1000.0;

  clearRow(0);

  lcd.print("T:");
  lcd.print(elapsedSec, 1);
  lcd.print(" D:");

  if (rampExited) {

    lcd.print((int)postRampDistance);

  } else {

    lcd.print((int)distanceCm);
  }

  lcd.print("cm");

  clearRow(1);

  if (finished) {

    lcd.print("FINISHED!");

  } else if (rotationFailed) {

    lcd.print("ROTATE FAILED");

  } else if (
    distanceStopStarted && !distanceStopDone) {

    unsigned long elapsed =
      now - distanceStopStartMs;

    lcd.print("STOP:");

    if (elapsed < timedStopMs) {

      lcd.print(
        (timedStopMs - elapsed)
          / 1000.0,
        1);

    } else {

      lcd.print("0.0");
    }

    lcd.print("s");

  } else if (
    reachedTop && !rotationStarted) {

    unsigned long elapsed =
      now - topStartMs;

    lcd.print("STOP:");

    if (elapsed < rampStopMs) {

      lcd.print(
        (rampStopMs - elapsed)
          / 1000.0,
        1);

    } else {

      lcd.print("0.0");
    }

    lcd.print("s");

  } else if (
    rotationStarted && !rotationDone) {

    lcd.print("Rotate:");
    lcd.print(rotationAngle, 1);
    lcd.write(byte(0));

  } else if (rampExited) {

    if (distanceStopDone) {

      lcd.print("E34 STOP DONE");

    } else {

      lcd.print("Target:340cm");
    }

  } else if (rotationDone) {

    lcd.print("Ramp:");
    lcd.print(maxRampAngle, 1);
    lcd.write(byte(0));

  } else {

    lcd.print("Pitch:");
    lcd.print(filteredPitch, 1);
    lcd.write(byte(0));

    if (climbedRamp) {

      lcd.print(" UP");
    }
  }

  Serial.print("Pitch:");
  Serial.print(filteredPitch, 1);

  Serial.print(" Yaw:");
  Serial.print(yaw, 1);

  Serial.print(" Rotation:");
  Serial.print(rotationAngle, 1);

  Serial.print(" PostRamp:");
  Serial.println(postRampDistance, 1);
}

// ========================================
// MODE 1: RAMP AND LINE TRACKING
// ========================================

void runRampMode(
  bool leftBlack,
  bool rightBlack,
  unsigned long now) {

  if (finished) {

    stopMotors();
    updateTrackLCD(now);
    return;
  }

  updateMPU();

  detectRamp(now);

  // Ramp stop and rotation take priority

  if (handleRampRotation(now)) {

    updateTrackLCD(now);
    return;
  }

  detectRampExit(now);

  // E34 three-second stop

  if (handleDistanceStop(now)) {

    updateTrackLCD(now);
    return;
  }

  // Continue normal line following

  followLine(leftBlack, rightBlack, now);

  updateTrackLCD(now);
}

// ========================================
// MODE 2: BLUETOOTH
// ========================================

void runBluetoothMode(unsigned long now) {

  static unsigned long lastCommandMs = 0;

  lcd.setCursor(0, 0);
  lcd.print("BT Mode Active ");

  while (Serial.available() > 0) {

    char cmd = Serial.read();

    if (cmd == '\n' || cmd == '\r') {

      continue;
    }

    switch (cmd) {

      case 'F':
      case 'f':

        setMotors(175, 175);
        break;

      case 'B':
      case 'b':

        setMotors(-175, 0);
        break;

      case 'L':
      case 'l':

        setMotors(0, 175);
        break;

      case 'R':
      case 'r':

        setMotors(175, 0);
        break;

      case 'S':
      case 's':

        stopMotors();
        break;

      default:

        stopMotors();
        continue;
    }

    lastCommandMs = millis();

    clearRow(1);
    lcd.print("Command: ");
    lcd.print(cmd);
  }

  // Safety: stop when commands stop arriving
  // Phone app should send repeated commands
/*
  if (millis() - lastCommandMs >= 1000) {

    stopMotors();
  }
  */
}

// ========================================
// MODE 3: HARDWARE TEST
// ========================================

void runHardwareTest(
  bool leftBlack,
  bool rightBlack,
  unsigned long now) {

  int btn = analogRead(A0);

  if (btn < 60) {

    setMotors(0, testSpeed);

  } else if (btn >= 60 && btn < 210) {

    setMotors(testSpeed, testSpeed);

  } else if (btn >= 210 && btn < 400) {

    setMotors(-testSpeed, 0);

  } else if (btn >= 400 && btn < 620) {

    setMotors(testSpeed, 0);

  } else {

    stopMotors();
  }

  if (now - lastLcdUpdate >= 150) {

    lastLcdUpdate = now;

    clearRow(0);

    lcd.print("B:");
    lcd.print(btn);

    lcd.print(" L:");
    lcd.print(leftBlack ? "B" : "W");

    lcd.print(" R:");
    lcd.print(rightBlack ? "B" : "W");

    clearRow(1);

    lcd.print("Digital Mode");
  }
}

// ========================================
// MODE 4: ULTRASONIC OBSTACLE STOP
// ========================================

void runObstacleMode(
  bool leftBlack,
  bool rightBlack,
  unsigned long now) {

  if (finished) {

    stopMotors();

    clearRow(1);
    lcd.print("FINISHED!");

    return;
  }

  if (now - lastUltrasonicMs >= 60) {

    lastUltrasonicMs = now;

    obstacleDistance = getDistance();

    Serial.print("Ultrasonic:");
    Serial.println(obstacleDistance);
  }

  // Stop if obstacle or missing echo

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

  followLine(leftBlack, rightBlack, now);

  if (now - lastLcdUpdate >= 200) {

    lastLcdUpdate = now;

    clearRow(0);

    lcd.print("T:");
    lcd.print((now - runStartMs) / 1000.0, 1);

    lcd.print(" D:");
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

  // MODE SELECTION MENU

  lcd.clear();
  lcd.print("UP/DN SEL:OK");

  int previousMode = -1;

  while (true) {

    int btn = analogRead(A0);

    //Update LCD only when mode changes
    if (mode != previousMode) {

      lcd.clear();
      delay(5);

      lcd.setCursor(0, 0);
      lcd.print("UP/DN SEL:OK");

      lcd.setCursor(0, 1);

      if (mode == 0) {
      lcd.print("1.Line + Ramp");

    } else if (mode == 1) {

      lcd.print("2.Bluetooth");

    } else if (mode == 2) {

      lcd.print("3.Hardware Test");

    } else {

      lcd.print("4.Obstacle");
    }

    previousMode = mode;

  }

    // UP

    if (btn >= 70 && btn < 210) {

      mode = (mode + 1) % 4;

      delay(250);

      // DOWN

    } else if (btn >= 210 && btn < 400) {

      mode = (mode + 3) % 4;

      delay(250);

      // SELECT

    } else if (btn >= 620 && btn <= 880) {

      delay(200);
      break;
    }
  }

  // ONLY INITIALISE THE SELECTED SENSOR

  if (mode == 0) {

    setupMPU();

  } else if (mode == 3) {

    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);

    digitalWrite(trigPin, LOW);
  }

  if (mode != 2) {

    for (int i = 3; i > 0; i--) {

      lcd.clear();

      lcd.print("Starting in:");
      lcd.print(i);

      delay(1000);
    }
  }

  lcd.clear();

  runStartMs = millis();
  lastStepMs = runStartMs;

  lastMpuTime = micros();

  resetTracking();
}

// ========================================
// MAIN LOOP
// ========================================

void loop() {

  unsigned long now = millis();

  float dt =
    (now - lastStepMs) / 1000.0;

  lastStepMs = now;

  // Read IR sensors

  bool leftBlack =
    LEFT_SENSOR_ACTIVE_LOW
      ? digitalRead(DIG_L) == LOW
      : digitalRead(DIG_L) == HIGH;

  bool rightBlack =
    RIGHT_SENSOR_ACTIVE_LOW
      ? digitalRead(DIG_R) == LOW
      : digitalRead(DIG_R) == HIGH;

  updateDistance(dt);

  // MODE 1: LINE TRACKING AND RAMP

  if (mode == 0) {

    runRampMode(
      leftBlack,
      rightBlack,
      now);

    // MODE 2: BLUETOOTH

  } else if (mode == 1) {

    runBluetoothMode(now);

    // MODE 3: HARDWARE TEST

  } else if (mode == 2) {

    runHardwareTest(
      leftBlack,
      rightBlack,
      now);

    // MODE 4: OBSTACLE

  } else {

    runObstacleMode(
      leftBlack,
      rightBlack,
      now);
  }

  delay(10);
}
