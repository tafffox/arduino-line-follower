#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

Adafruit_MPU6050 mpu;

float pitch = 0.0;
float yaw = 0.0;
float gyroOffset = 0.0;
float maxRampAngle = 0;
float pitchOffset = 0.0;
float rotationAngle = 0.0;
float rotationStartYaw = 0.0;

const float uphillThreshold = 8.0;
const float flatThreshold = 3.0;

bool climbedRamp = false;
bool reachedTop = false;
bool countdownDone = false;

unsigned long lastTime = 0;
unsigned long lastPrint = 0;
unsigned long topStartMs = 0;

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

// --- GROUP E34 REQUIREMENTS ---
const float targetDistanceCm = 340.00;
const unsigned long timedStopMs =3000;
const unsigned long rampStopMs = 4000;
const float targetRotation = 360.0;

// --- RAMP CONTROL ---
bool rotationStarted = false;
bool rotationDone = false;

void setup() {
  Serial.begin(9600);

  lcd.begin(16, 2);
  lcd.createChar(0, degreeSymbol);
  lcd.clear();
  lcd.print("MPU6050 Testing");

  if (!mpu.begin()) {
    Serial.println("MPU6050 not found!");

    lcd.clear();
    lcd.print("MPU NOT FOUND");

    while(true) {
      delay(100);
    }
  }

 mpu.setAccelerometerRange(MPU6050_RANGE_2_G);

 mpu.setGyroRange(MPU6050_RANGE_250_DEG);

 mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

 Serial.println("Calibrating...");
 Serial.println("Keep sensor flat!");

 lcd.clear();
 lcd.print("Calibrating...");
 lcd.setCursor(0, 1);
 lcd.print("Keep car flat!");

 sensors_event_t a, g, temp;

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
 Serial.println("Calibration Done!");

 lcd.clear();
 lcd.print("Calibration Done!");

 delay(1000);

 lcd.clear();

 lastTime = micros();

}

void loop() {
  sensors_event_t a, g, temp;

  mpu.getEvent(&a, &g, &temp);

  unsigned long now = micros();

  float dt = (now - lastTime) / 1000000.0;
  lastTime = now;

  //Calculate ramp angle
  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;

  pitch = atan2(-ay, sqrt(ax * ax + az * az)) * 180.0 / PI;

  pitch = -(pitch - pitchOffset);

  //RAMP DETECTION
  if (!reachedTop && pitch >= uphillThreshold) {
    climbedRamp = true;

    if (pitch > maxRampAngle) {
      maxRampAngle = pitch;
    }
  }

  //Detect the top of the ramp
  if (climbedRamp && !reachedTop && abs(pitch) <= flatThreshold) {
    reachedTop = true;
    topStartMs = millis();
  }

  //Calculate the rotation angle
  float gyroZ = g.gyro.z - gyroOffset;

  yaw += gyroZ * 180.0 / PI * dt;

  //FOUR SEC STOP
  if (reachedTop && !countdownDone) {
    if (millis() - topStartMs >= rampStopMs) {
      countdownDone = true;
    }
  }

  //360 DEGREE ROTATION
  if (countdownDone && !rotationStarted) {
    rotationStarted = true;
    rotationStartYaw = yaw;
  }

  if (rotationStarted && !rotationDone) {
    rotationAngle = abs(yaw - rotationStartYaw);

    if (rotationAngle >= targetRotation) {
      rotationDone = true;
    }
  }

  //Display readings
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();

    Serial.print("Pitch: ");
    Serial.print(pitch, 1);

    Serial.print(" | Yaw: ");
    Serial.println(yaw, 1);

    Serial.print(" | Rotation: ");
    Serial.print(rotationAngle, 1);

    //LCD first row
    lcd.setCursor(0, 0);
    lcd.print("              ");
    lcd.setCursor(0, 0);

    if (reachedTop) {
      lcd.print("Ramp: ");
      lcd.print(maxRampAngle, 1);
      lcd.write(byte(0));
    } else {
      lcd.print("Pitch:");
      lcd.print(pitch, 1);
      lcd.write(byte(0));
    }

    //LCD second row
    lcd.setCursor(0, 1);
    lcd.print("              ");
    lcd.setCursor(0, 1);

    if (rotationDone) {
      lcd.print("360 DEG DONE!");
    } else if (rotationStarted) {
      lcd.print("Rotate: ");
      lcd.print(rotationAngle, 1);
      lcd.write(byte(0));
    } else if (reachedTop) {
      unsigned long elapsed = millis() - topStartMs;

      lcd.print("STOP:");

      if (elapsed < rampStopMs) {
        lcd.print((rampStopMs - elapsed) / 1000.0, 1);
      } else {
        lcd.print("0.0");
      }

      lcd.print("s");
      
    } else if (climbedRamp) {
      lcd.print("CLIMBING RAMP");

    } else {
      lcd.print("FLAT GROUND");
    
    }
  }

  delay(10);
}