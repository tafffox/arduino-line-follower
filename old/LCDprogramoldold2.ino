#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// L298N Hardware PWM Enable Pins (remove jumpers on ENA & ENB)
const int ENA = 3;   // Left motor speed (PWM ~)
const int ENB = 11;  // Right motor speed (PWM ~)

// L298N Direction Pins
const int IN1 = A1;  // Left Forward
const int IN2 = A2;  // Left Reverse
const int IN3 = A3;  // Right Forward
const int IN4 = A4;  // Right Reverse

// IR Sensor Digital Outputs (HIGH = White surface, LOW = Black line)
const int DIG_L = 2;
const int DIG_R = 12;

// Tuning Parameters (0 to 255 PWM)
int baseSpeed  = 150;  // ~60% cruise speed
int turnOuter  = 175;  // Outer wheel speed on gentle turn
int turnInner  = 40;   // Inner wheel speed on gentle turn
int pivotSpeed = 165;  // Reverse/pivot speed for sharp 45° corners

// State memory for sharp corner recovery
int lastDir = 0; // 0 = straight, -1 = last saw line on LEFT, 1 = last saw line on RIGHT
unsigned long lastLineSeenMs = 0; // last seen time
const unsigned long cornerMemoryMs = 350;  // How long to keep pivoting after losing tape

unsigned long lastLcdUpdate = 0; 

void setup() {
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
  lcd.print("Line Follower");
  lcd.setCursor(0, 1);
  lcd.print("Press SELECT...");

  while (analogRead(A0) > 800) {
    // Wait for SELECT button
  }

  for (int i = 3; i > 0; i--) {
    lcd.clear();
    lcd.print("Starting in: ");
    lcd.print(i);
    delay(1000);
  }
  lcd.clear();
}

void loop() {
  // Note: If your sensor outputs HIGH on black and LOW on white, invert these (!digitalRead)
  bool leftOnWhite  = (digitalRead(DIG_L) == HIGH);
  bool rightOnWhite = (digitalRead(DIG_R) == HIGH);
  unsigned long now = millis();

  if (leftOnWhite && rightOnWhite) {
    // Both sensors on white: either centered on tape OR just overshot a 45° corner
    if (lastDir != 0 && (now - lastLineSeenMs) < cornerMemoryMs) {
      if (lastDir == -1) {
        setMotors(-pivotSpeed, pivotSpeed);  // Hard pivot left
      } else {
        setMotors(pivotSpeed, -pivotSpeed);  // Hard pivot right
      }
    } else {
      lastDir = 0;
      setMotors(baseSpeed, baseSpeed);       // Centered cruise
    }
  }
  else if (!leftOnWhite && rightOnWhite) {
    // Left sensor hit black line -> steer left
    lastDir = -1;
    lastLineSeenMs = now;
    setMotors(turnInner, turnOuter);
  }
  else if (leftOnWhite && !rightOnWhite) {
    // Right sensor hit black line -> steer right
    lastDir = 1;
    lastLineSeenMs = now;
    setMotors(turnOuter, turnInner);
  }
  else {
    // Both sensors on black (cross-line / T-junction) -> drive straight through
    setMotors(baseSpeed, baseSpeed);
  }

  // Non-blocking LCD diagnostic update every 150ms
  if (now - lastLcdUpdate >= 150) {
    lcd.setCursor(0, 0);
    lcd.print("L:");
    lcd.print(leftOnWhite ? "W" : "B");
    lcd.print(" R:");
    lcd.print(rightOnWhite ? "W" : "B");
    lcd.print(" Dir:");
    if (lastDir == -1) lcd.print("L ");
    else if (lastDir == 1) lcd.print("R ");
    else lcd.print("C ");
    lastLcdUpdate = now;
  }
}

// Signed PWM motor helper (-255 to +255 per side)
void setMotors(int leftPwm, int rightPwm) {
  leftPwm  = constrain(leftPwm, -255, 255);
  rightPwm = constrain(rightPwm, -255, 255);

  if (leftPwm >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, leftPwm);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -leftPwm);
  }

  if (rightPwm >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, rightPwm);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -rightPwm);
  }
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}