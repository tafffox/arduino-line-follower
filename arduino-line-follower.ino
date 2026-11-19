#include <LiquidCrystal.h>

// Initialize LCD display pins
LiquidCrystal lcd(8, 9, 4, 5, 6, 7); 

// --- QUICK POLARITY & DIRECTION CONFIG ---
const bool LEFT_MOTOR_INVERT  = true;  // Verified: true drives Left wheels forward
const bool RIGHT_MOTOR_INVERT = false; // Verified: false drives Right wheels forward
const bool SENSOR_ACTIVE_LOW  = true;  // Verified: LOW = black line, HIGH = white floor

// L298N Motor driver direction and PWM pins
const int IN1 = A1;  // Motor A (Left) Direction 1 (Dead half-bridge on current L298N)
const int IN2 = A2;  // Motor A (Left) Direction 2 (Working forward half-bridge)
const int IN3 = A3;  // Motor B (Right) Direction 1
const int IN4 = 2;   // Motor B (Right) Direction 2

const int ENA = 3;   // Left motor speed (PWM ~)
const int ENB = 11;  // Right motor speed (PWM ~)

// IR Sensor Digital & Analog Pins
const int DIG_L = 12;
const int DIG_R = 13;
const int ANA_L = A4;
const int ANA_R = A5;

// Track-tuned speed parameters (Brake-turn mode: inner wheel = 0, outer wheel boosted)
int baseSpeed      = 125;  // Cruise speed (prevents overshooting acute kinks)
int turnOuter      = 165;  // Outer wheel speed on sweeping U-curve
int turnInner      = 85;   // Inner wheel speed on gentle curves (>=85 avoids TT motor stall)
int pivotOuter     = 205;  // High outer-wheel torque while inner wheel brakes (0) on sharp corners
int fastPivotOuter = 235;  // Max outer-wheel torque when both sensors hit an acute apex

// Corner state memory
int lastDir = 0; // 0 = straight, -1 = last saw line on LEFT, 1 = last saw line on RIGHT
unsigned long lastLineSeenMs = 0;
const unsigned long cornerMemoryMs = 600; // Slightly longer window since inner wheel brakes at 0

// Odometry & UI timing
unsigned long runStartMs = 0;
unsigned long lastStepMs = 0;
float distanceCm = 0.0;
const float speedCmPerSecAtFullPwm = 45.0; // Calibrate over 100cm on track
unsigned long lastLcdUpdate = 0;

// Menu mode: 0 = Line Track, 1 = Bluetooth, 2 = Bench Hardware Test
int mode = 0; 

void setMotors(int leftSpeed, int rightSpeed) {
    // Temporary hardware protection: clamp Left motor to forward/brake only (>= 0)
    // Remove this line once the L298N module is replaced for Week 3
    if (leftSpeed < 0) leftSpeed = 0;

    if (LEFT_MOTOR_INVERT)  leftSpeed  = -leftSpeed;
    if (RIGHT_MOTOR_INVERT) rightSpeed = -rightSpeed;

    leftSpeed  = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    // Left motor (Motor A)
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

    // Right motor (Motor B)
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

void setup() {
    Serial.begin(9600); // HC-05 / HC-06 on D0 (RX) / D1 (TX)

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
    lcd.clear();
    lcd.print("Line Follower");
    lcd.setCursor(0, 1);
    lcd.print("Zun Yi & Andy");
    delay(1200);

    lcd.clear();
    lcd.print("UP/DN:Mode SEL:Ok");

    // 3-mode selector menu
    while (true) {
        int btn = analogRead(A0);
        lcd.setCursor(0, 1);
        if (mode == 0)      lcd.print("1.Line Tracking ");
        else if (mode == 1) lcd.print("2.Bluetooth Ctrl");
        else                lcd.print("3.Hardware Test ");

        if (btn >= 70 && btn < 400) { // UP or DOWN button
            mode = (mode + 1) % 3;
            delay(250);
        } else if (btn >= 580 && btn <= 850) { // SELECT button
            break;
        }
    }

    // Countdown only for active driving modes
    if (mode != 2) {
        for (int i = 3; i > 0; i--) {
            lcd.clear();
            lcd.print("Starting in: ");
            lcd.print(i);
            delay(1000);
        }
    }
    lcd.clear();
    runStartMs = millis();
    lastStepMs = runStartMs;
}

void loop() {
    unsigned long now = millis();
    float dt = (now - lastStepMs) / 1000.0;
    lastStepMs = now;

    int rawL = analogRead(ANA_L);
    int rawR = analogRead(ANA_R);
    bool leftBlack  = SENSOR_ACTIVE_LOW ? (digitalRead(DIG_L) == LOW) : (digitalRead(DIG_L) == HIGH);
    bool rightBlack = SENSOR_ACTIVE_LOW ? (digitalRead(DIG_R) == LOW) : (digitalRead(DIG_R) == HIGH);

    if (mode == 0) {
        // --- MODE 0: LINE TRACKING (Single-wheel brake pivot compatible) ---
        int leftCmd = 0;
        int rightCmd = 0;

        if (!leftBlack && !rightBlack) {
            // Both on white: check corner memory for acute switchback recovery
            if (lastDir != 0 && (now - lastLineSeenMs < cornerMemoryMs)) {
                if (lastDir == -1) {
                    // Sharp LEFT: brake Left wheel (0), drive Right wheel hard
                    leftCmd  = 0;
                    rightCmd = pivotOuter;
                } else {
                    // Sharp RIGHT: drive Left wheel hard, brake/reverse Right wheel
                    leftCmd  = pivotOuter;
                    rightCmd = 0;
                }
            } else {
                lastDir  = 0;
                leftCmd  = baseSpeed;
                rightCmd = baseSpeed;
            }
        } else if (leftBlack && !rightBlack) {
            // Line under LEFT sensor -> smooth differential turn LEFT
            lastDir        = -1;
            lastLineSeenMs = now;
            leftCmd        = turnInner;
            rightCmd       = turnOuter;
        } else if (!leftBlack && rightBlack) {
            // Line under RIGHT sensor -> smooth differential turn RIGHT
            lastDir        = 1;
            lastLineSeenMs = now;
            leftCmd        = turnOuter;
            rightCmd       = turnInner;
        } else {
            // Both on black (acute apex / T-junction / stop bar)
            if (lastDir == -1) {
                leftCmd  = 0;
                rightCmd = fastPivotOuter;
            } else if (lastDir == 1) {
                leftCmd  = fastPivotOuter;
                rightCmd = 0;
            } else {
                leftCmd  = 0;
                rightCmd = 0;
            }
        }

        setMotors(leftCmd, rightCmd);

        float avgForwardPwm = max(0, (leftCmd + rightCmd) / 2);
        distanceCm += (avgForwardPwm / 255.0) * speedCmPerSecAtFullPwm * dt;

        if (now - lastLcdUpdate >= 200) {
            lastLcdUpdate = now;
            float elapsedSec = (now - runStartMs) / 1000.0;

            lcd.setCursor(0, 0);
            lcd.print("T:");
            lcd.print(elapsedSec, 1);
            lcd.print("s D:");
            lcd.print((int)distanceCm);
            lcd.print("cm   ");

            lcd.setCursor(0, 1);
            lcd.print("L:");
            lcd.print(leftBlack ? "B" : "W");
            lcd.print("(");
            lcd.print(rawL);
            lcd.print(") R:");
            lcd.print(rightBlack ? "B" : "W");
            lcd.print("(");
            lcd.print(rawR);
            lcd.print(") ");
        }

    } else if (mode == 1) {
        // --- MODE 1: BLUETOOTH CONTROL ---
        if (Serial.available() > 0) {
            char cmd = Serial.read();
            switch (cmd) {
                case 'F': case 'f': setMotors(baseSpeed, baseSpeed); break;
                case 'B': case 'b': setMotors(0, -baseSpeed); break; // Right-wheel reverse swing
                case 'L': case 'l': setMotors(0, pivotOuter); break; // Left turn (brake left)
                case 'R': case 'r': setMotors(pivotOuter, 0); break; // Right turn (brake right)
                case 'S': case 's': stopMotors(); break;
            }
        }

        if (now - lastLcdUpdate >= 250) {
            lastLcdUpdate = now;
            lcd.setCursor(0, 0);
            lcd.print("BT Mode Active  ");
            lcd.setCursor(0, 1);
            lcd.print("A4:");
            lcd.print(rawL);
            lcd.print(" A5:");
            lcd.print(rawR);
            lcd.print("    ");
        }

    } else {
        // --- MODE 2: BENCH HARDWARE TEST (With 200ms voltage-droop latch) ---
        static unsigned long holdUntil = 0;
        static int latchedL = 0;
        static int latchedR = 0;

        int btn = analogRead(A0);
        if (btn < 60) {                         // RIGHT (measured 0) -> Right motor forward
            latchedL = 0;    latchedR = 180;  holdUntil = now + 200;
        } else if (btn >= 70 && btn < 210) {    // UP -> Both motors forward
            latchedL = 180;  latchedR = 180;  holdUntil = now + 200;
        } else if (btn >= 210 && btn < 400) {   // DOWN -> Right reverse (Left clamped to 0)
            latchedL = -180; latchedR = -180; holdUntil = now + 200;
        } else if (btn >= 400 && btn < 560) {   // LEFT (measured 481) -> Left motor forward
            latchedL = 180;  latchedR = 0;    holdUntil = now + 200;
        }

        if (now < holdUntil) {
            setMotors(latchedL, latchedR);
        } else {
            stopMotors();
        }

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
            lcd.print("A4:");
            lcd.print(rawL);
            lcd.print(" A5:");
            lcd.print(rawR);
            lcd.print("    ");
        }
    }
}