#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- POLARITY & PINS (Swapped channels verified) ---
const bool LEFT_MOTOR_INVERT  = false; // Healthy channel (A3/2/11)
const bool RIGHT_MOTOR_INVERT = true;  // Dead half-bridge channel (A1/A2/3)
const bool SENSOR_ACTIVE_LOW  = true;  // LOW = black line, HIGH = white floor

const int IN1 = A3; // Left Dir 1 (Healthy)
const int IN2 = 2;  // Left Dir 2 (Healthy)
const int ENA = 11; // Left PWM

const int IN3 = A1; // Right Dir 1 (Dead half-bridge)
const int IN4 = A2; // Right Dir 2 (Working forward)
const int ENB = 3;  // Right PWM

const int DIG_L = 12;
const int DIG_R = 13;
const int ANA_L = A4;
const int ANA_R = A5;

// --- TRACK-TUNED SPEEDS ---
int baseSpeed    = 115;  // Controlled cruise speed
int pivotOuter   = 220;  // Higher torque to snap into 45/90 deg turns
int pivotLeftRev = -140; // Active reverse on healthy Left wheel
int testSpeed    = 220;  // Mode 2 bench test speed

// --- TURN PERSISTENCE & FINISH STOP ---
int lastDir = 0; // -1 = LEFT, 1 = RIGHT, 0 = straight
unsigned long lastLineSeenMs  = 0;
unsigned long allBlackStartMs = 0;
bool finished = false;

const unsigned long turnHoldMs   = 180; // W/W pivot persistence for 45/90 deg corners
const unsigned long finishHoldMs = 150; // Continuous B/B time to trigger finish stop

// --- ODOMETRY & UI ---
unsigned long runStartMs    = 0;
unsigned long lastStepMs    = 0;
unsigned long lastLcdUpdate = 0;
float distanceCm = 0.0;
const float speedCmPerSecAtFullPwm = 45.0;

int mode = 0; // 0 = Line Track, 1 = Bluetooth, 2 = Hardware Test

void setMotors(int leftSpeed, int rightSpeed) {
    // Hardware protection: clamp Right motor (A1/A2) to forward/brake only
    if (rightSpeed < 0) rightSpeed = 0;

    if (LEFT_MOTOR_INVERT)  leftSpeed  = -leftSpeed;
    if (RIGHT_MOTOR_INVERT) rightSpeed = -rightSpeed;

    leftSpeed  = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    // Left motor
    if (leftSpeed > 0) {
        digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
        analogWrite(ENA, leftSpeed);
    } else if (leftSpeed < 0) {
        digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
        analogWrite(ENA, -leftSpeed);
    } else {
        digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
        analogWrite(ENA, 0);
    }

    // Right motor
    if (rightSpeed > 0) {
        digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
        analogWrite(ENB, rightSpeed);
    } else if (rightSpeed < 0) {
        digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
        analogWrite(ENB, -rightSpeed);
    } else {
        digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
        analogWrite(ENB, 0);
    }
}

void stopMotors() {
    setMotors(0, 0);
}

void setup() {
    Serial.begin(9600);

    pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
    pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
    pinMode(DIG_L, INPUT); pinMode(DIG_R, INPUT);

    stopMotors();
    lcd.begin(16, 2);
    lcd.print("Line Follower");
    lcd.setCursor(0, 1);
    lcd.print("Zun Yi & Andy");
    delay(1000);

    lcd.clear();
    lcd.print("UP/DN:Mode SEL:Ok");

    while (true) {
        int btn = analogRead(A0);
        lcd.setCursor(0, 1);
        if (mode == 0)      lcd.print("1.Line Tracking ");
        else if (mode == 1) lcd.print("2.Bluetooth Ctrl");
        else                lcd.print("3.Hardware Test ");

        if (btn >= 70 && btn < 400) {
            mode = (mode + 1) % 3;
            delay(250);
        } else if (btn >= 620 && btn <= 880) {
            delay(200);
            break;
        }
    }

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
        // --- MODE 0: LINE TRACKING WITH FINISH STOP ---
        if (finished) {
            stopMotors();
            return;
        }

        int leftCmd = 0;
        int rightCmd = 0;

        if (leftBlack && rightBlack) {
            // B/B: start finish-line timer; keep pivoting/creeping until confirmed
            if (allBlackStartMs == 0) allBlackStartMs = now;

            if (now - allBlackStartMs >= finishHoldMs) {
                finished = true;
                stopMotors();
                lcd.setCursor(0, 1);
                lcd.print("FINISHED!       ");
                return;
            }

            lastLineSeenMs = now;
            if (lastDir == -1) {
                leftCmd = pivotLeftRev; rightCmd = pivotOuter;
            } else if (lastDir == 1) {
                leftCmd = pivotOuter;   rightCmd = 0;
            } else {
                leftCmd = baseSpeed;    rightCmd = baseSpeed;
            }
        } else {
            allBlackStartMs = 0; // Reset finish timer if either sensor sees white

            if (!leftBlack && !rightBlack) {
                // W/W: hold pivot to recover from 45/90 deg corners, then straighten
                if (lastDir != 0 && (now - lastLineSeenMs < turnHoldMs)) {
                    if (lastDir == -1) {
                        leftCmd = pivotLeftRev; rightCmd = pivotOuter;
                    } else {
                        leftCmd = pivotOuter;   rightCmd = 0;
                    }
                } else {
                    lastDir  = 0;
                    leftCmd  = baseSpeed;
                    rightCmd = baseSpeed;
                }
            } else if (leftBlack && !rightBlack) {
                // B/W -> Immediate Left pivot
                lastDir        = -1;
                lastLineSeenMs = now;
                leftCmd        = pivotLeftRev;
                rightCmd       = pivotOuter;
            } else {
                // W/B -> Immediate Right pivot
                lastDir        = 1;
                lastLineSeenMs = now;
                leftCmd        = pivotOuter;
                rightCmd       = 0;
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
            lcd.print(" D:");
            lcd.print((int)distanceCm);
            lcd.print("cm   ");

            lcd.setCursor(0, 1);
            lcd.print("L:");
            lcd.print(leftBlack ? "B" : "W");
            lcd.print(" R:");
            lcd.print(rightBlack ? "B" : "W");
            lcd.print(" D:");
            lcd.print(lastDir);
            lcd.print("    ");
        }

    } else if (mode == 1) {
        // --- MODE 1: BLUETOOTH CONTROL ---
        if (Serial.available() > 0) {
            char cmd = Serial.read();
            switch (cmd) {
                case 'F': case 'f': setMotors(baseSpeed, baseSpeed); break;
                case 'B': case 'b': setMotors(-baseSpeed, 0); break;
                case 'L': case 'l': setMotors(pivotLeftRev, pivotOuter); break;
                case 'R': case 'r': setMotors(pivotOuter, 0); break;
                case 'S': case 's': stopMotors(); break;
            }
        }

        if (now - lastLcdUpdate >= 250) {
            lastLcdUpdate = now;
            lcd.setCursor(0, 0);
            lcd.print("BT Mode Active  ");
            lcd.setCursor(0, 1);
            lcd.print("A4:"); lcd.print(rawL);
            lcd.print(" A5:"); lcd.print(rawR);
            lcd.print("    ");
        }

    } else {
        // --- MODE 2: BENCH HARDWARE TEST ---
        int btn = analogRead(A0);
        if (btn < 60)                        setMotors(0, testSpeed);          // RIGHT
        else if (btn >= 60 && btn < 210)     setMotors(testSpeed, testSpeed);  // UP
        else if (btn >= 210 && btn < 400)    setMotors(-testSpeed, 0);         // DOWN
        else if (btn >= 400 && btn < 620)    setMotors(testSpeed, 0);          // LEFT
        else                                 stopMotors();

        if (now - lastLcdUpdate >= 150) {
            lastLcdUpdate = now;
            lcd.setCursor(0, 0);
            lcd.print("B:"); lcd.print(btn);
            lcd.print(" L:"); lcd.print(leftBlack ? "B" : "W");
            lcd.print(" R:"); lcd.print(rightBlack ? "B" : "W");
            lcd.print("   ");

            lcd.setCursor(0, 1);
            lcd.print("A4:"); lcd.print(rawL);
            lcd.print(" A5:"); lcd.print(rawR);
            lcd.print("    ");
        }
    }
}