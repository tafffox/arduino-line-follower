#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- POLARITY & PINS (Swapped channels verified) ---
const bool LEFT_MOTOR_INVERT        = false; // Healthy channel (A3/2/11)
const bool RIGHT_MOTOR_INVERT       = true;  // Dead half-bridge channel (A1/A2/3)
const bool LEFT_SENSOR_ACTIVE_LOW   = false; // Commercial TCRT5000 (HIGH = black, LOW = white)
const bool RIGHT_SENSOR_ACTIVE_LOW  = true;  // Veroboard sensor (LOW = black, HIGH = white)

const int IN1 = A3; // Left Dir 1 (Healthy)
const int IN2 = 2;  // Left Dir 2 (Healthy)
const int ENA = 11; // Left PWM

const int IN3 = A1; // Right Dir 1 (Dead half-bridge)
const int IN4 = A2; // Right Dir 2 (Working forward)
const int ENB = 3;  // Right PWM

const int DIG_L = 12;
const int DIG_R = 13;

// --- TRACK-TUNED SPEEDS ---
int kickSpeed     = 175;  // Brief burst to break static friction
int baseSpeed     = 100;   // Slower, steadier cruise once rolling
int gentleOuter   = 175;  // Snappy alignment after pivot
int gentleLeftRev = 0;    // Brake on left alignment
int pivotOuter    = 255;  // Full torque to overcome friction on 90 deg pivot
int pivotLeftRev  = -160;    // Brake on left 90 deg pivot
int testSpeed     = 220;

// --- TURN PERSISTENCE & FINISH STOP ---
int lastDir     = 0; // -1 = LEFT, 1 = RIGHT, 0 = straight
bool sharp90    = false;
bool recovering = false;
bool finished   = false;
unsigned long blackStartMs    = 0;
unsigned long lastLineSeenMs  = 0;
unsigned long allBlackStartMs = 0;
unsigned long straightStartMs = 0;

const unsigned long kickMs         = 50;   // Duration of fast kick-start on straights
const unsigned long normalHoldMs   = 2000;    // Stops holding normal turns past the tape
const unsigned long sharp90HoldMs  = 1200; // Long W/W pivot for 90 deg turns
const unsigned long sharpTriggerMs = 99999;   // Single-sensor time to arm 90 deg mode
const unsigned long finishHoldMs   = 200;   // Continuous B/B time to trigger finish stop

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

    bool leftBlack  = LEFT_SENSOR_ACTIVE_LOW  ? (digitalRead(DIG_L) == LOW) : (digitalRead(DIG_L) == HIGH);
    bool rightBlack = RIGHT_SENSOR_ACTIVE_LOW ? (digitalRead(DIG_R) == LOW) : (digitalRead(DIG_R) == HIGH);

    if (mode == 0) {
        // --- MODE 0: SMOOTH TRACKING + KICK-START + 90-DEG RECOVERY + FINISH STOP ---
        if (finished) {
            stopMotors();
            return;
        }

        int leftCmd = 0;
        int rightCmd = 0;

        if (leftBlack && rightBlack) {
            straightStartMs = 0;
            if (allBlackStartMs == 0) allBlackStartMs = now;

            if (now - allBlackStartMs >= finishHoldMs) {
                finished = true;
                stopMotors();
                lcd.setCursor(0, 1);
                lcd.print("FINISHED!       ");
                return;
            }

            leftCmd  = 70;
            rightCmd = 70;
        } else {
            allBlackStartMs = 0;

            if (!leftBlack && !rightBlack) {
                blackStartMs = 0;
                unsigned long holdLimit = sharp90 ? sharp90HoldMs : normalHoldMs;

                if (lastDir != 0 && (now - lastLineSeenMs < holdLimit)) {
                    straightStartMs = 0;
                    if (sharp90) {
                        recovering = true;
                        if (lastDir == -1) {
                            leftCmd = pivotLeftRev; rightCmd = pivotOuter;
                        } else {
                            leftCmd = pivotOuter;   rightCmd = 0;
                        }
                    } else {
                        if (lastDir == -1) {
                            leftCmd = gentleLeftRev; rightCmd = gentleOuter;
                        } else {
                            leftCmd = gentleOuter;   rightCmd = 0;
                        }
                    }
                } else {
                    lastDir    = 0;
                    sharp90    = false;
                    recovering = false;
                    if (straightStartMs == 0) straightStartMs = now;
                    int spd  = (now - straightStartMs < kickMs) ? kickSpeed : baseSpeed;
                    leftCmd  = spd;
                    rightCmd = spd;
                }

            } else if (leftBlack && !rightBlack) {
                straightStartMs = 0;
                if (recovering) {
                    sharp90      = false;
                    recovering   = false;
                    blackStartMs = now;
                }
                if (lastDir != -1) {
                    lastDir      = -1;
                    blackStartMs = now;
                    sharp90      = false;
                } else if (now - blackStartMs >= sharpTriggerMs) {
                    sharp90 = true;
                }
                lastLineSeenMs = now;

                if (sharp90) {
                    leftCmd = pivotLeftRev;  rightCmd = pivotOuter;
                } else {
                    leftCmd = gentleLeftRev; rightCmd = gentleOuter;
                }

            } else {
                straightStartMs = 0;
                if (recovering) {
                    sharp90      = false;
                    recovering   = false;
                    blackStartMs = now;
                }
                if (lastDir != 1) {
                    lastDir      = 1;
                    blackStartMs = now;
                    sharp90      = false;
                } else if (now - blackStartMs >= sharpTriggerMs) {
                    sharp90 = true;
                }
                lastLineSeenMs = now;

                if (sharp90) {
                    leftCmd = pivotOuter;  rightCmd = 0;
                } else {
                    leftCmd = gentleOuter; rightCmd = 0;
                }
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
            lcd.print("s");
            lcd.print(" D:");
            lcd.print((int)distanceCm);
            lcd.print("cm");
            lcd.print(sharp90 ? " 90" : "   ");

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
            lcd.print("L:"); lcd.print(leftBlack ? "B" : "W");
            lcd.print(" R:"); lcd.print(rightBlack ? "B" : "W");
            lcd.print("        ");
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
            lcd.print("Digital Mode    ");
        }
    }
}