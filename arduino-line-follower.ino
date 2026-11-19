#include <LiquidCrystal.h>

// Initialize LCD display pins
LiquidCrystal lcd(8, 9, 4, 5, 6, 7); 

// L298N Motor driver direction and PWM function
const int IN1 = A1;  // Motor A (Left) Direction 1
const int IN2 = A2;  // Motor A (Left) Direction 2
const int IN3 = A3;  // Motor B (Right) Direction 1
const int IN4 = 2;   // Motor B (Right) Direction 2

const int ENA = 3;   // Left motor speed (PWM ~)
const int ENB = 11;  // Right motor speed (PWM ~)

// IR Sensor Digital Output (white=HIGH, black=LOW, reflected light triggers it)
const int DIG_L = 12;
const int DIG_R = 13;

// IR Sensor Analog Output (A0=LCD buttons, A1-A3=L298N, so use A4 & A5)
const int ANA_L = A4;
const int ANA_R = A5;

// Speed tuning parameters for PWM
int baseSpeed      = 150;  // ~60% cruise speed
int turnOuter      = 175;  // Outer wheel speed on gentle turn
int turnInner      = 40;   // Inner wheel speed on gentle turn
int pivotSpeed     = 165;  // Reverse/pivot speed for 45 degree corners
int fastPivotSpeed = 255;  // Reverse/pivot speed for 90 degree corners or 360 degrees

// State memory, for recovery from losing line on sharp corners
int lastDir = 0; // 0 = straight, -1 = last saw line on LEFT, 1 = last saw line on RIGHT
unsigned long lastLineSeenMs = 0;         // last seen time
const unsigned long cornerMemoryMs = 350; // How long to keep pivoting after losing tape

// Speed/distance tracking 
unsigned long runStartMs = 0;
unsigned long lastStepMs = 0;
float distanceCm = 0.0;
const float speedCmPerSecAtFullPwm = 45.0; // Calibrate on track: cm/s at PWM 255

unsigned long lastLcdUpdate = 0;

// Robot Car mode switch
int mode = 0; // 0 = Line Track, 1 = Bluetooth

void setMotors(int leftSpeed, int rightSpeed) {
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
    Serial.begin(9600); // HC-05 / HC-06 Bluetooth module on D0 (RX) / D1 (TX)

    // Pin mode for motors, PWM, digital outputs
    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    pinMode(DIG_L, INPUT);
    pinMode(DIG_R, INPUT);

    // LCD begin
    stopMotors();
    lcd.begin(16, 2);
    lcd.clear();
    lcd.print("Line Follower");
    lcd.setCursor(0, 1);
    lcd.print("Zun Yi & Andy");
    delay(1500);

    lcd.clear();
    lcd.print("UP/DN:Mode SEL:Ok");

    // Mode switcher menu, to add more modes, change % 2 to % N
    while (true) {
        int btn = analogRead(A0);
        lcd.setCursor(0, 1);
        if (mode == 0) lcd.print("1.Line Tracking ");
        else           lcd.print("2.Bluetooth Ctrl");

        if (btn >= 60 && btn < 400) { // UP or DOWN button
            mode = (mode + 1) % 2;
            delay(250);
        } else if (btn >= 600 && btn <= 800) { // SELECT button
            break;
        }
    }

    // 3-second countdown before executing program
    for (int i = 3; i > 0; i--) {
        lcd.clear();
        lcd.print("Starting in: ");
        lcd.print(i);
        delay(1000);
    }
    lcd.clear();
    runStartMs = millis();
    lastStepMs = runStartMs;
}

void loop() {
    unsigned long now = millis();
    float dt = (now - lastStepMs) / 1000.0;
    lastStepMs = now;

    // Read raw analog photodiode values (available on LCD / Serial for demo)
    int rawL = analogRead(ANA_L);
    int rawR = analogRead(ANA_R);

    if (mode == 0) {
        // 1. Read IR digital sensors (HIGH = white surface, LOW = black line)
        bool leftBlack  = (digitalRead(DIG_L) == LOW);
        bool rightBlack = (digitalRead(DIG_R) == LOW);

        int leftCmd = 0;
        int rightCmd = 0;

        if (!leftBlack && !rightBlack) {
            // Straddling black line on white floor -> check corner memory first
            if (lastDir != 0 && (now - lastLineSeenMs < cornerMemoryMs)) {
                if (lastDir == -1) {
                    leftCmd  = -pivotSpeed;
                    rightCmd = turnOuter;
                } else {
                    leftCmd  = turnOuter;
                    rightCmd = -pivotSpeed;
                }
            } else {
                lastDir  = 0;
                leftCmd  = baseSpeed;
                rightCmd = baseSpeed;
            }
        } else if (leftBlack && !rightBlack) {
            // Line drifted under LEFT sensor -> turn LEFT
            lastDir        = -1;
            lastLineSeenMs = now;
            leftCmd        = -pivotSpeed;
            rightCmd       = turnOuter;
        } else if (!leftBlack && rightBlack) {
            // Line drifted under RIGHT sensor -> turn RIGHT
            lastDir        = 1;
            lastLineSeenMs = now;
            leftCmd        = turnOuter;
            rightCmd       = -pivotSpeed;
        } else {
            // Both sensors on black (T-junction / stop bar / sharp 90-deg corner)
            if (lastDir == -1) {
                leftCmd  = -fastPivotSpeed;
                rightCmd = fastPivotSpeed