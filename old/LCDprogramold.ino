#include <LiquidCrystal.h>

// Initialize the LCD with the shield's hardwired pins
LiquidCrystal lcd(8, 9, 4, 5, 6, 7); //[cite: 6, 9]

// L298N Control Pins mapped entirely to the Analog pins for stable logic
const int IN1 = A1;  // Motor A (Left) Direction 1
const int IN2 = A2;  // Motor A (Left) Direction 2
const int IN3 = A3;  // Motor B (Right) Direction 1
const int IN4 = A4;  // Motor B (Right) Direction 2

// ==========================================
// INTUITIVE SPEED SETTINGS (0 to 100%)
// ==========================================
// Change these two numbers to adjust either side's speed or overall speed!
int leftSpeedPercent  = 65;  // Left motor speed (0% to 100%)
int rightSpeedPercent = 65; // Right motor speed (0% to 100%)

// Total duration of one software PWM cycle in milliseconds
const int pwmPeriodMs = 10; 
// ==========================================

void setup() {
  // Set up the motor logic pins as outputs
  pinMode(IN1, OUTPUT); //[cite: 6]
  pinMode(IN2, OUTPUT); //[cite: 6]
  pinMode(IN3, OUTPUT); //[cite: 6]
  pinMode(IN4, OUTPUT); //[cite: 6]

  stopMotors(); //[cite: 6]

  // Initialize the LCD screen
  lcd.begin(16, 2); //[cite: 6]
  lcd.clear(); //[cite: 6]
  lcd.setCursor(0, 0); //[cite: 6]
  lcd.print("Ready to Start"); //[cite: 6]
  lcd.setCursor(0, 1); //[cite: 6]
  lcd.print("Press SELECT..."); //[cite: 6]

  // Wait for the SELECT button to be pressed on the LCD shield (pin A0)
  while (analogRead(A0) > 800) { //[cite: 6]
    // Idle loop, wait for user to press the button
  }

  // 3-second countdown sequence
  for (int i = 3; i > 0; i--) { //[cite: 6]
    lcd.clear(); //[cite: 6]
    lcd.setCursor(0, 0); //[cite: 6]
    lcd.print("Starting in:"); //[cite: 6]
    lcd.setCursor(0, 1); //[cite: 6]
    lcd.print(i); //[cite: 6]
    delay(1000); //[cite: 6]
  }

  lcd.clear(); //[cite: 6]
  lcd.setCursor(0, 0); //[cite: 6]
  lcd.print("Moving Forward"); //[cite: 6]

  // Start the 10-second timer
  unsigned long startTime = millis(); //[cite: 4, 6]
  unsigned long lastDisplayUpdate = 0;

  while (millis() - startTime < 10000) { //[cite: 6]
    
    // 1. Constantly pulse the motors using your percentage settings
    driveStraightPulse(leftSpeedPercent, rightSpeedPercent);

    // 2. Update the LCD timer once per second
    if (millis() - lastDisplayUpdate >= 1000) {
      unsigned long elapsed = (millis() - startTime) / 1000; //[cite: 6]
      lcd.setCursor(0, 1); //[cite: 6]
      lcd.print("Time: "); //[cite: 6]
      lcd.print(elapsed + 1); //[cite: 6]
      lcd.print("s / 10s   "); //[cite: 6]
      lastDisplayUpdate = millis();
    }
  }

  // Stop the motors exactly after the 10 seconds are up
  stopMotors(); //[cite: 6]
  
  // Display final completion message
  lcd.clear(); //[cite: 6]
  lcd.setCursor(0, 0); //[cite: 6]
  lcd.print("Task Complete!"); //[cite: 6]
  lcd.setCursor(0, 1); //[cite: 6]
  lcd.print("Total: 10.0s"); //[cite: 6]
}

void loop() {
  // The challenge only runs once, so we leave the loop empty to stay stopped
} //[cite: 6]

// --- Custom Motor Functions ---

void driveStraightPulse(int leftPct, int rightPct) {
  // Constrain values to safe 0-100% limits
  leftPct = constrain(leftPct, 0, 100); //[cite: 2]
  rightPct = constrain(rightPct, 0, 100); //[cite: 2]

  // Step through the 10ms cycle, 1 millisecond at a time
  for (int step = 0; step < pwmPeriodMs; step++) {
    // Threshold out of 100 for this millisecond step (0, 10, 20... 90)
    int currentThreshold = step * (100 / pwmPeriodMs);

    // Control Left Motor (IN1 / IN2)
    if (currentThreshold < leftPct) {
      digitalWrite(IN1, HIGH); // Forward[cite: 3, 6]
      digitalWrite(IN2, LOW);  //[cite: 3, 6]
    } else {
      digitalWrite(IN1, LOW);  // Off[cite: 3, 6]
      digitalWrite(IN2, LOW);  //[cite: 3, 6]
    }

    // Control Right Motor (IN3 / IN4)
    if (currentThreshold < rightPct) {
      digitalWrite(IN3, HIGH); // Forward[cite: 3, 6]
      digitalWrite(IN4, LOW);  //[cite: 3, 6]
    } else {
      digitalWrite(IN3, LOW);  // Off[cite: 3, 6]
      digitalWrite(IN4, LOW);  //[cite: 3, 6]
    }

    // Wait 1 millisecond per step
    delay(1); //[cite: 4]
  }
}

void stopMotors() {
  // Setting all logic inputs to LOW brakes the motors
  digitalWrite(IN1, LOW); //[cite: 3, 6]
  digitalWrite(IN2, LOW); //[cite: 3, 6]
  digitalWrite(IN3, LOW); //[cite: 3, 6]
  digitalWrite(IN4, LOW); //[cite: 3, 6]
}