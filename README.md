# Arduino Line-Following Robot Car (EEEE1027, Group EA34)

Final code: `arduino-line-followernew/arduino-line-followernew.ino`

## Modes (selected on the LCD keypad)
1. Line tracking, with a 3 s stop at an estimated 340 cm
2. Ramp climb, 4 s stop and 360° turn
3. Bluetooth control (HC-05, 9600 baud: F, B, L, R, S)
4. Hardware test
5. Obstacle stop (15 cm)

## Pins
| Part | Pins |
|---|---|
| Motor driver (L298N) | ENA D11, IN1 A3, IN2 D2, ENB D3, IN3 A1, IN4 A2 |
| IR sensors | Left D12, right D13 |
| HC-SR04 | Trig A4, Echo A5 |
| MPU-6050 | SDA A4, SCL A5 |
| HC-05 | Hardware serial D0, D1 |
| LCD keypad shield | D4–D10, A0 |
