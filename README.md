# arduino-line-follower code

**1. LCD & Keypad UI**

* **Pins:** `D8`, `D9`, `D4–D7`, `D10` (LCD); `A0` (5-button ladder)


* **Function:** Reads button presses for menu/start and updates live telemetry without `lcd.clear()` flicker.

**2. Motor Driver (`setMotors`)**

* **Pins:** `D3` (`ENA`), `D11` (`ENB`), `A1` (`IN1`), `A2` (`IN2`), `A3` (`IN3`), `D2` (`IN4`)


* **Function:** Drives left/right motors using signed hardware PWM (`-255` to `+255`).

**3. Non-Blocking Scheduler & Distance**

* **Pins:** None (internal `millis()`)
* **Function:** Runs control loops without `delay()` stalls and integrates calibrated speed over time to calculate distance in `cm`.



**4. IR Line Following & Corner Memory (Week 2)**

* **Pins:** `D12` (`DIG_L`), `D13` (`DIG_R`)


* **Function:** Reads comparator line states, steers via differential wheel speeds, and latches `lastDir` with a timeout to recover sharp $45^\circ$ corners.



**5. Timed Distance Stop (Week 3, Task I)**

* **Pins:** None (internal `millis()` + Distance)
* **Function:** Halts the robot for `2 s` (odd group) or `3 s` (even group) after traveling `X0 cm` post-ramp, displays time/distance, then resumes.



**6. Ramp Angle & $360^\circ$ Spin (Week 3, Task II)**

* **Pins:** `A4` (`SDA`), `A5` (`SCL`)


* **Function:** Reads `MPU-6050` accelerometer pitch for LCD display, detects the ramp top, pauses `4 s`, and uses the gyro to rotate $360^\circ$.



**7. Ultrasonic Obstacle Avoidance (Week 3, Task III)**

* **Pins:** 2 spare I/O pins (`TRIG`, `ECHO`)


* **Function:** Measures obstacle distance with a timeout-capped `pulseIn()` and stops or reroutes when too close.



**8. Bluetooth Remote Control (Week 3, Task IV)**

* **Pins:** `D0` (`RX`), `D1` (`TX` via `3.3 V` divider)


* **Function:** Reads `9600`-baud serial characters from `HC-05` to switch between autonomous line-following and manual phone driving.

Day 1 Project week 2:
Reworked to be SUV with higher ground clearance
Day 2 Project week 2:
Refined Arduino connections, using PWM and ENA ENB instead of pulsing motor ON/OFF
Day 3 Project week 2:
Fixed Arduino connections to correct pins for the passthrough, only D etc pins are passed through