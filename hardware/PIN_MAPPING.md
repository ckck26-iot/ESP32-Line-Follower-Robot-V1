# GPIO mapping — Robot V1

Extracted from both original firmware projects. Verify against physical wiring before powering hardware.

| Signal | ESP32 GPIO |
| --- | ---: |
| OLED SDA | 21 |
| OLED SCL | 22 |
| HC-SR04 TRIG | 4 |
| HC-SR04 ECHO | 16 |
| SG90 signal | 18 |
| Buzzer | 23 |
| Line S1 | 36 |
| Line S2 | 39 |
| Line S3 | 34 |
| Line S4 | 35 |
| Line S5 | 32 |
| L298N ENA | 25 |
| L298N IN1 | 26 |
| L298N IN2 | 27 |
| L298N IN3 | 13 |
| L298N IN4 | 33 |
| L298N ENB | 14 |

Line active level: HIGH. OLED address: 0x3C. GPIO 34–39 are input-only and need external bias where appropriate. Do not apply 5 V directly to GPIO. Verify HC-SR04 Echo and sensor level shifting, and common ground. This table is not an electrically verified schematic.
