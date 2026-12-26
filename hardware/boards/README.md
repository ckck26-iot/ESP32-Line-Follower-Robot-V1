# Hand-soldered boards / Bo mạch chế tạo thủ công — Robot V1

These two assemblies were built on perfboard for the final V1 prototype. The photos are original project photographs. Both photo files are available in this directory.

## 1. Power board / Bo nguồn

<img src="power_board.png" width="450" alt="Power board">

Visible components include the LM2596-type buck module, capacitors, indicator LED, switch and screw terminals. The board integrates the power conversion and connection hardware. See [measured voltages](../MEASUREMENTS.md) for the project-level measurements. Exact component values and wiring must be checked against the actual assembly.

## 2. ESP32 control board / Bo điều khiển

<img src="esp32_control_board.png" width="450" alt="ESP32 control board">

The ESP32 DevKit V1 is mounted on perfboard with a buzzer, passive components and peripheral connections. It processes line sensor inputs and coordinates the motor driver, ultrasonic sensor, servo, OLED and audible indication. Refer to the original firmware and verified wiring for actual GPIO assignments.

## Fabrication notes / Ghi chú chế tạo

Both boards were hand-soldered. The photographs document integration and construction; they are not a substitute for an electrical schematic or electrical safety verification.


## 3. Line sensor array / Cụm 5 mắt HW-511

<p align="center"><img src="line_sensor_array.png" alt="Five HW-511 sensors on hand-soldered perfboard" width="650"></p>

Source: report Figure 8.

### Logic-level troubleshooting

The project report (Table 9) records the following before/after measurements:

| Measurement | Before | After |
| --- | ---: | ---: |
| Logic supply | 3.308 V | 3.28 V |
| LOW | 0.0826 V | 0.145 V |
| HIGH | 1.707 V | 3.205 V |

Five 10 kΩ pull-ups to 3.3 V were added. With the reported 3.28 V ESP32 supply and threshold assumptions (0.75 VDD and 0.25 VDD), the after-change static HIGH and LOW margins are 0.745 V and 0.675 V, respectively. This is static meter evidence, not oscilloscope timing or noise immunity validation. Verify the module output topology and supply before reproducing the modification.
