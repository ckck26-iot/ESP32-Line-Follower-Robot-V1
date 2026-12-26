# Hand-soldered boards / Bo mạch chế tạo thủ công — Robot V1

These two assemblies were built on perfboard for the final V1 prototype. The photos are original project photographs; image files are pending upload.

## 1. Power board / Bo nguồn

<img src="power_board.png" width="450" alt="Power board — photo pending upload">

Visible components include the LM2596-type buck module, capacitors, indicator LED, switch and screw terminals. The board integrates the power conversion and connection hardware. See [measured voltages](../MEASUREMENTS.md) for the project-level measurements. Exact component values and wiring must be checked against the actual assembly.

## 2. ESP32 control board / Bo điều khiển

<img src="esp32_control_board.png" width="450" alt="ESP32 control board — photo pending upload">

The ESP32 DevKit V1 is mounted on perfboard with a buzzer, passive components and peripheral connections. It processes line sensor inputs and coordinates the motor driver, ultrasonic sensor, servo, OLED and audible indication. Refer to the original firmware and verified wiring for actual GPIO assignments.

## Fabrication notes / Ghi chú chế tạo

Both boards were hand-soldered. The photographs document integration and construction; they are not a substitute for an electrical schematic or electrical safety verification.

