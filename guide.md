# FPGA Closed-Loop DC Motor Controller — Lab & Vivado Guide

This guide covers hardware hookup, Vivado project setup, staged verification, PID tuning, and troubleshooting for `motor_control_top` on a **Digilent Nexys A7**.

## 1. How the Design Operates
1. A slotted disc attached to the DC motor shaft interrupts an IR slot sensor as it turns.
2. `sensor_sync` and `edge_detector` bring the signal safely into the 100 MHz clock domain and emit one-cycle pulses on rising edges.
3. `rpm_meter` accumulates pulses over a 100 ms window and computes shaft speed in RPM.
4. In closed-loop mode (`BTND = 0`), `pid_controller` compares `setpoint_rpm` (`SW[11:0]`) against `measured_rpm` to produce a duty command; in manual mode (`BTND = 1`), `SW[11:0]` sets the duty directly.
5. `pwm_generator` outputs a 20 kHz PWM signal on `pwm_out` when `BTNU` is asserted, while `sevenseg_mux` and `telemetry_uart` display setpoint and measured RPM.

## 2. Materials Needed
- Digilent Nexys A7 board and USB cable
- IR slot sensor (3.3V-compatible output) and slotted shaft wheel
- Brushed DC motor and motor driver/H-bridge (such as `TB6612FNG`, `DRV8833`, `L293D`, or `L298N`)
- External DC power supply for the motor
- Jumper wires and common ground connections

## 3. Pre-Wiring Safety Rules
- Do **not** connect a DC motor directly to FPGA I/O pins.
- Ensure the IR sensor output is 3.3V-compatible (`LVCMOS33`).
- Tie **all grounds together**: Nexys A7 GND, IR sensor GND, motor driver GND, and external motor power supply GND.

## 4. Wiring (Pmod JA + TB6612FNG Channel A)
### IR Slot Sensor
- `VCC` -> Pmod `JA` `3.3V`
- `GND` -> Pmod `JA` `GND`
- `OUT` -> `JA1` (`C17`)

### Motor Driver (TB6612FNG Channel A)
- `PWMA` -> `JA2` (`D18`)
- `AIN1` -> `JA3` (`E18`)
- `AIN2` -> `GND`
- `STBY` -> `3.3V`
- `VCC` -> Pmod `JA` `3.3V`
- `GND` -> Pmod `JA` `GND`
- `VM` -> External motor supply `+`
- `AO1`, `AO2` -> Motor terminals

### Optional UART Telemetry
- `uart_txd` -> `D4` (115,200 baud, 8 data bits, no parity, 1 stop bit; output format `Sxxxx Rxxxx` in hex)

Because `AIN2` is tied low in this single-direction wiring, keep `SW[15] = 1` during motor operation.

## 5. Vivado Project Setup & Bitstream Generation
1. Launch **Vivado** and select **Create Project** -> **RTL Project**.
2. Add only [`rtl/motor_control.vhd`](../rtl/motor_control.vhd) and [`constraints/nexys_a7_motorcontrol.xdc`](../constraints/nexys_a7_motorcontrol.xdc).
3. Choose the **Nexys A7** target board/device and finish creating the project.
4. Set `motor_control_top` as the top-level module.
5. In `motor_control_top`, set `SENSOR_SLOTS_PER_REV` to match the slot count on your wheel (for example, `10` or `20`).
6. Run **Synthesis**, **Implementation**, and **Generate Bitstream**, then open **Hardware Manager**, auto-connect to the Nexys A7, and program the bitstream.

## 6. Staged Lab Verification
Start with external motor power off, `BTNU = 0`, `BTND = 1`, `SW[15] = 1`, and a low value on `SW[11:0]`, then apply motor power once programmed:
- **Stage 1 — Display & Switches:** With motor enable off, change `SW[11:0]` and confirm the upper four seven-segment digits reflect the switch value.
- **Stage 2 — Optical Sensor:** Spin the slotted wheel by hand and check that `LED0` tracks the sensor state, `LED1` pulses on edges, and the lower four digits update.
- **Stage 3 — Manual PWM:** With `BTND = 1`, set a small `SW[11:0]` value and press `BTNU` to verify smooth motor rotation and speed scaling with switch input.
- **Stage 4 — Closed-Loop Control:** Set `BTND = 0`, pick a target RPM on `SW[11:0]`, press `BTNU`, and verify `measured_rpm` converges toward the setpoint.

## 7. PID Tuning & Timing Defaults
- Defaults: `PWM_FREQ_HZ = 20_000` (20 kHz), `SPEED_WINDOW_MS = 100` (100 ms), `KP = 48`, `KI = 2`, `KD = 0`.
- To tune in `pid_controller`: start with `KI = 0` and `KD = 0`, raise `KP` until response is brisk without heavy oscillation, increment `KI` slightly if steady-state speed falls short of setpoint, and keep `KD = 0` unless overshoot needs damping. Rebuild the bitstream after editing generics.

## 8. Troubleshooting
- **No sensor activity:** Verify `3.3V` and `GND` on Pmod `JA`, `JA1` (`C17`) signal connection, wheel alignment, and sensor output polarity.
- **Motor does not spin:** Check external supply voltage, common ground, `STBY = 3.3V`, `AIN2 = GND`, and `JA2`/`JA3` connections to `PWMA`/`AIN1`.
- **Inaccurate RPM:** Verify `SENSOR_SLOTS_PER_REV`, check whether the wheel slips on the shaft, and confirm whether your sensor produces one pulse per slot.
- **Oscillation or board resets under load:** Lower `KP`/`KI`, strengthen common grounding and supply decoupling, separate motor leads from sensor lines, and verify driver flyback protection.