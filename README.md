

> **Coursework Archive:** Completed in **May 2026** for a **Digital System Design Lab** course and published here later as part of my engineering portfolio.

An RTL implementation of a closed-loop DC motor speed controller written in VHDL for the **Digilent Nexys A7** FPGA. It synchronizes and edge-detects IR slot sensor pulses, calculates RPM over a 100 ms window, regulates speed using a discrete-time PID block driving a 20 kHz PWM output, multiplexes target and measured RPM onto the 8-digit seven-segment display, and transmits ASCII telemetry over UART at 115,200 baud.

- **Full Lab & Vivado Walkthrough:** [`docs/LAB_GUIDE.md`](docs/LAB_GUIDE.md)
- **RTL Source:** [`rtl/motor_control.vhd`](rtl/motor_control.vhd)
- **Constraints:** [`constraints/nexys_a7_motorcontrol.xdc`](constraints/nexys_a7_motorcontrol.xdc)

## RTL Sub-Modules
`IR Slot Sensor -> sensor_sync -> edge_detector -> rpm_meter -> pid_controller -> pwm_generator -> Motor Driver -> DC Motor`

- **`sensor_sync`**: Two-stage synchronizer for the asynchronous `sensor_in` signal
- **`edge_detector`**: Outputs a single-cycle rising-edge pulse on synchronized transitions
- **`rpm_meter`**: Counts pulses over a 100 ms window (`SPEED_WINDOW_MS`) and converts them to RPM
- **`pid_controller`**: Discrete-time PID block (`KP = 48, KI = 2, KD = 0`) with bounded integral windup
- **`pwm_generator`**: Produces a 20 kHz (`PWM_FREQ_HZ`) PWM waveform from the active 16-bit duty value
- **`sevenseg_mux`**: Drives all eight Nexys A7 seven-segment digits (`upper_value` = setpoint, `lower_value` = measured RPM)
- **`telemetry_uart` & `uart_tx`**: Emits `Sxxxx Rxxxx\r\n` frames at 115,200 baud (8N1) on `uart_txd` (`D4`)

## Hardware & Switch Mapping
> **Safety Note:** Never drive a DC motor directly from FPGA pins. Use an external motor supply through a motor driver, keep sensor signals 3.3V-compatible, and tie all grounds together.

- **Pmod JA:** `sensor_in` -> `JA1 (C17)`, `pwm_out` -> `JA2 (D18)`, `dir_out` -> `JA3 (E18)`, plus `3.3V` and `GND`
- **Controls:** `SW[11:0]` setpoint/manual duty, `SW[15]` direction (`1` for single-direction TB6612FNG wiring below), `BTNU` motor enable, `BTND` manual mode (`0` = closed-loop), `BTNC` reset
- **LEDs:** `LED0` synced sensor, `LED1` edge pulse, `LED2` sample tick, `LED3` enable, `LED4` manual mode, `LED5` direction, `LED6` PWM state, `LED7` error sign bit, `LED[15:8]` top 8 duty bits

## Vivado Build Summary
1. Create an RTL project for the **Nexys A7**, add `rtl/motor_control.vhd` and `constraints/nexys_a7_motorcontrol.xdc`, and set `motor_control_top` as top.
2. Adjust `SENSOR_SLOTS_PER_REV` in `motor_control_top` to match your encoder wheel.
3. Run **Synthesis**, **Implementation**, and **Generate Bitstream**, then program via Hardware Manager.
