# Suction controller completeness review ? 2026-10-03

Verdict: functional prototype specification, not a complete production contract.

## Outstanding decisions and defects

- Solenoid topology conflicts: the contract defines HIGH/open as vent/release, but its bench checkout calls open suction-enabled; PIDRUN/FFPID/FFSWEEP default open. Confirm the actual pneumatic plumbing before defining acceptance behavior.
- Release completion is time-based fallback: after 1500 ms, RELEASE_DONE asserts even above 2 kPa. Decide whether this is acceptable or must instead be a release fault.
- Request inputs use INPUT without internal bias. The contract permits disconnected D4/D5 for bench work, which can cause spurious automatic requests unless external pulldowns are installed. Specify these as required for automatic operation.
- No sensor-disconnect/range fault: ADC readings are clamped into 0?50 kPa. A low/shorted sensor signal can look like strong vacuum and falsely assert VAC_GOOD.
- HOLD deasserts VAC_GOOD when vacuum falls, but has no recovery timeout or latched lost-part fault. Define Marlin's response and timeout.
- Manual/autotune/sweep/PIDRUN bypass hardware release priority. Release can also move FAULT into RELEASE and then IDLE. Define the scope of release priority and fault latching.
- Numeric commands use atof without complete validation; invalid values are treated as zero and nonfinite values are not rejected. An overlong serial line resets the buffer and can execute its remaining suffix.
- OLED availability is assumed rather than detected; missing or stuck I2C behavior and maximum control-loop delay are unspecified.
- Final hardware items remain explicitly open: pump/stall current, solenoid ratings, supply selection, cable lengths, USB power sharing, and SKR pullups. No final BOM, schematic/layout approval, or measured calibration is supplied here.
- Acceptance criteria remain to be written and measured: request timing, vacuum settling/stability, vacuum loss, failed venting, disconnected sensor, reset/power loss, and electrical status levels.

## Final implementation and validation

- Corrected the display to the user's HiLetgo 0.49-inch SSD1306 64x32 panel. Uses U8X8_SSD1306_64X32_1F_HW_I2C for 32-row multiplex and explicitly selects page addressing (0x20/0x02) to match U8x8 tile writes.
- All display pages fit eight columns and four rows. Pot movement wakes a live setpoint screen with the value on the first line and kPa on the second. SCREEN POT opens it directly; STATUS reports screen mode (0 off, 1 stats, 2 setpoint).
- Refreshes every 100 ms without blanking before each redraw. Full clearing occurs only on page changes. Pot readings use approximately 80 ms smoothing and 0.2 kPa display hysteresis; the 10-second control-setpoint confirmation delay remains.
- Original firmware exceeded Nano flash and static RAM. Sensor history now stores exact eight-sample ADC sums; sweep PWM is derived from point index; sweep vacuum is stored at 0.01 kPa resolution. Display literals/format strings reside in flash; HELP and errors are shorter.

Final compile passed with arduino:avr:nano:cpu=atmega328, Arduino AVR core 1.8.8, PID 1.2.0, and U8g2 2.35.30: 30,536 bytes flash and 1,674 bytes static RAM, leaving 374 bytes for stack/local variables. Compiler still warns of low memory; sustained runtime stack margin remains unmeasured.

Uploaded to COM7 with flash verification using the modern ATmega328P bootloader. Serial STATUS/SENSOR and SCREEN POT responded at 115200 baud; the OLED acknowledged I2C address 0x3c. Board checks reported IDLE, pump off, no fault. User confirmed the corrected physical display looks good. This does not close the pneumatic/electrical acceptance items above.
