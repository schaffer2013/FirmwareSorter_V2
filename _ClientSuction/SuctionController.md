# Client Suction Controller

This board is an Arduino Nano based suction controller for a pick head. It accepts a 12-24 V load supply for a vacuum pump and a vent/release solenoid, reads an MPXV5050VC6T1 analog vacuum sensor, reads a potentiometer as the default vacuum setpoint, and talks to the Marlin/SKR controller through a simple 4-signal plus ground interface.

The main operating rule is: Marlin asks for pick or release, and the Nano performs the pneumatic action and reports completion. USB Serial on the Nano is also available for bench testing, status, temporary serial setpoints, PID tuning, and autotune.

## Firmware Dependency

The sketch uses the Arduino PID Library by Brett Beauregard and the U8g2 display library for the SSD1306 text screen. Install them in Arduino IDE with Library Manager as `PID` / `PID_v1` and `U8g2`, or install the PID library from `https://github.com/br3ttb/Arduino-PID-Library` before compiling [SuctionController.ino](SuctionController.ino).

Persistent tuning defaults are near the top of [SuctionController.ino](SuctionController/SuctionController.ino): edit `DEFAULT_PID_KP`, `DEFAULT_PID_KI`, `DEFAULT_PID_KD`, `DEFAULT_FEEDFORWARD_ENABLED`, `DEFAULT_FEEDFORWARD_M`, `DEFAULT_FEEDFORWARD_B`, and `DEFAULT_PIDRUN_FEEDFORWARD_TRIM_PWM`, then re-upload the sketch. Serial `PID`, `FEEDFORWARD`, and `PIDRUN` commands still override these values in RAM until reset.

The autotune routine in this sketch is a local Serial-only relay test. It estimates gains, then applies them to Brett Beauregard's `PID` object with `SetTunings()`. After a successful autotune, the firmware prints a recordable line in this format:

```text
AUTOTUNE_GAINS kp=<value> ki=<value> kd=<value> ku=<value> pu_s=<value>
```

Gains and serial setpoint source are RAM-only in this first version; a power cycle returns the controller to potentiometer setpoint control.

## Control Interfaces

### Baseline Marlin Handshake

Use these four logic signals plus a shared ground. The signal names are the firmware names and should also be used as PCB net labels.

| Signal | Direction | Nano Pin | Electrical Behavior | Purpose |
| --- | --- | --- | --- | --- |
| `PICK_REQUEST` | Marlin/SKR to Nano | D4 | 3.3 V or 5 V logic input, external 10 k pulldown to ground recommended | Marlin requests vacuum pick |
| `RELEASE_REQUEST` | Marlin/SKR to Nano | D5 | 3.3 V or 5 V logic input, external 10 k pulldown to ground recommended | Marlin requests part release |
| `VAC_GOOD` | Nano to Marlin/SKR | D6 | Active-low open-drain/open-collector only | Nano reports vacuum is sufficient |
| `RELEASE_DONE` | Nano to Marlin/SKR | D7 | Active-low open-drain/open-collector only | Nano reports release is complete |
| `GND` | Shared | GND | Common reference | Required for all logic signals |

Important: `VAC_GOOD` and `RELEASE_DONE` must not drive 5 V into the SKR/Marlin input pins. The firmware emulates open drain by making D6/D7 either `OUTPUT LOW` or high-impedance `INPUT`. The PCB should still include pullups to the Marlin/SKR input voltage, typically 3.3 V, or rely only on confirmed internal pullups on the receiving board. Do not add pullups to 5 V on these two status lines unless the receiving input is explicitly 5 V tolerant.

The documented Marlin-side baseline from the existing SortingMachineArray notes is:

| Marlin/SKR Signal | Example SKR Pin | Nano Signal |
| --- | --- | --- |
| EXP1-7 / `P1_22` | Pick request output | D4 `PICK_REQUEST` |
| EXP1-8 / `P1_23` | Release request output | D5 `RELEASE_REQUEST` |
| E0DET / `P1_26` | Vacuum-good input, active low | D6 `VAC_GOOD` |
| E1DET / `P1_25` | Release-done input, active low | D7 `RELEASE_DONE` |
| EXP1-9 or other signal ground | Common ground | Nano GND |

### Nano Pin Map

| Nano Pin | Net Name | Function |
| --- | --- | --- |
| D3 | `SOLENOID_DRV` | Digital output to solenoid MOSFET gate driver path. HIGH opens the vent/release solenoid. |
| D4 | `PICK_REQUEST` | Input from Marlin/SKR. |
| D5 | `RELEASE_REQUEST` | Input from Marlin/SKR. |
| D6 | `VAC_GOOD` | Active-low open-drain status output to Marlin/SKR. |
| D7 | `RELEASE_DONE` | Active-low open-drain status output to Marlin/SKR. |
| D9 | `PUMP_PWM` | PWM output to pump MOSFET gate driver path. |
| A0 | `VAC_SENSOR` | Analog input from MPXV5050VC6T1 output. |
| A1 | `SETPOINT_POT` | Potentiometer wiper for the default vacuum setpoint. |
| A4 / SDA | `OLED_SDA` | SSD1306 I2C data. |
| A5 / SCL | `OLED_SCL` | SSD1306 I2C clock. |
| 5V | `+5V_LOGIC` | Regulated 5 V for Nano and sensor. |
| GND | `GND` | Logic and load supply common. |

USB Serial is optional. The hardware handshake must work without a USB cable or Serial host attached.

### Current Bench Wiring With XY-MOS Modules

This is the minimal serial-tuning setup when the pump and solenoid are each driven by an XY-MOS module. Module labels vary; treat `PWM`, `SIG`, and `IN` as the control input, and treat `OUT` or `LOAD` terminals as the switched load output.

Common grounds:

```text
Nano GND -> pump XY-MOS signal GND
Nano GND -> solenoid XY-MOS signal GND
Nano GND -> load power supply negative
Nano GND -> pressure sensor GND
```

Pressure sensor:

```text
MPXV5050 Vs   -> Nano 5V
MPXV5050 GND  -> Nano GND
MPXV5050 Vout -> Nano A0
```

Pump XY-MOS module:

```text
Load power supply + -> pump XY-MOS V+ / DC+
Load power supply - -> pump XY-MOS V- / DC-
Pump +              -> pump XY-MOS OUT+ / LOAD+
Pump -              -> pump XY-MOS OUT- / LOAD-
Nano D9             -> pump XY-MOS PWM / SIG / IN
Nano GND            -> pump XY-MOS GND
```

Solenoid XY-MOS module:

```text
Load power supply + -> solenoid XY-MOS V+ / DC+
Load power supply - -> solenoid XY-MOS V- / DC-
Solenoid +          -> solenoid XY-MOS OUT+ / LOAD+
Solenoid -          -> solenoid XY-MOS OUT- / LOAD-
Nano D3             -> solenoid XY-MOS PWM / SIG / IN
Nano GND            -> solenoid XY-MOS GND
```

If the XY-MOS signal header has a `VCC` pin, connect it to Nano 5V only if the specific module requires logic-side power. The control signal still needs a shared ground either way.

With only one flyback diode available, place it across the solenoid coil:

```text
Diode cathode / stripe side -> solenoid +
Diode anode / non-stripe    -> solenoid -
```

For serial-only tuning, these pins can remain disconnected:

```text
A1 setpoint potentiometer
D4 pick request
D5 release request
D6 vacuum good
D7 release done
```

## Pneumatic Behavior

### Pick

1. Marlin asserts `PICK_REQUEST`.
2. Nano closes the vent solenoid.
3. Nano runs the pump using PWM control through Brett Beauregard's PID library.
4. Nano reads `VAC_SENSOR`, calculates vacuum, and controls the pump toward the selected setpoint.
5. When measured vacuum reaches the setpoint band, Nano asserts `VAC_GOOD` active low.
6. While the pick request remains active, Nano stays in hold mode and continues PID control.

### Release

1. Marlin asserts `RELEASE_REQUEST`.
2. Nano turns the pump off.
3. Nano opens the solenoid to vent/release the part.
4. Nano asserts `RELEASE_DONE` active low after the configured release time or after vacuum drops below the release threshold.
5. When Marlin clears `RELEASE_REQUEST`, Nano closes the solenoid and clears `RELEASE_DONE`.

Release request takes priority over pick request. If both are asserted at once, the firmware chooses release.

## Setpoint Sources

The potentiometer is the default setpoint source after every power cycle.

The potentiometer setpoint is intentionally delayed: after the knob moves, the mapped setpoint must remain stable for 10 seconds before the firmware confirms and uses the new setpoint. This keeps setpoint noise or an accidental bump from immediately changing pump behavior. Serial setpoints still apply immediately.

The Serial interface can temporarily select a serial setpoint with `SOURCE SERIAL` and `SETPOINT <kPa>`. This is intentionally volatile. It is not stored in EEPROM, so rebooting the Nano returns control to the potentiometer.

The setpoint is expressed as positive vacuum in kPa. For example, `25.0 kPa` means 25 kPa of suction below ambient pressure, not positive pressure.

## SSD1306 Screen

The HiLetgo SSD1306 module is treated as a 64x32 I2C display (HiLetgo 0.49-inch SSD1306) at I2C address `0x3c`. The firmware uses the 32-row multiplex variant and page addressing for this panel. Wire `SDA` to Nano A4, `SCL` to Nano A5, `VCC` to 5 V, and `GND` to ground.

At power-on, the screen turns on for 5 minutes and cycles through compact status pages. Turning the potentiometer wakes the screen for 5 minutes. The setpoint screen refreshes every 100 ms and shows the live knob value on the first line with `kPa` on the second. Pot readings are smoothed with an approximately 80 ms time constant and 0.2 kPa display hysteresis. The pump setpoint still changes only after the knob value remains stable for 10 seconds. Serial setpoints apply immediately. The screen can be manually woken from Serial with `SCREEN ON`, `SCREEN STATS [seconds]`, or `SCREEN POT`, and blanked with `SCREEN OFF`.

## Serial Interface

Default baud rate: `115200`.

Commands are line based and case insensitive. End each command with newline.

| Command | Description |
| --- | --- |
| `HELP` | Print command list. |
| `STATUS` | Print one status line immediately. |
| `SENSOR` | Print the latest sensor sample with raw ADC, filtered ADC, voltage, kPa, and psi. |
| `SENSOR <count>` | Print up to the last 32 sensor samples from the rolling history buffer. Samples are captured every 10 ms. |
| `STREAM ON` / `STREAM OFF` | Enable or disable periodic status lines. |
| `SCREEN ON` / `SCREEN STATS [seconds]` | Turn on the SSD1306 and cycle stats. If seconds is omitted, the screen stays on for 5 minutes. `DISPLAY` and `OLED` are accepted aliases for `SCREEN`. |
| `SCREEN POT` | Show the live setpoint adjustment screen without changing the setpoint source. |
| `SCREEN OFF` | Blank and power-save the SSD1306. |
| `SOURCE POT` | Use potentiometer setpoint. This is also the power-on default. |
| `SOURCE SERIAL` | Use temporary serial setpoint until reset or `SOURCE POT`. |
| `SETPOINT <kPa>` | Set the temporary serial setpoint and select serial source. |
| `PID <kp> <ki> <kd>` | Set PID gains in RAM and apply them to the `PID` object until reset. To persist gains, edit the `DEFAULT_PID_*` constants in the sketch. |
| `PIDRUN <kPa>` | Enter serial bench PID mode, energize the solenoid, and continuously control pump vacuum to the target. |
| `PIDRUN <kPa> CLOSED` | Enter serial bench PID mode with the solenoid closed, useful for reservoir-side tuning. |
| `PIDRUN <kPa> OPEN <min_pwm> <feedforward_pwm>` | Enter bench PID mode with a hard output floor and starting pump PWM. For example, `PIDRUN 10 OPEN 80 108` keeps the pump at or above PWM 80 and starts near the suspended-card 10 kPa operating point. |
| `PIDRUN <kPa> OPEN <min_pwm> FEEDFORWARD [trim_pwm]` | Enter bench PID mode, calculate the base pump PWM from the active feedforward model, then apply signed PID trim around that base. `trim_pwm` defaults to `DEFAULT_PIDRUN_FEEDFORWARD_TRIM_PWM`; for example, `15` allows `feedforward_pwm +/- 15 PWM`. |
| `PIDRUN OFF` | Stop serial bench PID mode and return to idle. |
| `FFPID [kPa] [LOG]` | Convenience command for feedforward PID mode with solenoid open, default minimum PWM, default signed trim window, and the active feedforward model. If `kPa` is omitted, the current setpoint is used. `LOG` prints `setpoint_kpa`, `pump_pwm`, and `sensor_kpa` once per PID sample. |
| `FFPID OFF` | Stop feedforward PID mode and return to idle. |
| `FFSWEEP [min_kPa]` | Open the solenoid, run PWM 255 for 10 seconds, then step down by 5 every 2 seconds until the measured vacuum is at or below `min_kPa` or the sweep reaches PWM 0. Default minimum is 2.0 kPa. |
| `FFSWEEP STOP` | Abort an active feedforward sweep and return to idle. |
| `FEEDFORWARD <m> <b>` | Store a feedforward model in RAM as `PWM = m * target_kPa + b` until reset. To persist the model, edit `DEFAULT_FEEDFORWARD_M` and `DEFAULT_FEEDFORWARD_B` in the sketch. |
| `FEEDFORWARD OFF` / `FEEDFORWARD STATUS` | Disable or print the current feedforward model. |
| `AUTOTUNE <kPa>` | Start a Serial-only autotune around the target vacuum. The suction path should be sealed before running this. |
| `AUTOTUNE STOP` | Abort autotune. |
| `MANUAL PUMP <0-255>` | Enter manual mode and force pump PWM. Bench test only. |
| `MANUAL PUMP ON` / `MANUAL PUMP OFF` | Enter manual mode and force pump fully on or off. Bench test only. |
| `MANUAL SOLENOID ON` / `MANUAL SOLENOID OFF` | Enter manual mode and force solenoid state. `OPEN` and `CLOSED` are accepted aliases. Bench test only. |
| `AUTO` | Leave manual mode and return to handshake control. |
| `CLEAR` | Clear a fault and return to idle. |

Status lines include state, setpoint source, setpoint in kPa and psi, measured vacuum in kPa and psi, pump PWM, solenoid state, request inputs, active-low status outputs, PID gains, and fault text.

Suggested bench checkout:

1. Run `SENSOR` with the pump off and the cup open to atmosphere. Confirm the voltage is near the expected zero-vacuum value.
2. Run `MANUAL SOLENOID ON` or `MANUAL SOLENOID OPEN` and confirm the solenoid moves to the suction-enabled state.
3. Run `MANUAL PUMP 80`, then increase in small steps such as `MANUAL PUMP 120` and `MANUAL PUMP 180` while watching `SENSOR 10` or `STREAM ON`.
4. Run `MANUAL PUMP OFF`, then `AUTO` before returning to normal handshake control.

## PCB Power Architecture

The PCB should have two functional power domains:

1. `VIN_LOAD`, 12-24 V input for pump and solenoid power.
2. `+5V_LOGIC`, regulated 5 V for the Arduino Nano and MPXV5050VC6T1.

Recommended power entry features:

- Screw terminal or locking connector rated for the actual pump plus solenoid current.
- Fuse or resettable fuse sized to the load wiring and supply.
- Reverse-polarity protection, ideally a series protection MOSFET or suitably rated diode if voltage drop is acceptable.
- Bulk capacitance near load input, for example 100 uF to 470 uF or larger depending on pump current.
- TVS diode on the 12-24 V rail if the cable is long or the supply is shared with motors.
- Buck regulator from 12-24 V to 5 V with enough current for the Nano, sensor, pullups, indicators, and margin. Do not use a linear regulator from 24 V unless the thermal design has been checked.

The Nano may be powered from the PCB `+5V_LOGIC` rail through its 5V pin. If USB will be connected at the same time, review Nano back-powering behavior and consider a power-selection diode, jumper, or ideal-diode arrangement so USB and board 5 V do not fight each other.

## Pump Driver

The pump should be controlled by low-side PWM switching with a logic-level N-channel MOSFET.

Basic topology:

- Pump positive terminal to `VIN_LOAD`.
- Pump negative terminal to MOSFET drain.
- MOSFET source to power ground.
- Nano D9 `PUMP_PWM` to MOSFET gate through a small resistor, typically 22-100 ohm.
- Gate pulldown, typically 47 k to 100 k, from gate to source so the pump stays off during reset.
- Flyback diode or TVS/snubber across the pump if it is a brushed DC motor or otherwise inductive. Select parts for the actual current and voltage.

Use a MOSFET with low `Rds(on)` at 4.5 V gate drive or lower. Do not choose a MOSFET that only specifies low resistance at 10 V gate drive. The Nano pin does not drive 10 V.

The Nano modulates pump voltage by PWM at D9. The 12-24 V rail remains fixed. Do not try to vary the Nano supply, sensor supply, or buck regulator output to control pump power.

Arduino Nano PWM frequency on D9 is normally about 490 Hz. If pump noise or heating is unacceptable, the firmware can later be changed to alter timer settings or the PCB can add a proper MOSFET gate driver and filtering. Do not add a large LC output filter unless the pump, supply, and control loop have been evaluated for startup current and stability.

## Solenoid Driver

The solenoid should also use a low-side logic-level N-channel MOSFET unless the actual solenoid current is known to be tiny. A Darlington transistor can work electrically in some cases, but it wastes voltage and dissipates more heat. A MOSFET is the safer default for unknown 12-24 V loads.

Basic topology:

- Solenoid positive terminal to `VIN_LOAD`.
- Solenoid negative terminal to MOSFET drain.
- MOSFET source to power ground.
- Nano D3 `SOLENOID_DRV` to MOSFET gate through 22-100 ohm.
- Gate pulldown, typically 47 k to 100 k.
- Flyback diode across the solenoid coil. If release speed matters, use a TVS or diode-plus-zener clamp instead of a plain diode, but verify the MOSFET voltage rating.

Firmware convention: D3 HIGH opens the vent/release solenoid. Design the driver so this logic level is true.

## Pressure Sensor

The MPXV5050VC6T1 is a surface-mount analog pressure/vacuum sensor. It is ratiometric to its supply, so sensor supply stability and ADC reference behavior matter.

Recommended layout:

- Power the sensor from `+5V_LOGIC` and ground.
- Place 0.1 uF decoupling close to the sensor supply pins.
- Route the analog output to Nano A0 with a short trace away from pump and solenoid switching nodes.
- Add an optional RC input filter near A0, for example 1 k series and 10 nF to ground. Keep the filter light enough that the control loop still responds.
- Use a solid ground reference and avoid routing load current through the sensor ground return.
- Provide a test pad for sensor output voltage.

The sketch uses two calibration constants: voltage at zero vacuum and voltage at full-scale vacuum. This supports either output polarity. During commissioning, measure the sensor at ambient pressure and at a known vacuum, then update the constants in the sketch if needed.

## Potentiometer

Use a simple 3-wire potentiometer:

- One end to `+5V_LOGIC`.
- Other end to ground.
- Wiper to Nano A1 `SETPOINT_POT`.

A 10 k potentiometer is a reasonable default. Add a small capacitor from wiper to ground, for example 10 nF to 100 nF, if the setpoint is noisy.

The firmware maps the pot to a configurable setpoint range. The initial range in the sketch is 5-45 kPa vacuum.

## Arduino Nano Footprint

The Nano should plug into female headers on the PCB.

Requirements:

- Use two 15-pin female header rows on 0.1 inch spacing matching the Nano module footprint.
- Mark USB connector orientation clearly on silkscreen.
- Keep clearance around USB connector and reset button.
- Bring D3, D4, D5, D6, D7, D9, A0, A1, 5V, VIN if used, and GND to labeled test pads if board space allows.
- Do not place tall components where they interfere with plugging or unplugging the Nano.

## Protection And Layout Notes

- Keep high-current pump and solenoid loops short and away from A0 sensor routing.
- Use a star-like return strategy or split high-current returns so pump current does not flow through the Nano/sensor ground path.
- Put MOSFETs near load connectors and size copper for current and heat.
- Use terminal blocks/connectors rated above worst-case current and voltage.
- Add LEDs only if useful for debug, and size LED resistors for the rail they are connected to.
- Label all external connector pins on silkscreen.
- If cables leave the board, consider ESD/TVS protection on logic lines.

## Commissioning Checklist

1. Populate and test the 5 V regulator before installing the Nano or sensor.
2. Confirm `+5V_LOGIC` is within tolerance from the full 12-24 V input range.
3. Install the Arduino PID Library by Brett Beauregard before compiling/uploading the firmware.
4. Install the Nano and verify USB Serial responds to `HELP` and `STATUS` with pump and solenoid disconnected.
5. Verify D6/D7 open-drain behavior with a meter: asserted means pulled low; deasserted means high impedance and pulled up only by the receiving side.
6. Test pump PWM with a dummy load or current-limited bench supply before connecting the real pump.
7. Test solenoid switching with current limiting and verify the flyback clamp behavior.
8. Measure sensor voltage at ambient pressure and update calibration constants.
9. Measure sensor voltage at a known vacuum point and update calibration constants.
10. Run `MANUAL PUMP` and `MANUAL SOLENOID` tests with the pneumatic system safe.
11. Run `AUTOTUNE <kPa>` only with the suction path sealed and watched.
12. Record the `AUTOTUNE_GAINS` Serial line after successful autotune.
13. Connect Marlin/SKR handshake lines and verify pick request produces `VAC_GOOD` and release request produces `RELEASE_DONE`.

## Open Items For Final PCB Sizing

The schematic symbols and footprints can be started from this document, but final component values require the actual hardware selections.

- Pump rated voltage, stall current, running current, and acceptable PWM frequency.
- Solenoid rated voltage, coil current, duty rating, and desired release speed.
- 12 V or 24 V operating mode, or whether both must be supported without jumpers.
- Cable lengths to pump, solenoid, sensor, and SKR/Marlin board.
- Whether USB and board 5 V will commonly be connected at the same time.
- Whether Marlin/SKR inputs have confirmed 3.3 V pullups or need PCB pullups.
