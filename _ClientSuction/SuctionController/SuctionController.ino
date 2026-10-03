// Arduino Nano suction controller for Marlin/SKR pick-and-release handshake.
// Requires Brett Beauregard's Arduino PID Library: https://github.com/br3ttb/Arduino-PID-Library
// Requires U8g2 for U8x8 SSD1306 text display support.
// D6/D7 are active-low open-drain style outputs: never drive these pins HIGH.

#include <Arduino.h>
#include <PID_v1.h>
#include <U8x8lib.h>
#include <Wire.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const uint8_t PIN_SOLENOID = 3;
const uint8_t PIN_PICK_REQUEST = 4;
const uint8_t PIN_RELEASE_REQUEST = 5;
const uint8_t PIN_VAC_GOOD = 6;
const uint8_t PIN_RELEASE_DONE = 7;
const uint8_t PIN_PUMP_PWM = 9;
const uint8_t PIN_SENSOR = A0;
const uint8_t PIN_SETPOINT_POT = A1;

const long SERIAL_BAUD = 115200;

const float ADC_REFERENCE_V = 5.0f;
const float ADC_COUNTS = 1023.0f;
const float KPA_TO_PSI = 0.14503774f;

// MPXV5050VC6T1-style vacuum sensors normally read high near atmosphere and lower at stronger vacuum.
// Calibrate these two values on the finished PCB.
const float SENSOR_ZERO_VACUUM_V = 4.70f;
const float SENSOR_FULL_VACUUM_V = 0.20f;
const float SENSOR_FULL_SCALE_KPA = 50.0f;

const float POT_SETPOINT_MIN_KPA = 5.0f;
const float POT_SETPOINT_MAX_KPA = 45.0f;
const float DEFAULT_SERIAL_SETPOINT_KPA = 25.0f;

const float VAC_GOOD_BAND_KPA = 1.0f;
const float RELEASE_CLEAR_KPA = 2.0f;

// Persistent tuning defaults. Serial PID/FEEDFORWARD commands override these in RAM until reset.
const double DEFAULT_PID_KP = 5.0;
const double DEFAULT_PID_KI = 0.8;
const double DEFAULT_PID_KD = 0.0;
const bool DEFAULT_FEEDFORWARD_ENABLED = true;
const float DEFAULT_FEEDFORWARD_M = 6.893994f;
const float DEFAULT_FEEDFORWARD_B = 37.668224;
const double DEFAULT_PIDRUN_FEEDFORWARD_TRIM_PWM = 100.0;
const uint8_t DEFAULT_FFPID_MIN_PWM = 80;
const bool DEFAULT_FFPID_LOG = false;

const unsigned long ANALOG_SAMPLE_MS = 10;
const unsigned long PID_SAMPLE_MS = 50;
const unsigned long STATUS_STREAM_MS = 250;
const unsigned long PICK_TIMEOUT_MS = 5000;
const unsigned long RELEASE_MIN_MS = 150;
const unsigned long RELEASE_MAX_MS = 1500;
const unsigned long AUTOTUNE_TIMEOUT_MS = 60000;
const unsigned long POT_SETPOINT_CONFIRM_MS = 10000;
const unsigned long SCREEN_ON_MS = 300000;
const unsigned long SCREEN_REFRESH_MS = 100;
const unsigned long SCREEN_STAT_PAGE_MS = 3000;

const uint8_t PUMP_OFF_PWM = 0;
const uint8_t PUMP_MAX_PWM = 255;
const uint8_t PUMP_PICK_MIN_PWM = 180;
const uint8_t PUMP_HOLD_MIN_PWM = 35;

const uint8_t SOLENOID_OPEN_LEVEL = HIGH;
const uint8_t SOLENOID_CLOSED_LEVEL = LOW;

const uint8_t FILTER_SAMPLES = 8;
const uint8_t SENSOR_HISTORY_SAMPLES = 32;
const uint8_t SERIAL_BUFFER_SIZE = 80;
const uint8_t AUTOTUNE_REQUIRED_CROSSINGS = 8;
const uint8_t FFSWEEP_MAX_POINTS = 52;

const uint8_t AUTOTUNE_LOW_PWM = 70;
const uint8_t AUTOTUNE_HIGH_PWM = 220;
const float AUTOTUNE_BAND_KPA = 1.5f;
const float POT_SETPOINT_CHANGE_KPA = 0.5f;
const unsigned long FFSWEEP_FIRST_HOLD_MS = 10000;
const unsigned long FFSWEEP_STEP_HOLD_MS = 2000;

enum ControllerState {
  STATE_IDLE,
  STATE_PICK,
  STATE_HOLD,
  STATE_RELEASE,
  STATE_FAULT,
  STATE_MANUAL,
  STATE_PIDRUN,
  STATE_FFSWEEP,
  STATE_AUTOTUNE
};

enum SetpointSource {
  SETPOINT_FROM_POT,
  SETPOINT_FROM_SERIAL
};

enum ScreenMode {
  SCREEN_MODE_OFF,
  SCREEN_MODE_STATS,
  SCREEN_MODE_SETPOINT
};

ControllerState state = STATE_IDLE;
SetpointSource setpointSource = SETPOINT_FROM_POT;
ScreenMode screenMode = SCREEN_MODE_OFF;

float vacuumKpa = 0.0f;
float setpointKpa = DEFAULT_SERIAL_SETPOINT_KPA;
float serialSetpointKpa = DEFAULT_SERIAL_SETPOINT_KPA;
float confirmedPotSetpointKpa = DEFAULT_SERIAL_SETPOINT_KPA;
float pendingPotSetpointKpa = DEFAULT_SERIAL_SETPOINT_KPA;
uint16_t filteredPotAdc8 = 0;
float lastDisplayedSetpointKpa = DEFAULT_SERIAL_SETPOINT_KPA;
float previousDisplayedSetpointKpa = DEFAULT_SERIAL_SETPOINT_KPA;

double kp = DEFAULT_PID_KP;
double ki = DEFAULT_PID_KI;
double kd = DEFAULT_PID_KD;
double pidInputKpa = 0.0;
double pidSetpointKpa = DEFAULT_SERIAL_SETPOINT_KPA;
double pidOutputPwm = 0.0;
PID pumpPid(&pidInputKpa, &pidOutputPwm, &pidSetpointKpa, kp, ki, kd, DIRECT);

uint8_t pumpPwm = 0;
bool solenoidOpen = false;
bool vacGoodAsserted = false;
bool releaseDoneAsserted = false;
bool streamStatus = false;
bool pickRequest = false;
bool releaseRequest = false;
bool pidrunSolenoidOpen = true;
uint8_t pidrunMinPwm = PUMP_HOLD_MIN_PWM;
uint8_t pidrunFeedforwardPwm = PUMP_OFF_PWM;
bool pidrunUseFeedforwardTrim = false;
double pidrunFeedforwardTrimPwm = DEFAULT_PIDRUN_FEEDFORWARD_TRIM_PWM;
bool pidrunLog = false;
bool feedforwardEnabled = DEFAULT_FEEDFORWARD_ENABLED;
float feedforwardM = DEFAULT_FEEDFORWARD_M;
float feedforwardB = DEFAULT_FEEDFORWARD_B;

unsigned long stateStartedMs = 0;
unsigned long lastAnalogMs = 0;
unsigned long lastPidMs = 0;
unsigned long lastStatusMs = 0;
unsigned long pendingPotSetpointSinceMs = 0;
unsigned long screenActiveUntilMs = 0;
unsigned long screenWindowStartedMs = 0;
unsigned long lastScreenRefreshMs = 0;
bool screenAvailable = false;
bool screenPowered = false;
uint8_t drawnScreenPage = 255;

uint16_t sensorSamples[FILTER_SAMPLES];
uint8_t sensorSampleIndex = 0;
bool sensorFilterPrimed = false;

uint16_t sensorHistoryRaw[SENSOR_HISTORY_SAMPLES];
// Store the exact eight-sample ADC sum rather than a four-byte float.
uint16_t sensorHistoryFiltered[SENSOR_HISTORY_SAMPLES];
unsigned long sensorHistoryMs[SENSOR_HISTORY_SAMPLES];
uint8_t sensorHistoryIndex = 0;
uint8_t sensorHistoryCount = 0;

char serialBuffer[SERIAL_BUFFER_SIZE];
uint8_t serialBufferIndex = 0;
char faultText[48] = "none";

U8X8_SSD1306_64X32_1F_HW_I2C screen(U8X8_PIN_NONE);

const char *stateName();
const char *sourceName();

float autotuneTargetKpa = 25.0f;
bool autotuneHighPhase = true;
unsigned long autotuneLastCrossMs = 0;
float autotunePeakHigh = 0.0f;
float autotunePeakLow = 1000.0f;
float autotuneHalfPeriods[AUTOTUNE_REQUIRED_CROSSINGS];
uint8_t autotuneCrossings = 0;

// Centi-kPa matches the reported sweep precision and saves 104 bytes of RAM.
uint16_t ffSweepVacuumCentiKpa[FFSWEEP_MAX_POINTS];
// Sweep PWM is implicit: point n is 255 - 5*n.
uint8_t ffSweepPointCount = 0;
uint8_t ffSweepCurrentPwm = PUMP_MAX_PWM;
float ffSweepMinimumKpa = RELEASE_CLEAR_KPA;

float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

float kpaToPsi(float kpa) {
  return kpa * KPA_TO_PSI;
}

double clampDouble(double value, double low, double high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

uint8_t feedforwardPwmForKpa(float targetKpa, uint8_t minimumPwm) {
  if (!feedforwardEnabled) return minimumPwm;
  const float modeledPwm = feedforwardM * targetKpa + feedforwardB;
  return (uint8_t)clampFloat(modeledPwm, minimumPwm, PUMP_MAX_PWM);
}

float potRawToSetpointKpa(int potRaw) {
  const float ratio = (float)potRaw / ADC_COUNTS;
  return POT_SETPOINT_MIN_KPA + ratio * (POT_SETPOINT_MAX_KPA - POT_SETPOINT_MIN_KPA);
}

// The 64x32 panel has eight columns and four rows of 8x8 text.
void drawScreenText(uint8_t col, uint8_t row, const char *text) {
  char line[9];
  uint8_t i = 0;
  while (i < 8 && text[i]) { line[i] = text[i]; i++; }
  while (i < 8) line[i++] = ' ';
  line[8] = '\0';
  screen.drawString(col, row, line);
}

void drawScreenFlash(uint8_t col, uint8_t row, const __FlashStringHelper *text) {
  char line[9];
  strncpy_P(line, (PGM_P)text, 8);
  line[8] = '\0';
  uint8_t length = strlen(line);
  memset(line + length, ' ', 8 - length);
  screen.drawString(col, row, line);
}

void drawScreenMetric(uint8_t row, const char *label, float value, const char *unit) {
  char line[17];
  char number[8];
  dtostrf(value, 5, 1, number);
  snprintf_P(line, sizeof(line), PSTR("%s%s%s"), label, number, unit);
  drawScreenText(0, row, line);
}

void requestScreen(ScreenMode mode, unsigned long durationMs) {
  if (!screenAvailable) return;
  const unsigned long now = millis();
  if (screenMode != mode || !screenPowered) {
    drawnScreenPage = 255;
    lastScreenRefreshMs = 0;
  }
  screenMode = mode;
  screenActiveUntilMs = now + durationMs;
  screenWindowStartedMs = now;
  if (!screenPowered) {
    screen.setPowerSave(0);
    screenPowered = true;
  }
}

void requestStatsScreen(unsigned long durationMs) {
  requestScreen(SCREEN_MODE_STATS, durationMs);
}

void requestSetpointScreen(float previousKpa, float newKpa) {
  previousDisplayedSetpointKpa = previousKpa;
  lastDisplayedSetpointKpa = newKpa;
  requestScreen(SCREEN_MODE_SETPOINT, SCREEN_ON_MS);
}

void stopScreen() {
  if (!screenAvailable) return;
  screenMode = SCREEN_MODE_OFF;
  screenActiveUntilMs = 0;
  if (screenPowered) {
    screen.clearDisplay();
    screen.setPowerSave(1);
    screenPowered = false;
  }
}

void drawStatsPage(uint8_t page) {
  char line[9];
  switch (page) {
    case 0:
      drawScreenText(0, 0, stateName());
      drawScreenMetric(1, "V", vacuumKpa, "");
      drawScreenMetric(2, "S", setpointKpa, "");
      drawScreenFlash(0, 3, F("kPa"));
      break;
    case 1:
      drawScreenFlash(0, 0, F("Setpoint"));
      drawScreenMetric(1, "", setpointKpa, "");
      drawScreenFlash(0, 2, F("kPa"));
      drawScreenText(0, 3, sourceName());
      break;
    case 2:
      snprintf_P(line, sizeof(line), PSTR("PWM %3u"), pumpPwm);
      drawScreenText(0, 0, line);
      drawScreenText(0, 1, solenoidOpen ? "OPEN" : "CLOSED");
      snprintf_P(line, sizeof(line), PSTR("G%u D%u"), vacGoodAsserted, releaseDoneAsserted);
      drawScreenText(0, 2, line);
      drawScreenFlash(0, 3, F("Outputs"));
      break;
    default:
      drawScreenFlash(0, 0, F("Inputs"));
      snprintf_P(line, sizeof(line), PSTR("P%u R%u"), pickRequest, releaseRequest);
      drawScreenText(0, 1, line);
      drawScreenText(0, 2, faultText);
      drawScreenText(0, 3, stateName());
      break;
  }
}

void drawSetpointScreen() {
  char number[8];
  dtostrf(lastDisplayedSetpointKpa, 5, 1, number);
  drawScreenText(0, 0, number);
  drawScreenFlash(0, 1, F("kPa"));
  drawScreenFlash(0, 2, F("Setpoint"));
  drawScreenText(0, 3, sourceName());
}

void updateScreen() {
  if (!screenAvailable || screenMode == SCREEN_MODE_OFF) return;

  const unsigned long now = millis();
  if ((long)(now - screenActiveUntilMs) >= 0) {
    stopScreen();
    return;
  }

  if (now - lastScreenRefreshMs < SCREEN_REFRESH_MS) return;
  lastScreenRefreshMs = now;

  if (!screenPowered) {
    screen.setPowerSave(0);
    screenPowered = true;
  }

  const uint8_t page = screenMode == SCREEN_MODE_SETPOINT ? 4 :
      (uint8_t)(((now - screenWindowStartedMs) / SCREEN_STAT_PAGE_MS) % 4);
  if (page != drawnScreenPage) {
    screen.clearDisplay();
    drawnScreenPage = page;
  }
  if (screenMode == SCREEN_MODE_SETPOINT) {
    drawSetpointScreen();
  }
  else {
    drawStatsPage(page);
  }
}

void initializeScreen() {
  screen.begin();
  // U8x8 writes page/column addresses; use page mode rather than the
  // driver's horizontal mode, which can leave consecutive rows overlapping.
  Wire.beginTransmission(0x3c);
  Wire.write(0x00);
  Wire.write(0x20);
  Wire.write(0x02);
  Wire.endTransmission();
  screenAvailable = true;
  if (!screenAvailable) return;
  screen.setFont(u8x8_font_chroma48medium8_r);
  screen.setPowerSave(0);
  screenPowered = true;
  requestStatsScreen(SCREEN_ON_MS);
}

void setOpenDrainLow(uint8_t pin, bool asserted) {
  if (asserted) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  else {
    digitalWrite(pin, LOW);
    pinMode(pin, INPUT);
  }
}

void setVacGood(bool asserted) {
  vacGoodAsserted = asserted;
  setOpenDrainLow(PIN_VAC_GOOD, asserted);
}

void setReleaseDone(bool asserted) {
  releaseDoneAsserted = asserted;
  setOpenDrainLow(PIN_RELEASE_DONE, asserted);
}

void setPump(uint8_t pwm) {
  pumpPwm = pwm;
  analogWrite(PIN_PUMP_PWM, pumpPwm);
}

void setSolenoid(bool open) {
  solenoidOpen = open;
  digitalWrite(PIN_SOLENOID, open ? SOLENOID_OPEN_LEVEL : SOLENOID_CLOSED_LEVEL);
}

void syncPidTunings() {
  pumpPid.SetTunings(kp, ki, kd);
}

void resetPidState() {
  pidInputKpa = vacuumKpa;
  pidSetpointKpa = setpointKpa;
  pidOutputPwm = pumpPwm;
  pumpPid.SetMode(MANUAL);
  pumpPid.SetOutputLimits(PUMP_OFF_PWM, PUMP_MAX_PWM);
  pumpPid.SetMode(AUTOMATIC);
  lastPidMs = millis();
}

void resetPidTrimState() {
  pidInputKpa = vacuumKpa;
  pidSetpointKpa = setpointKpa;
  pidOutputPwm = 0.0;
  pumpPid.SetMode(MANUAL);
  pumpPid.SetOutputLimits(-pidrunFeedforwardTrimPwm, pidrunFeedforwardTrimPwm);
  pumpPid.SetMode(AUTOMATIC);
  lastPidMs = millis();
}

const char *stateName() {
  switch (state) {
    case STATE_IDLE: return "IDLE";
    case STATE_PICK: return "PICK";
    case STATE_HOLD: return "HOLD";
    case STATE_RELEASE: return "RELEASE";
    case STATE_FAULT: return "FAULT";
    case STATE_MANUAL: return "MANUAL";
    case STATE_PIDRUN: return "PIDRUN";
    case STATE_FFSWEEP: return "FFSWEEP";
    case STATE_AUTOTUNE: return "AUTOTUNE";
  }
  return "UNKNOWN";
}

const char *sourceName() {
  return setpointSource == SETPOINT_FROM_SERIAL ? "SERIAL" : "POT";
}

void applySerialSetpoint(float targetKpa) {
  const float previousSetpointKpa = setpointKpa;
  serialSetpointKpa = clampFloat(targetKpa, POT_SETPOINT_MIN_KPA, POT_SETPOINT_MAX_KPA);
  setpointSource = SETPOINT_FROM_SERIAL;
  setpointKpa = serialSetpointKpa;
  if (fabs(previousSetpointKpa - setpointKpa) >= POT_SETPOINT_CHANGE_KPA) {
    requestSetpointScreen(previousSetpointKpa, setpointKpa);
  }
}

void selectPotSetpointSource() {
  const float previousSetpointKpa = setpointKpa;
  setpointSource = SETPOINT_FROM_POT;
  pendingPotSetpointKpa = confirmedPotSetpointKpa;
  pendingPotSetpointSinceMs = millis();
  setpointKpa = confirmedPotSetpointKpa;
  if (fabs(previousSetpointKpa - setpointKpa) >= POT_SETPOINT_CHANGE_KPA) {
    requestSetpointScreen(previousSetpointKpa, setpointKpa);
  }
}

void enterState(ControllerState nextState) {
  state = nextState;
  stateStartedMs = millis();

  if (nextState == STATE_PIDRUN && pidrunUseFeedforwardTrim) {
    resetPidTrimState();
  }
  else if (nextState == STATE_PICK || nextState == STATE_HOLD || nextState == STATE_PIDRUN) {
    resetPidState();
  }
  else {
    pumpPid.SetMode(MANUAL);
  }
}

void setFault(const char *text) {
  strncpy(faultText, text, sizeof(faultText) - 1);
  faultText[sizeof(faultText) - 1] = '\0';
  setPump(PUMP_OFF_PWM);
  setSolenoid(false);
  setVacGood(false);
  setReleaseDone(false);
  enterState(STATE_FAULT);
}

float adcToVoltage(float adc) {
  return (adc * ADC_REFERENCE_V) / ADC_COUNTS;
}

float voltageToVacuumKpa(float voltage) {
  const float span = SENSOR_FULL_VACUUM_V - SENSOR_ZERO_VACUUM_V;
  if (fabs(span) < 0.001f) return 0.0f;
  const float ratio = (voltage - SENSOR_ZERO_VACUUM_V) / span;
  return clampFloat(ratio * SENSOR_FULL_SCALE_KPA, 0.0f, SENSOR_FULL_SCALE_KPA);
}

float readFilteredAdc() {
  unsigned long total = 0;
  uint8_t count = sensorFilterPrimed ? FILTER_SAMPLES : sensorSampleIndex;
  if (count == 0) count = 1;

  for (uint8_t index = 0; index < count; index++) {
    total += sensorSamples[index];
  }

  return (float)total / (float)count;
}

void recordSensorSample(unsigned long sampleMs, uint16_t rawAdc, float filteredAdc) {
  sensorHistoryRaw[sensorHistoryIndex] = rawAdc;
  sensorHistoryFiltered[sensorHistoryIndex] = (uint16_t)(filteredAdc * FILTER_SAMPLES);
  sensorHistoryMs[sensorHistoryIndex] = sampleMs;

  sensorHistoryIndex++;
  if (sensorHistoryIndex >= SENSOR_HISTORY_SAMPLES) {
    sensorHistoryIndex = 0;
  }

  if (sensorHistoryCount < SENSOR_HISTORY_SAMPLES) {
    sensorHistoryCount++;
  }
}

void updateAnalog() {
  const unsigned long now = millis();
  if (now - lastAnalogMs < ANALOG_SAMPLE_MS) return;
  lastAnalogMs = now;

  const uint16_t rawAdc = analogRead(PIN_SENSOR);
  sensorSamples[sensorSampleIndex] = rawAdc;
  sensorSampleIndex++;
  if (sensorSampleIndex >= FILTER_SAMPLES) {
    sensorSampleIndex = 0;
    sensorFilterPrimed = true;
  }

  const float filteredAdc = readFilteredAdc();
  recordSensorSample(now, rawAdc, filteredAdc);
  vacuumKpa = voltageToVacuumKpa(adcToVoltage(filteredAdc));

  if (setpointSource == SETPOINT_FROM_POT) {
    const int potRaw = analogRead(PIN_SETPOINT_POT);
    // Eight-sample time constant (~80 ms), then display hysteresis.
    filteredPotAdc8 = filteredPotAdc8 - filteredPotAdc8 / 8 + potRaw;
    const float potSetpointKpa = potRawToSetpointKpa(filteredPotAdc8 / 8);
    if (fabs(potSetpointKpa - lastDisplayedSetpointKpa) >= 0.2f) {
      lastDisplayedSetpointKpa = potSetpointKpa;
    }

    if (fabs(potSetpointKpa - pendingPotSetpointKpa) >= POT_SETPOINT_CHANGE_KPA) {
      pendingPotSetpointKpa = potSetpointKpa;
      pendingPotSetpointSinceMs = now;
      requestScreen(SCREEN_MODE_SETPOINT, SCREEN_ON_MS);
    }
    else if (fabs(pendingPotSetpointKpa - confirmedPotSetpointKpa) >= POT_SETPOINT_CHANGE_KPA &&
             now - pendingPotSetpointSinceMs >= POT_SETPOINT_CONFIRM_MS) {
      const float previousSetpointKpa = confirmedPotSetpointKpa;
      confirmedPotSetpointKpa = pendingPotSetpointKpa;
      setpointKpa = confirmedPotSetpointKpa;
      requestSetpointScreen(previousSetpointKpa, confirmedPotSetpointKpa);
    }
    else {
      setpointKpa = confirmedPotSetpointKpa;
    }
  }
  else {
    setpointKpa = serialSetpointKpa;
  }
}

uint8_t computePumpPid(float targetKpa, uint8_t minimumPwm, bool alwaysMinimum) {
  const unsigned long now = millis();
  if (now - lastPidMs < PID_SAMPLE_MS) return pumpPwm;
  lastPidMs = now;

  const uint8_t lowerLimit = (alwaysMinimum || vacuumKpa < targetKpa - VAC_GOOD_BAND_KPA) ? minimumPwm : PUMP_OFF_PWM;
  pidInputKpa = vacuumKpa;
  pidSetpointKpa = targetKpa;
  pumpPid.SetOutputLimits(lowerLimit, PUMP_MAX_PWM);
  pumpPid.Compute();

  return (uint8_t)clampDouble(pidOutputPwm, PUMP_OFF_PWM, PUMP_MAX_PWM);
}

uint8_t computePumpPidFeedforwardTrim(float targetKpa, uint8_t minimumPwm, uint8_t feedforwardPwm) {
  const unsigned long now = millis();
  if (now - lastPidMs < PID_SAMPLE_MS) return pumpPwm;
  lastPidMs = now;

  pidInputKpa = vacuumKpa;
  pidSetpointKpa = targetKpa;
  pumpPid.SetOutputLimits(-pidrunFeedforwardTrimPwm, pidrunFeedforwardTrimPwm);
  pumpPid.Compute();

  const double commandedPwm = (double)feedforwardPwm + pidOutputPwm;
  const uint8_t clampedPwm = (uint8_t)clampDouble(commandedPwm, minimumPwm, PUMP_MAX_PWM);
  if (pidrunLog) {
    Serial.print(F("FFPID_LOG setpoint_kpa="));
    Serial.print(targetKpa, 2);
    Serial.print(F(" pump_pwm="));
    Serial.print(clampedPwm);
    Serial.print(F(" sensor_kpa="));
    Serial.println(vacuumKpa, 2);
  }
  return clampedPwm;
}

void updateRequests() {
  pickRequest = digitalRead(PIN_PICK_REQUEST) == HIGH;
  releaseRequest = digitalRead(PIN_RELEASE_REQUEST) == HIGH;
}

void updateHandshakeState() {
  const unsigned long now = millis();

  if (state == STATE_MANUAL || state == STATE_AUTOTUNE || state == STATE_FFSWEEP) return;
  if (state == STATE_PIDRUN) {
    setSolenoid(pidrunSolenoidOpen);
    setVacGood(vacuumKpa >= setpointKpa - VAC_GOOD_BAND_KPA);
    if (pidrunUseFeedforwardTrim) {
      setPump(computePumpPidFeedforwardTrim(setpointKpa, pidrunMinPwm, pidrunFeedforwardPwm));
    }
    else {
      setPump(computePumpPid(setpointKpa, pidrunMinPwm, true));
    }
    return;
  }

  if (releaseRequest && state != STATE_RELEASE) {
    setPump(PUMP_OFF_PWM);
    setSolenoid(true);
    setVacGood(false);
    setReleaseDone(false);
    enterState(STATE_RELEASE);
  }

  switch (state) {
    case STATE_IDLE:
      setPump(PUMP_OFF_PWM);
      setSolenoid(false);
      setVacGood(false);
      setReleaseDone(false);
      if (releaseRequest) {
        setSolenoid(true);
        enterState(STATE_RELEASE);
      }
      else if (pickRequest) {
        setSolenoid(false);
        enterState(STATE_PICK);
      }
      break;

    case STATE_PICK:
      if (!pickRequest) {
        setPump(PUMP_OFF_PWM);
        setVacGood(false);
        enterState(STATE_IDLE);
        break;
      }

      setSolenoid(false);
      setPump(computePumpPid(setpointKpa, PUMP_PICK_MIN_PWM, false));

      if (vacuumKpa >= setpointKpa - VAC_GOOD_BAND_KPA) {
        setVacGood(true);
        enterState(STATE_HOLD);
      }
      else if (now - stateStartedMs > PICK_TIMEOUT_MS) {
        setFault("pick timeout");
      }
      break;

    case STATE_HOLD:
      if (!pickRequest) {
        setPump(PUMP_OFF_PWM);
        setVacGood(false);
        enterState(STATE_IDLE);
        break;
      }

      setSolenoid(false);
      setVacGood(vacuumKpa >= setpointKpa - VAC_GOOD_BAND_KPA);
      setPump(computePumpPid(setpointKpa, PUMP_HOLD_MIN_PWM, false));
      break;

    case STATE_RELEASE:
      setPump(PUMP_OFF_PWM);
      setSolenoid(true);
      setVacGood(false);

      if ((now - stateStartedMs >= RELEASE_MIN_MS && vacuumKpa <= RELEASE_CLEAR_KPA) ||
          (now - stateStartedMs >= RELEASE_MAX_MS)) {
        setReleaseDone(true);
      }

      if (!releaseRequest) {
        setSolenoid(false);
        setReleaseDone(false);
        enterState(STATE_IDLE);
      }
      break;

    case STATE_FAULT:
      setPump(PUMP_OFF_PWM);
      setSolenoid(false);
      setVacGood(false);
      setReleaseDone(false);
      break;

    case STATE_MANUAL:
    case STATE_PIDRUN:
    case STATE_FFSWEEP:
    case STATE_AUTOTUNE:
      break;
  }
}

void printHelp() {
  Serial.println(F("HELP STATUS SENSOR [n]\nSTREAM ON|OFF\nSCREEN ON|OFF|STATS|POT\nSOURCE POT|SERIAL\nSP kPa\nPID kp ki kd\nPIDRUN kPa|OFF\nFFPID kPa|OFF\nFFSWEEP [kPa]|STOP\nFF m b|OFF|STATUS\nAUTOTUNE kPa|STOP\nMANUAL PUMP pwm\nMANUAL SOLENOID ON|OFF\nAUTO CLEAR"));
}

void printStatus() {
  Serial.print(F("STATUS state="));
  Serial.print(stateName());
  Serial.print(F(" source="));
  Serial.print(sourceName());
  Serial.print(F(" setpoint_kpa="));
  Serial.print(setpointKpa, 2);
  Serial.print(F(" setpoint_psi="));
  Serial.print(kpaToPsi(setpointKpa), 2);
  Serial.print(F(" vacuum_kpa="));
  Serial.print(vacuumKpa, 2);
  Serial.print(F(" vacuum_psi="));
  Serial.print(kpaToPsi(vacuumKpa), 2);
  Serial.print(F(" pump_pwm="));
  Serial.print(pumpPwm);
  Serial.print(F(" solenoid="));
  Serial.print(solenoidOpen ? F("OPEN") : F("CLOSED"));
  Serial.print(F(" pick_req="));
  Serial.print(pickRequest ? 1 : 0);
  Serial.print(F(" release_req="));
  Serial.print(releaseRequest ? 1 : 0);
  Serial.print(F(" vac_good_low="));
  Serial.print(vacGoodAsserted ? 1 : 0);
  Serial.print(F(" release_done_low="));
  Serial.print(releaseDoneAsserted ? 1 : 0);
  Serial.print(F(" kp="));
  Serial.print(kp, 4);
  Serial.print(F(" ki="));
  Serial.print(ki, 4);
  Serial.print(F(" kd="));
  Serial.print(kd, 4);
  Serial.print(F(" ff_enabled="));
  Serial.print(feedforwardEnabled ? 1 : 0);
  Serial.print(F(" ff_m="));
  Serial.print(feedforwardM, 6);
  Serial.print(F(" ff_b="));
  Serial.print(feedforwardB, 6);
  if (state == STATE_PIDRUN) {
    Serial.print(F(" pidrun_min_pwm="));
    Serial.print(pidrunMinPwm);
    Serial.print(F(" pidrun_ff_pwm="));
    Serial.print(pidrunFeedforwardPwm);
    Serial.print(F(" pidrun_ff_trim="));
    Serial.print(pidrunUseFeedforwardTrim ? 1 : 0);
    Serial.print(F(" pidrun_trim_pwm="));
    Serial.print(pidrunFeedforwardTrimPwm, 2);
    Serial.print(F(" pid_trim_pwm="));
    Serial.print(pidOutputPwm, 2);
    Serial.print(F(" pidrun_log="));
    Serial.print(pidrunLog ? 1 : 0);
  }
  Serial.print(F(" screen="));
  Serial.print((int)screenMode);
  Serial.print(F(" fault=\""));
  Serial.print(faultText);
  Serial.println(F("\""));
}

void printSensorSample(uint8_t displayIndex, unsigned long sampleMs, uint16_t rawAdc, float filteredAdc) {
  const float voltage = adcToVoltage(filteredAdc);
  const float sensorVacuumKpa = voltageToVacuumKpa(voltage);

  Serial.print(F("SENSOR sample="));
  Serial.print(displayIndex);
  Serial.print(F(" ms="));
  Serial.print(sampleMs);
  Serial.print(F(" raw_adc="));
  Serial.print(rawAdc);
  Serial.print(F(" filtered_adc="));
  Serial.print(filteredAdc, 2);
  Serial.print(F(" voltage="));
  Serial.print(voltage, 3);
  Serial.print(F(" vacuum_kpa="));
  Serial.print(sensorVacuumKpa, 2);
  Serial.print(F(" vacuum_psi="));
  Serial.println(kpaToPsi(sensorVacuumKpa), 2);
}

void printSensor(uint8_t requestedCount) {
  if (sensorHistoryCount == 0) {
    Serial.println(F("ERR no samples"));
    return;
  }

  uint8_t count = requestedCount;
  if (count == 0) count = 1;
  if (count > sensorHistoryCount) count = sensorHistoryCount;

  Serial.print(F("SENSOR_HISTORY count="));
  Serial.print(count);
  Serial.print(F(" sample_ms="));
  Serial.println(ANALOG_SAMPLE_MS);

  for (uint8_t offset = count; offset > 0; offset--) {
    uint8_t index = (sensorHistoryIndex + SENSOR_HISTORY_SAMPLES - offset) % SENSOR_HISTORY_SAMPLES;
    printSensorSample(count - offset + 1, sensorHistoryMs[index], sensorHistoryRaw[index], (float)sensorHistoryFiltered[index] / FILTER_SAMPLES);
  }
}

void uppercase(char *text) {
  for (uint8_t index = 0; text[index] != '\0'; index++) {
    text[index] = (char)toupper((unsigned char)text[index]);
  }
}

float nextFloatToken(char **context, bool *ok) {
  char *token = strtok_r(NULL, " ,=\t", context);
  if (token == NULL) {
    *ok = false;
    return 0.0f;
  }
  *ok = true;
  return atof(token);
}

void printAutotuneGains(float ultimateGain, float ultimatePeriod) {
  Serial.print(F("AUTOTUNE_GAINS kp="));
  Serial.print(kp, 6);
  Serial.print(F(" ki="));
  Serial.print(ki, 6);
  Serial.print(F(" kd="));
  Serial.print(kd, 6);
  Serial.print(F(" ku="));
  Serial.print(ultimateGain, 6);
  Serial.print(F(" pu_s="));
  Serial.println(ultimatePeriod, 6);
}

void printFeedforwardModel(float m, float b, float r2, uint8_t points) {
  Serial.print(F("FEEDFORWARD_MODEL y_pwm=m*x_kpa+b m="));
  Serial.print(m, 6);
  Serial.print(F(" b="));
  Serial.print(b, 6);
  Serial.print(F(" r2="));
  Serial.print(r2, 6);
  Serial.print(F(" points="));
  Serial.println(points);
}

void startFeedforwardPid(float targetKpa, bool logEnabled) {
  applySerialSetpoint(targetKpa);
  pidrunSolenoidOpen = true;
  pidrunMinPwm = DEFAULT_FFPID_MIN_PWM;
  pidrunFeedforwardPwm = feedforwardPwmForKpa(serialSetpointKpa, pidrunMinPwm);
  pidrunUseFeedforwardTrim = feedforwardEnabled;
  pidrunFeedforwardTrimPwm = DEFAULT_PIDRUN_FEEDFORWARD_TRIM_PWM;
  pidrunLog = logEnabled;
  setVacGood(false);
  setReleaseDone(false);
  setSolenoid(pidrunSolenoidOpen);
  setPump(pidrunFeedforwardPwm);
  enterState(STATE_PIDRUN);

  Serial.print(F("OK ffpid target_kpa="));
  Serial.print(serialSetpointKpa, 2);
  Serial.print(F(" min_pwm="));
  Serial.print(pidrunMinPwm);
  Serial.print(F(" feedforward_pwm="));
  Serial.print(pidrunFeedforwardPwm);
  Serial.print(F(" trim_pwm="));
  Serial.print(pidrunFeedforwardTrimPwm, 2);
  Serial.print(F(" log="));
  Serial.println(pidrunLog ? 1 : 0);
}

void stopPidRun(const __FlashStringHelper *message) {
  pidrunLog = false;
  setPump(PUMP_OFF_PWM);
  setSolenoid(false);
  setVacGood(false);
  setReleaseDone(false);
  enterState(STATE_IDLE);
  Serial.println(message);
}

void finishFeedforwardSweep() {
  setPump(PUMP_OFF_PWM);
  setSolenoid(false);
  enterState(STATE_IDLE);

  if (ffSweepPointCount < 2) {
    Serial.println(F("ERR sweep points"));
    return;
  }

  float sumX = 0.0f;
  float sumY = 0.0f;
  float sumXX = 0.0f;
  float sumXY = 0.0f;
  for (uint8_t index = 0; index < ffSweepPointCount; index++) {
    const float x = ((float)ffSweepVacuumCentiKpa[index] / 100.0f);
    const float y = (float)(PUMP_MAX_PWM - 5 * index);
    sumX += x;
    sumY += y;
    sumXX += x * x;
    sumXY += x * y;
  }

  const float n = (float)ffSweepPointCount;
  const float denominator = n * sumXX - sumX * sumX;
  if (fabs(denominator) < 0.0001f) {
    Serial.println(F("ERR sweep fit"));
    return;
  }

  const float m = (n * sumXY - sumX * sumY) / denominator;
  const float b = (sumY - m * sumX) / n;
  const float meanY = sumY / n;
  float ssResidual = 0.0f;
  float ssTotal = 0.0f;
  for (uint8_t index = 0; index < ffSweepPointCount; index++) {
    const float predictedY = m * ((float)ffSweepVacuumCentiKpa[index] / 100.0f) + b;
    const float residual = (float)(PUMP_MAX_PWM - 5 * index) - predictedY;
    const float total = (float)(PUMP_MAX_PWM - 5 * index) - meanY;
    ssResidual += residual * residual;
    ssTotal += total * total;
  }
  const float r2 = fabs(ssTotal) < 0.0001f ? 1.0f : 1.0f - ssResidual / ssTotal;

  feedforwardM = m;
  feedforwardB = b;
  feedforwardEnabled = true;
  Serial.println(F("OK ffsweep complete"));
  printFeedforwardModel(m, b, r2, ffSweepPointCount);
}

void startFeedforwardSweep(float minimumKpa) {
  ffSweepPointCount = 0;
  ffSweepCurrentPwm = PUMP_MAX_PWM;
  ffSweepMinimumKpa = max(0.0f, minimumKpa);
  setVacGood(false);
  setReleaseDone(false);
  setSolenoid(true);
  setPump(ffSweepCurrentPwm);
  enterState(STATE_FFSWEEP);
  Serial.print(F("OK ffsweep started min_kpa="));
  Serial.println(ffSweepMinimumKpa, 2);
}

void stopFeedforwardSweep() {
  setPump(PUMP_OFF_PWM);
  setSolenoid(false);
  enterState(STATE_IDLE);
  Serial.println(F("OK ffsweep stopped"));
}

void updateFeedforwardSweep() {
  if (state != STATE_FFSWEEP) return;

  const unsigned long holdMs = ffSweepPointCount == 0 ? FFSWEEP_FIRST_HOLD_MS : FFSWEEP_STEP_HOLD_MS;
  if (millis() - stateStartedMs < holdMs) return;

  if (ffSweepPointCount < FFSWEEP_MAX_POINTS) {
    ffSweepVacuumCentiKpa[ffSweepPointCount] = (uint16_t)(vacuumKpa * 100.0f + 0.5f);
    ffSweepPointCount++;
  }

  Serial.print(F("FFSWEEP_POINT pwm="));
  Serial.print(ffSweepCurrentPwm);
  Serial.print(F(" vacuum_kpa="));
  Serial.println(vacuumKpa, 2);

  if (vacuumKpa <= ffSweepMinimumKpa || ffSweepCurrentPwm < 5 || ffSweepPointCount >= FFSWEEP_MAX_POINTS) {
    finishFeedforwardSweep();
    return;
  }

  ffSweepCurrentPwm -= 5;
  setPump(ffSweepCurrentPwm);
  stateStartedMs = millis();
}

void startAutotune(float targetKpa) {
  autotuneTargetKpa = clampFloat(targetKpa, POT_SETPOINT_MIN_KPA, POT_SETPOINT_MAX_KPA);
  autotuneHighPhase = true;
  autotuneCrossings = 0;
  autotunePeakHigh = 0.0f;
  autotunePeakLow = 1000.0f;
  autotuneLastCrossMs = millis();
  setVacGood(false);
  setReleaseDone(false);
  setSolenoid(false);
  setPump(AUTOTUNE_HIGH_PWM);
  enterState(STATE_AUTOTUNE);
  Serial.print(F("OK autotune started target_kpa="));
  Serial.println(autotuneTargetKpa, 2);
}

void stopAutotune() {
  setPump(PUMP_OFF_PWM);
  setSolenoid(false);
  enterState(STATE_IDLE);
  Serial.println(F("OK autotune stopped"));
}

void finishAutotune() {
  float halfPeriodSum = 0.0f;
  for (uint8_t index = 1; index < AUTOTUNE_REQUIRED_CROSSINGS; index++) {
    halfPeriodSum += autotuneHalfPeriods[index];
  }

  const float averageHalfPeriod = halfPeriodSum / (float)(AUTOTUNE_REQUIRED_CROSSINGS - 1);
  const float ultimatePeriod = averageHalfPeriod * 2.0f;
  const float processAmplitude = max((autotunePeakHigh - autotunePeakLow) / 2.0f, 0.1f);
  const float relayAmplitude = ((float)AUTOTUNE_HIGH_PWM - (float)AUTOTUNE_LOW_PWM) / 2.0f;
  const float ultimateGain = (4.0f * relayAmplitude) / (PI * processAmplitude);

  kp = 0.45f * ultimateGain;
  ki = (1.2f * kp) / ultimatePeriod;
  kd = 0.075f * kp * ultimatePeriod;
  syncPidTunings();

  setPump(PUMP_OFF_PWM);
  setSolenoid(false);
  enterState(STATE_IDLE);
  strncpy(faultText, "none", sizeof(faultText));

  Serial.println(F("OK autotune complete"));
  printAutotuneGains(ultimateGain, ultimatePeriod);
}

void updateAutotune() {
  if (state != STATE_AUTOTUNE) return;

  if (millis() - stateStartedMs > AUTOTUNE_TIMEOUT_MS) {
    setFault("autotune timeout");
    Serial.println(F("ERR autotune timeout"));
    return;
  }

  if (vacuumKpa > autotunePeakHigh) autotunePeakHigh = vacuumKpa;
  if (vacuumKpa < autotunePeakLow) autotunePeakLow = vacuumKpa;

  bool crossed = false;
  if (autotuneHighPhase && vacuumKpa >= autotuneTargetKpa + AUTOTUNE_BAND_KPA) crossed = true;
  if (!autotuneHighPhase && vacuumKpa <= autotuneTargetKpa - AUTOTUNE_BAND_KPA) crossed = true;

  if (!crossed) return;

  const unsigned long now = millis();
  if (autotuneCrossings < AUTOTUNE_REQUIRED_CROSSINGS) {
    autotuneHalfPeriods[autotuneCrossings] = (float)(now - autotuneLastCrossMs) / 1000.0f;
  }
  autotuneCrossings++;
  autotuneLastCrossMs = now;
  autotuneHighPhase = !autotuneHighPhase;
  setPump(autotuneHighPhase ? AUTOTUNE_HIGH_PWM : AUTOTUNE_LOW_PWM);

  Serial.print(F("AUTOTUNE crossing="));
  Serial.print(autotuneCrossings);
  Serial.print(F(" vacuum_kpa="));
  Serial.println(vacuumKpa, 2);

  if (autotuneCrossings >= AUTOTUNE_REQUIRED_CROSSINGS) {
    finishAutotune();
  }
}

void handleCommand(char *line) {
  uppercase(line);
  char *context = NULL;
  char *command = strtok_r(line, " ,=\t", &context);
  if (command == NULL) return;

  if (strcmp(command, "HELP") == 0 || strcmp(command, "?") == 0) {
    printHelp();
  }
  else if (strcmp(command, "STATUS") == 0) {
    printStatus();
  }
  else if (strcmp(command, "SENSOR") == 0 || strcmp(command, "SENOSR") == 0 || strcmp(command, "READ") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    uint8_t requestedCount = value != NULL ? (uint8_t)clampFloat(atof(value), 1.0f, SENSOR_HISTORY_SAMPLES) : 1;
    printSensor(requestedCount);
  }
  else if (strcmp(command, "STREAM") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    streamStatus = value != NULL && strcmp(value, "ON") == 0;
    Serial.println(streamStatus ? F("OK stream on") : F("OK stream off"));
  }
  else if (strcmp(command, "SCREEN") == 0 || strcmp(command, "DISPLAY") == 0 || strcmp(command, "OLED") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    char *secondsValue = strtok_r(NULL, " ,=\t", &context);
    if (!screenAvailable) {
      Serial.println(F("ERR screen unavailable"));
    }
    else if (value != NULL && strcmp(value, "OFF") == 0) {
      stopScreen();
      Serial.println(F("OK screen off"));
    }
    else if (value != NULL && strcmp(value, "POT") == 0) {
      requestScreen(SCREEN_MODE_SETPOINT, SCREEN_ON_MS);
      Serial.println(F("OK screen pot"));
    }
    else if (value == NULL || strcmp(value, "ON") == 0 || strcmp(value, "STATS") == 0) {
      unsigned long durationMs = SCREEN_ON_MS;
      if (secondsValue != NULL) {
        durationMs = (unsigned long)max(1.0f, atof(secondsValue)) * 1000UL;
      }
      requestStatsScreen(durationMs);
      Serial.println(F("OK screen stats"));
    }
    else {
      Serial.println(F("ERR SCREEN arguments"));
    }
  }
  else if (strcmp(command, "SOURCE") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    if (value != NULL && strcmp(value, "SERIAL") == 0) {
      applySerialSetpoint(serialSetpointKpa);
      Serial.println(F("OK source serial"));
    }
    else {
      selectPotSetpointSource();
      Serial.println(F("OK source pot"));
    }
  }
  else if (strcmp(command, "SETPOINT") == 0 || strcmp(command, "SP") == 0) {
    bool ok = false;
    float value = nextFloatToken(&context, &ok);
    if (ok) {
      applySerialSetpoint(value);
      Serial.print(F("OK setpoint_kpa="));
      Serial.println(serialSetpointKpa, 2);
    }
    else {
      Serial.println(F("ERR missing setpoint"));
    }
  }
  else if (strcmp(command, "PID") == 0) {
    bool okKp = false;
    bool okKi = false;
    bool okKd = false;
    float newKp = nextFloatToken(&context, &okKp);
    float newKi = nextFloatToken(&context, &okKi);
    float newKd = nextFloatToken(&context, &okKd);
    if (okKp && okKi && okKd) {
      kp = max(0.0f, newKp);
      ki = max(0.0f, newKi);
      kd = max(0.0f, newKd);
      syncPidTunings();
      pidOutputPwm = pumpPwm;
      Serial.println(F("OK pid updated"));
    }
    else {
      Serial.println(F("ERR PID kp ki kd"));
    }
  }
  else if (strcmp(command, "FEEDFORWARD") == 0 || strcmp(command, "FF") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    if (value != NULL && strcmp(value, "OFF") == 0) {
      feedforwardEnabled = false;
      Serial.println(F("OK feedforward off"));
    }
    else if (value != NULL && strcmp(value, "STATUS") == 0) {
      printFeedforwardModel(feedforwardM, feedforwardB, feedforwardEnabled ? 1.0f : 0.0f, 0);
    }
    else if (value != NULL) {
      char *bValue = strtok_r(NULL, " ,=\t", &context);
      if (bValue != NULL) {
        feedforwardM = atof(value);
        feedforwardB = atof(bValue);
        feedforwardEnabled = true;
        Serial.println(F("OK feedforward updated"));
        printFeedforwardModel(feedforwardM, feedforwardB, 1.0f, 0);
      }
      else {
        Serial.println(F("ERR FF m b|OFF|STATUS"));
      }
    }
    else {
      Serial.println(F("ERR FF m b|OFF|STATUS"));
    }
  }
  else if (strcmp(command, "PIDRUN") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    if (value != NULL && strcmp(value, "OFF") == 0) {
      stopPidRun(F("OK pidrun off"));
    }
    else if (value != NULL) {
      char *solenoidValue = strtok_r(NULL, " ,=\t", &context);
      char *minValue = NULL;
      char *feedforwardValue = NULL;
      applySerialSetpoint(atof(value));
      pidrunSolenoidOpen = true;
      pidrunUseFeedforwardTrim = false;
      pidrunFeedforwardTrimPwm = DEFAULT_PIDRUN_FEEDFORWARD_TRIM_PWM;
      pidrunLog = false;
      if (solenoidValue != NULL &&
          (strcmp(solenoidValue, "OPEN") == 0 ||
           strcmp(solenoidValue, "ON") == 0 ||
           strcmp(solenoidValue, "CLOSED") == 0 ||
           strcmp(solenoidValue, "CLOSE") == 0 ||
           strcmp(solenoidValue, "OFF") == 0)) {
        pidrunSolenoidOpen = !(strcmp(solenoidValue, "CLOSED") == 0 ||
                               strcmp(solenoidValue, "CLOSE") == 0 ||
                               strcmp(solenoidValue, "OFF") == 0);
        minValue = strtok_r(NULL, " ,=\t", &context);
      }
      else {
        minValue = solenoidValue;
      }
      feedforwardValue = strtok_r(NULL, " ,=\t", &context);
      char *trimValue = strtok_r(NULL, " ,=\t", &context);
      pidrunMinPwm = minValue != NULL ? (uint8_t)clampFloat(atof(minValue), PUMP_OFF_PWM, PUMP_MAX_PWM) : PUMP_HOLD_MIN_PWM;
      if (feedforwardValue != NULL && strcmp(feedforwardValue, "FEEDFORWARD") == 0) {
        pidrunFeedforwardPwm = feedforwardPwmForKpa(serialSetpointKpa, pidrunMinPwm);
        pidrunUseFeedforwardTrim = feedforwardEnabled;
      }
      else if (feedforwardValue != NULL) {
        pidrunFeedforwardPwm = (uint8_t)clampFloat(atof(feedforwardValue), pidrunMinPwm, PUMP_MAX_PWM);
        pidrunUseFeedforwardTrim = true;
      }
      else {
        pidrunFeedforwardPwm = feedforwardPwmForKpa(serialSetpointKpa, pidrunMinPwm);
        pidrunUseFeedforwardTrim = feedforwardEnabled;
      }
      if (trimValue != NULL) {
        pidrunFeedforwardTrimPwm = clampDouble(atof(trimValue), 0.0, (double)PUMP_MAX_PWM);
      }
      setVacGood(false);
      setReleaseDone(false);
      setSolenoid(pidrunSolenoidOpen);
      setPump(pidrunFeedforwardPwm);
      enterState(STATE_PIDRUN);
      Serial.print(F("OK pidrun target_kpa="));
      Serial.print(serialSetpointKpa, 2);
      Serial.print(F(" solenoid="));
      Serial.print(pidrunSolenoidOpen ? F("OPEN") : F("CLOSED"));
      Serial.print(F(" min_pwm="));
      Serial.print(pidrunMinPwm);
      Serial.print(F(" feedforward_pwm="));
      Serial.print(pidrunFeedforwardPwm);
      Serial.print(F(" ff_trim="));
      Serial.print(pidrunUseFeedforwardTrim ? 1 : 0);
      Serial.print(F(" trim_pwm="));
      Serial.println(pidrunFeedforwardTrimPwm, 2);
    }
    else {
      Serial.println(F("ERR PIDRUN arguments; HELP"));
    }
  }
  else if (strcmp(command, "FFPID") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    if (value != NULL && strcmp(value, "OFF") == 0) {
      stopPidRun(F("OK ffpid off"));
    }
    else if (!feedforwardEnabled) {
      Serial.println(F("ERR feedforward disabled"));
    }
    else {
      bool logEnabled = DEFAULT_FFPID_LOG;
      float targetKpa = setpointKpa;
      if (value != NULL) {
        if (strcmp(value, "LOG") == 0 || strcmp(value, "TRUE") == 0 ||
            strcmp(value, "ON") == 0 || strcmp(value, "1") == 0) {
          logEnabled = true;
        }
        else {
          targetKpa = atof(value);
          char *logValue = strtok_r(NULL, " ,=\t", &context);
          logEnabled = logValue != NULL &&
                       (strcmp(logValue, "LOG") == 0 || strcmp(logValue, "TRUE") == 0 ||
                        strcmp(logValue, "ON") == 0 || strcmp(logValue, "1") == 0);
        }
      }
      startFeedforwardPid(targetKpa, logEnabled);
    }
  }
  else if (strcmp(command, "FFSWEEP") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    if (value != NULL && strcmp(value, "STOP") == 0) {
      stopFeedforwardSweep();
    }
    else {
      const float minimumKpa = value != NULL ? atof(value) : RELEASE_CLEAR_KPA;
      startFeedforwardSweep(minimumKpa);
    }
  }
  else if (strcmp(command, "AUTOTUNE") == 0) {
    char *value = strtok_r(NULL, " ,=\t", &context);
    if (value != NULL && strcmp(value, "STOP") == 0) {
      stopAutotune();
    }
    else if (value != NULL) {
      startAutotune(atof(value));
    }
    else {
      Serial.println(F("ERR AUTOTUNE kPa"));
    }
  }
  else if (strcmp(command, "MANUAL") == 0) {
    char *target = strtok_r(NULL, " ,=\t", &context);
    char *value = strtok_r(NULL, " ,=\t", &context);

    if (target != NULL && strcmp(target, "PUMP") == 0 && value != NULL) {
      uint8_t pwm = 0;
      if (strcmp(value, "ON") == 0) {
        pwm = PUMP_MAX_PWM;
      }
      else if (strcmp(value, "OFF") == 0) {
        pwm = PUMP_OFF_PWM;
      }
      else {
        pwm = (uint8_t)clampFloat(atof(value), 0.0f, 255.0f);
      }

      enterState(STATE_MANUAL);
      setVacGood(false);
      setReleaseDone(false);
      setPump(pwm);
      Serial.println(F("OK manual pump"));
    }
    else if (target != NULL && strcmp(target, "SOLENOID") == 0 && value != NULL) {
      const bool open = strcmp(value, "ON") == 0 || strcmp(value, "OPEN") == 0;
      const bool closed = strcmp(value, "OFF") == 0 || strcmp(value, "CLOSED") == 0 || strcmp(value, "CLOSE") == 0;
      if (open || closed) {
        enterState(STATE_MANUAL);
        setVacGood(false);
        setReleaseDone(false);
        setSolenoid(open);
        Serial.println(F("OK manual solenoid"));
      }
      else {
        Serial.println(F("ERR SOLENOID OPEN|CLOSED"));
      }
    }
    else {
      Serial.println(F("ERR MANUAL arguments"));
    }
  }
  else if (strcmp(command, "AUTO") == 0) {
    setPump(PUMP_OFF_PWM);
    setSolenoid(false);
    strncpy(faultText, "none", sizeof(faultText));
    enterState(STATE_IDLE);
    Serial.println(F("OK auto"));
  }
  else if (strcmp(command, "CLEAR") == 0) {
    strncpy(faultText, "none", sizeof(faultText));
    setPump(PUMP_OFF_PWM);
    setSolenoid(false);
    setVacGood(false);
    setReleaseDone(false);
    enterState(STATE_IDLE);
    Serial.println(F("OK clear"));
  }
  else {
    Serial.println(F("ERR unknown command"));
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char incoming = (char)Serial.read();

    if (incoming == '\r') continue;

    if (incoming == '\n') {
      serialBuffer[serialBufferIndex] = '\0';
      handleCommand(serialBuffer);
      serialBufferIndex = 0;
    }
    else if (serialBufferIndex < SERIAL_BUFFER_SIZE - 1) {
      serialBuffer[serialBufferIndex++] = incoming;
    }
    else {
      serialBufferIndex = 0;
      Serial.println(F("ERR command too long"));
    }
  }
}

void streamStatusIfNeeded() {
  if (!streamStatus) return;

  const unsigned long now = millis();
  if (now - lastStatusMs < STATUS_STREAM_MS) return;
  lastStatusMs = now;
  printStatus();
}

void setup() {
  pinMode(PIN_SOLENOID, OUTPUT);
  pinMode(PIN_PUMP_PWM, OUTPUT);
  pinMode(PIN_PICK_REQUEST, INPUT);
  pinMode(PIN_RELEASE_REQUEST, INPUT);

  filteredPotAdc8 = analogRead(PIN_SETPOINT_POT) * 8;
  confirmedPotSetpointKpa = potRawToSetpointKpa(filteredPotAdc8 / 8);
  lastDisplayedSetpointKpa = confirmedPotSetpointKpa;
  pendingPotSetpointKpa = confirmedPotSetpointKpa;
  pendingPotSetpointSinceMs = millis();
  setpointKpa = confirmedPotSetpointKpa;

  pumpPid.SetSampleTime(PID_SAMPLE_MS);
  pumpPid.SetOutputLimits(PUMP_OFF_PWM, PUMP_MAX_PWM);
  pumpPid.SetMode(MANUAL);

  setPump(PUMP_OFF_PWM);
  setSolenoid(false);
  setVacGood(false);
  setReleaseDone(false);

  for (uint8_t index = 0; index < FILTER_SAMPLES; index++) {
    sensorSamples[index] = analogRead(PIN_SENSOR);
  }
  sensorFilterPrimed = true;

  Serial.begin(SERIAL_BAUD);
  initializeScreen();
  strncpy(faultText, "none", sizeof(faultText));
  enterState(STATE_IDLE);
  Serial.println(F("SuctionController ready"));
}

void loop() {
  updateAnalog();
  updateRequests();
  readSerial();
  updateHandshakeState();
  updateFeedforwardSweep();
  updateAutotune();
  streamStatusIfNeeded();
  updateScreen();
}
