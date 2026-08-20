/*
 * Arduino Opta Water Pressure Controller - M4 Core (Local PLC)
 * ============================================================
 * Runs ONLY local control: sensors, faults, mode switch, pump relay.
 * Never touches Ethernet/MQTT, so broker outages cannot stall the PLC.
 *
 * Upload target:
 *   Tools > Flash Split: 1.5MB M7 + 0.5MB M4
 *   Tools > Target Core: M4 Coprocessor
 *
 * Pair with M7_Network sketch on the Main Core.
 *
 * RPC API exposed to M7 (pull-based; M4 never waits on network):
 *   getPressure() -> float
 *   getAmps()     -> float
 *   getDepth1()   -> float
 *   getDepth2()   -> float
 *   getPump()     -> int (0/1)
 *   getFault()    -> int (FaultState)
 *   getMode()     -> int (OperationMode)
 *   applyReset()  -> int
 *   applyMode(int)-> int
 */

#include <RPC.h>

// ============== CONFIGURATION ==============

// Sensor Calibration
const float PRESSURE_MAX = 91.8;
const float PRESSURE_MIN = 0.0;
const float AMP_MAX = 20.0;
const float AMP_MIN = 0.0;
const float DEPTH_MAX = 2.0;
const float DEPTH_MIN = 0.0;

// Fault Thresholds
const float LOW_PRESSURE_THRESHOLD = 30.0;
const float HIGH_PRESSURE_CUTOUT = 60.0;
const float AUTO_PRESSURE_CUTIN = 50.0;
const unsigned long PRESSURE_GRACE_PERIOD = 6000;
const float OVERCURRENT_THRESHOLD = 11.0;
const float UNDERCURRENT_THRESHOLD = 9.2;
const unsigned long UNDERCURRENT_DELAY = 6000;
const unsigned long OVERCURRENT_DELAY = 6000;

// Timing
const unsigned long DEBOUNCE_DELAY = 50;
const unsigned long STATUS_PRINT_INTERVAL = 10000;

// Analog Input Filtering
const int FILTER_WINDOW_SIZE = 20;
const unsigned long FILTER_SAMPLE_INTERVAL = 100;

// ============== PIN DEFINITIONS ==============

#define PRESSURE_PIN A0
#define AMP_PIN      A1
#define DEPTH_PIN_1  A3
#define DEPTH_PIN_2  A4

#define RESET_BUTTON     A5
#define MODE_SELECT_A    A6
#define MODE_SELECT_B    A7

#define PUMP_RELAY  D0
#define FAULT_LIGHT D1

#define LED_LOW_PRESSURE   LED_D0
#define LED_HIGH_PRESSURE  LED_D1
#define LED_OVERCURRENT    LED_D2
#define LED_UNDERCURRENT   LED_D3

// ============== ENUMS ==============

enum OperationMode {
  MODE_OFF = 0,
  MODE_PRIME = 1,
  MODE_AUTO = 2
};

enum FaultState {
  FAULT_NONE = 0,
  FAULT_LOW_PRESSURE = 1,
  FAULT_OVERCURRENT = 2,
  FAULT_UNDERCURRENT = 3,
  FAULT_HIGH_PRESSURE = 4
};

// ============== ANALOG FILTER ==============

class AnalogFilter {
private:
  float samples[FILTER_WINDOW_SIZE];
  int currentIndex;
  int sampleCount;
  unsigned long lastSampleTime;

public:
  AnalogFilter() : currentIndex(0), sampleCount(0), lastSampleTime(0) {
    for (int i = 0; i < FILTER_WINDOW_SIZE; i++) {
      samples[i] = 0.0;
    }
  }

  void addSample(float value) {
    unsigned long now = millis();
    if (now - lastSampleTime >= FILTER_SAMPLE_INTERVAL) {
      samples[currentIndex] = value;
      currentIndex = (currentIndex + 1) % FILTER_WINDOW_SIZE;
      if (sampleCount < FILTER_WINDOW_SIZE) {
        sampleCount++;
      }
      lastSampleTime = now;
    }
  }

  float getAverage() const {
    if (sampleCount == 0) return 0.0;
    float sum = 0.0;
    for (int i = 0; i < sampleCount; i++) {
      sum += samples[i];
    }
    return sum / sampleCount;
  }

  bool isReady() const {
    return sampleCount >= FILTER_WINDOW_SIZE;
  }
};

// ============== GLOBALS ==============

AnalogFilter pressureFilter;
AnalogFilter ampsFilter;
AnalogFilter depth1Filter;
AnalogFilter depth2Filter;

OperationMode operationMode = MODE_OFF;
bool pumpState = false;
float currentPressure = 0.0;
float currentAmps = 0.0;
float currentDepth1 = 0.0;
float currentDepth2 = 0.0;

FaultState faultState = FAULT_NONE;
unsigned long overcurrentStartTime = 0;
bool overcurrentTiming = false;
unsigned long undercurrentStartTime = 0;
bool undercurrentTiming = false;
unsigned long pressureGraceEndTime = 0;

unsigned long lastButtonRead = 0;
unsigned long lastResetButtonRead = 0;
unsigned long lastModeRead = 0;
unsigned long lastStatusPrint = 0;
bool lastButtonState = LOW;
bool lastResetButtonState = HIGH;

// ============== FORWARD DECLARATIONS ==============

void readSensors();
void checkModeSelector();
void checkResetButton();
void checkExternalResetButton();
void checkFaults();
void updatePumpOutput();
void setOperationMode(OperationMode newMode);
void resetFault();
void triggerFault(FaultState fault);
void updateStatusLEDs();
const char* getModeString(OperationMode mode);
const char* getFaultString(FaultState fault);
inline float mapFloat(float x, float inMin, float inMax, float outMin, float outMax);

// ============== RPC HANDLERS (called by M7) ==============

float rpcGetPressure() { return currentPressure; }
float rpcGetAmps() { return currentAmps; }
float rpcGetDepth1() { return currentDepth1; }
float rpcGetDepth2() { return currentDepth2; }
int rpcGetPump() { return pumpState ? 1 : 0; }
int rpcGetFault() { return (int)faultState; }
int rpcGetMode() { return (int)operationMode; }

int rpcApplyReset() {
  resetFault();
  return 1;
}

int rpcApplyMode(int mode) {
  if (mode < MODE_OFF || mode > MODE_AUTO) {
    return 0;
  }
  setOperationMode((OperationMode)mode);
  return 1;
}

// ============== SETUP / LOOP ==============

void setup() {
  // M4 has no USB serial; forward prints to M7 via RPC serial bridge.
  RPC.begin();

  pinMode(PUMP_RELAY, OUTPUT);
  pinMode(FAULT_LIGHT, OUTPUT);
  digitalWrite(PUMP_RELAY, LOW);
  digitalWrite(FAULT_LIGHT, LOW);
  pumpState = false;

  pinMode(LED_LOW_PRESSURE, OUTPUT);
  pinMode(LED_HIGH_PRESSURE, OUTPUT);
  pinMode(LED_OVERCURRENT, OUTPUT);
  pinMode(LED_UNDERCURRENT, OUTPUT);
  updateStatusLEDs();

  pinMode(BTN_USER, INPUT);
  pinMode(RESET_BUTTON, INPUT);
  pinMode(MODE_SELECT_A, INPUT);
  pinMode(MODE_SELECT_B, INPUT);

  analogReadResolution(12);

  RPC.bind("getPressure", rpcGetPressure);
  RPC.bind("getAmps", rpcGetAmps);
  RPC.bind("getDepth1", rpcGetDepth1);
  RPC.bind("getDepth2", rpcGetDepth2);
  RPC.bind("getPump", rpcGetPump);
  RPC.bind("getFault", rpcGetFault);
  RPC.bind("getMode", rpcGetMode);
  RPC.bind("applyReset", rpcApplyReset);
  RPC.bind("applyMode", rpcApplyMode);

  RPC.println("M4: Local PLC control ready (network isolated)");
}

void loop() {
  // Local control only — no network work on this core.
  readSensors();
  checkModeSelector();
  checkResetButton();
  checkExternalResetButton();
  checkFaults();
  updatePumpOutput();

  unsigned long now = millis();
  if (now - lastStatusPrint >= STATUS_PRINT_INTERVAL) {
    lastStatusPrint = now;
    RPC.print("M4 P: ");
    RPC.print(currentPressure, 1);
    RPC.print(" PSI | A: ");
    RPC.print(currentAmps, 2);
    RPC.print(" | Mode: ");
    RPC.print(getModeString(operationMode));
    RPC.print(" | Pump: ");
    RPC.print(pumpState ? "ON" : "OFF");
    RPC.print(" | Fault: ");
    RPC.println(getFaultString(faultState));
  }
}

// ============== SENSOR READING ==============

void readSensors() {
  const int rawPressure = analogRead(PRESSURE_PIN);
  const int rawAmps = analogRead(AMP_PIN);
  const int rawDepth1 = analogRead(DEPTH_PIN_1);
  const int rawDepth2 = analogRead(DEPTH_PIN_2);

  const float voltagePressure = (rawPressure * 10.0) / 4095.0;
  const float voltageAmps = (rawAmps * 10.0) / 4095.0;
  const float voltageDepth1 = (rawDepth1 * 10.0) / 4095.0;
  const float voltageDepth2 = (rawDepth2 * 10.0) / 4095.0;

  float instantPressure = constrain(mapFloat(voltagePressure, 0.0, 10.0, PRESSURE_MIN, PRESSURE_MAX), PRESSURE_MIN, PRESSURE_MAX);
  float instantAmps = constrain(mapFloat(voltageAmps, 0.0, 10.0, AMP_MIN, AMP_MAX), AMP_MIN, AMP_MAX);
  float instantDepth1 = constrain(mapFloat(voltageDepth1, 2.0, 10.0, DEPTH_MIN, DEPTH_MAX), DEPTH_MIN, DEPTH_MAX);
  float instantDepth2 = constrain(mapFloat(voltageDepth2, 2.0, 10.0, DEPTH_MIN, DEPTH_MAX), DEPTH_MIN, DEPTH_MAX);

  pressureFilter.addSample(instantPressure);
  ampsFilter.addSample(instantAmps);
  depth1Filter.addSample(instantDepth1);
  depth2Filter.addSample(instantDepth2);

  currentPressure = pressureFilter.isReady() ? pressureFilter.getAverage() : instantPressure;
  currentAmps = ampsFilter.isReady() ? ampsFilter.getAverage() : instantAmps;
  currentDepth1 = depth1Filter.isReady() ? depth1Filter.getAverage() : instantDepth1;
  currentDepth2 = depth2Filter.isReady() ? depth2Filter.getAverage() : instantDepth2;
}

inline float mapFloat(float x, float inMin, float inMax, float outMin, float outMax) {
  return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

// ============== BUTTONS / MODE ==============

void checkResetButton() {
  const unsigned long now = millis();
  if (now - lastButtonRead < DEBOUNCE_DELAY) return;
  lastButtonRead = now;

  const bool buttonState = digitalRead(BTN_USER);
  if (!lastButtonState && buttonState && operationMode != MODE_PRIME) {
    RPC.println("M4: USER button pressed - resetting fault");
    resetFault();
  }
  lastButtonState = buttonState;
}

void checkExternalResetButton() {
  const unsigned long now = millis();
  if (now - lastResetButtonRead < DEBOUNCE_DELAY) return;
  lastResetButtonRead = now;

  const bool buttonState = digitalRead(RESET_BUTTON);
  if (lastResetButtonState && !buttonState && operationMode != MODE_PRIME) {
    RPC.println("M4: External RESET pressed - resetting fault");
    resetFault();
  }
  lastResetButtonState = buttonState;
}

void checkModeSelector() {
  const unsigned long now = millis();
  if (now - lastModeRead < DEBOUNCE_DELAY) return;
  lastModeRead = now;

  const bool pinA = digitalRead(MODE_SELECT_A);
  const bool pinB = digitalRead(MODE_SELECT_B);
  OperationMode newMode;
  const uint8_t pattern = (pinA << 1) | pinB;

  switch (pattern) {
    case 0b11: newMode = MODE_OFF; break;
    case 0b01: newMode = MODE_PRIME; break;
    case 0b10: newMode = MODE_AUTO; break;
    default:   newMode = MODE_OFF; break;
  }

  if (newMode != operationMode) {
    setOperationMode(newMode);
  }
}

void setOperationMode(OperationMode newMode) {
  if (operationMode == newMode) return;

  operationMode = newMode;
  RPC.print("M4: Mode changed to: ");
  RPC.println(getModeString(operationMode));

  if (newMode == MODE_OFF && faultState != FAULT_NONE) {
    RPC.println("M4: Cycling to OFF - clearing fault");
    resetFault();
  }

  updatePumpOutput();
}

const char* getModeString(OperationMode mode) {
  switch (mode) {
    case MODE_OFF:   return "OFF";
    case MODE_PRIME: return "PRIME";
    case MODE_AUTO:  return "AUTO";
    default:         return "UNKNOWN";
  }
}

// ============== FAULTS ==============

void checkFaults() {
  if (operationMode == MODE_OFF || faultState != FAULT_NONE) return;

  const unsigned long now = millis();

  if (operationMode == MODE_PRIME) {
    if (overcurrentTiming) overcurrentTiming = false;
    if (undercurrentTiming) undercurrentTiming = false;
    return;
  }

  if (pumpState && currentPressure >= HIGH_PRESSURE_CUTOUT) {
    pumpState = false;
    digitalWrite(PUMP_RELAY, LOW);
    RPC.print("M4 AUTO: High pressure cutout at ");
    RPC.print(currentPressure);
    RPC.println(" PSI");
    return;
  }

  if (!pumpState && currentPressure <= AUTO_PRESSURE_CUTIN) {
    pumpState = true;
    digitalWrite(PUMP_RELAY, HIGH);
    RPC.print("M4 AUTO: Pressure cut in at ");
    RPC.print(currentPressure);
    RPC.println(" PSI");
    pressureGraceEndTime = now + PRESSURE_GRACE_PERIOD;
    RPC.println("M4: Starting pressure grace period");
  }

  const bool inGracePeriod = (pressureGraceEndTime > 0 && now < pressureGraceEndTime);
  if (!inGracePeriod) {
    if (pressureGraceEndTime > 0) {
      RPC.println("M4: Pressure grace period ended");
      pressureGraceEndTime = 0;
    }
    if (pumpState && currentPressure < LOW_PRESSURE_THRESHOLD) {
      triggerFault(FAULT_LOW_PRESSURE);
      return;
    }
  }

  if (currentAmps > OVERCURRENT_THRESHOLD) {
    if (!overcurrentTiming) {
      overcurrentTiming = true;
      overcurrentStartTime = now;
      RPC.println("M4: Overcurrent detected, starting timer...");
    } else if (now - overcurrentStartTime >= OVERCURRENT_DELAY) {
      triggerFault(FAULT_OVERCURRENT);
      return;
    }
  } else if (overcurrentTiming) {
    RPC.println("M4: Current normalized, overcurrent timer reset");
    overcurrentTiming = false;
  }

  if (pumpState && currentAmps <= UNDERCURRENT_THRESHOLD) {
    if (!undercurrentTiming) {
      undercurrentTiming = true;
      undercurrentStartTime = now;
      RPC.println("M4: Undercurrent detected, starting timer...");
    } else if (now - undercurrentStartTime >= UNDERCURRENT_DELAY) {
      triggerFault(FAULT_UNDERCURRENT);
    }
  } else if (undercurrentTiming) {
    RPC.println("M4: Current normalized, undercurrent timer reset");
    undercurrentTiming = false;
  }
}

void triggerFault(FaultState fault) {
  faultState = fault;
  pumpState = false;
  digitalWrite(PUMP_RELAY, LOW);
  digitalWrite(FAULT_LIGHT, HIGH);
  updateStatusLEDs();

  RPC.print("M4 !!! FAULT: ");
  RPC.println(getFaultString(fault));
}

void resetFault() {
  if (faultState == FAULT_NONE) {
    RPC.println("M4: No fault to reset");
    return;
  }

  RPC.println("M4: Fault cleared - starting pressure grace period");
  faultState = FAULT_NONE;
  overcurrentTiming = false;
  undercurrentTiming = false;
  pressureGraceEndTime = millis() + PRESSURE_GRACE_PERIOD;
  digitalWrite(FAULT_LIGHT, LOW);
  updateStatusLEDs();
}

const char* getFaultString(FaultState fault) {
  switch (fault) {
    case FAULT_LOW_PRESSURE:  return "LOW_PRESSURE";
    case FAULT_HIGH_PRESSURE: return "HIGH_PRESSURE";
    case FAULT_OVERCURRENT:   return "OVERCURRENT";
    case FAULT_UNDERCURRENT:  return "UNDERCURRENT";
    default:                  return "OK";
  }
}

void updateStatusLEDs() {
  digitalWrite(LED_LOW_PRESSURE, faultState == FAULT_LOW_PRESSURE);
  digitalWrite(LED_HIGH_PRESSURE, faultState == FAULT_HIGH_PRESSURE);
  digitalWrite(LED_OVERCURRENT, faultState == FAULT_OVERCURRENT);
  digitalWrite(LED_UNDERCURRENT, faultState == FAULT_UNDERCURRENT);
}

// ============== PUMP CONTROL ==============

void updatePumpOutput() {
  bool shouldRun = false;

  switch (operationMode) {
    case MODE_OFF:
      shouldRun = false;
      break;

    case MODE_PRIME: {
      bool resetButtonHeld = (digitalRead(BTN_USER) == HIGH) || (digitalRead(RESET_BUTTON) == LOW);
      if (currentPressure >= HIGH_PRESSURE_CUTOUT) {
        shouldRun = false;
        if (pumpState) {
          RPC.print("M4 PRIME: Pressure cutout at ");
          RPC.print(currentPressure);
          RPC.println(" PSI");
        }
      } else {
        shouldRun = resetButtonHeld;
      }
      break;
    }

    case MODE_AUTO:
      if (faultState != FAULT_NONE) {
        shouldRun = false;
      } else {
        return;
      }
      break;
  }

  if (shouldRun != pumpState) {
    pumpState = shouldRun;
    digitalWrite(PUMP_RELAY, pumpState ? HIGH : LOW);
    RPC.print("M4 Pump: ");
    RPC.println(pumpState ? "ON" : "OFF");
  }
}
