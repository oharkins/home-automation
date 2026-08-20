/*
 * LEGACY SINGLE-CORE SKETCH
 * =========================
 * Prefer the dual-core split:
 *   ../M4_Control/M4_Control.ino   (local PLC)
 *   ../M7_Network/M7_Network.ino   (Ethernet/MQTT)
 *
 * This monolithic sketch keeps control + MQTT on one core and is retained
 * only as a fallback / reference.
 *
 * Arduino Opta Water Pressure Controller
 * With Home Assistant MQTT Auto-Discovery & Fault Protection
 *
 * Features:
 * - Reads 0-10V pressure sensor on I1 (A0)
 * - Reads 0-10V / 0-20A current sensor on I2 (A1)
 * - Reads 4-20mA water depth sensor 1 on I4 (A3) - 0-2m range
 * - Reads 4-20mA water depth sensor 2 on I5 (A4) - 0-2m range
 * - Controls pump via Relay 1 (D0)
 * - Fault indicator light on Relay 2 (D1)
 * - User button (BTN_USER) for fault reset
 * - 3-position mode selector on I7 (A6) and I8 (A7)
 * - Front panel status LEDs:
 *     LED 1: Low Pressure fault
 *     LED 2: High Pressure fault
 *     LED 3: Overcurrent fault
 *     LED 4: Undercurrent fault
 * - Publishes pressure, amps, depth1, depth2, pump status, fault status to MQTT
 * - Subscribes to MQTT for mode changes and reset commands
 * - Home Assistant auto-discovery
 * - Non-blocking network: local control works even if network is down
 *
 * Physical Control Panel Wiring:
 * ==============================
 * 
 * RESET BUTTON:
 * - Built-in USER button on the Opta (BTN_USER) - internal pull-up
 * - External reset button on I6 (A5) - REQUIRES EXTERNAL 10K PULL-UP RESISTOR
 *   - Connect 10K resistor from I6 to +V (use +24V, +5V, or +3.3V available on Opta)
 *   - Connect button between I6 and GND
 *   - Button press pulls pin LOW to trigger reset
 * - Either button press will clear any fault condition
 * 
 * MODE SELECTOR (I7 / A6 and I8 / A7):
 * - REQUIRES EXTERNAL 10K PULL-UP RESISTORS (Opta analog inputs don't support internal pull-ups)
 * - Use a 3-position rotary switch with common ground
 * - Pin states determine operation mode:
 * 
 *   Position | Pin A (I7) | Pin B (I8) | Mode
 *   ---------|------------|------------|------
 *      1     |   HIGH     |   HIGH     | OFF
 *      2     |   LOW      |   HIGH     | PRIME (Manual Priming)
 *      3     |   HIGH     |   LOW      | AUTO
 * 
 * Wiring Example for 3-Position Rotary Switch:
 *   - Add 10K resistor from I7 to +V (use +24V, +5V, or +3.3V available on Opta)
 *   - Add 10K resistor from I8 to +V
 *   - Connect common terminal of rotary switch to GND
 *   - Position 1: No connection (both pins HIGH via pull-ups) = OFF
 *   - Position 2: Connect to I7 (grounds Pin A) = PRIME
 *   - Position 3: Connect to I8 (grounds Pin B) = AUTO
 * 
 * Alternative: Use two SPST toggle switches:
 *   - Add 10K pull-up resistors as above
 *   - Switch A between I7 and GND
 *   - Switch B between I8 and GND
 *   - Both OFF (HIGH/HIGH) = OFF mode
 *   - Switch A ON (LOW/HIGH) = PRIME mode
 *   - Switch B ON (HIGH/LOW) = AUTO mode
 *
 * Operation Modes:
 * - OFF:   Pump is completely off, all fault checking disabled
 *          - Cycling to OFF mode automatically clears any active faults
 * - PRIME: Pump runs ONLY while Reset Button is held down (momentary operation)
 *          - Ignores all fault conditions (low pressure, undercurrent, overcurrent)
 *          - Automatically stops pump when pressure reaches 60 PSI (no fault triggered)
 *          - Purpose: Safe manual priming without triggering faults
 * - AUTO:  Automatic pressure control with full fault protection
 *          - Pump turns ON when pressure drops to 40 PSI (cut in)
 *          - Pump turns OFF when pressure reaches 60 PSI (cut out)
 *          - All fault checks active (low pressure, overcurrent, undercurrent)
 *
 * Fault Protection:
 * - LOW PRESSURE:  Faults if pressure < 30 PSI while pump is running (AUTO mode only)
 * - HIGH PRESSURE: Cutout at 60 PSI in AUTO mode (automatic), stops pump at 60 PSI in PRIME mode (no fault)
 * - AUTO MODE:     Cut in at 40 PSI, cut out at 60 PSI (automatic pressure control)
 * - OVERCURRENT:   Faults if amps > 10A for more than 6 seconds (AUTO mode only)
 * - UNDERCURRENT:  Faults if amps <= 3A for more than 6 seconds while running (AUTO mode only)
 * - Reset via USER button, cycling mode selector to OFF, or MQTT reset command
 * - PRIME MODE:    Ignores all faults, stops pump at 60 PSI automatically
 *
 * MQTT Topics:
 *   Publish:
 *     opta/pump/pressure     - Current pressure (PSI)
 *     opta/pump/amps         - Current draw in amps
 *     opta/pump/depth1       - Water depth sensor 1 in meters (0-2m)
 *     opta/pump/depth2       - Water depth sensor 2 in meters (0-2m)
 *     opta/pump/status       - "ON" or "OFF"
 *     opta/pump/fault        - "OK", "LOW_PRESSURE", "OVERCURRENT", or "UNDERCURRENT"
 *     opta/pump/mode         - "OFF", "PRIME", or "AUTO"
 *     opta/pump/availability - "online" or "offline"
 *   Subscribe:
 *     opta/pump/reset        - "RESET" to clear fault
 *     opta/pump/mode/set     - "OFF", "PRIME", or "AUTO" to change operation mode
 */

/*
 * BOARD SETUP - IMPORTANT!
 * ========================
 * This code requires the "Arduino Mbed OS Opta Boards" core (stable).
 * The newer Zephyr core (0.52.0) has different Ethernet APIs.
 *
 * To install the correct core:
 * 1. Tools > Board > Boards Manager
 * 2. Search "Mbed OS Opta"
 * 3. Install "Arduino Mbed OS Opta Boards" (NOT the Zephyr version)
 * 4. Select: Tools > Board > Arduino Mbed OS Opta Boards > Arduino Opta
 *
 * Required Libraries (via Library Manager):
 * - ArduinoMqttClient
 * - Arduino_JSON
 */

#include <Ethernet.h>
#include <ArduinoMqttClient.h>
#include <Arduino_JSON.h>

// ============== OPTA STATUS LED PINS ==============
// The 4 green status LEDs on the Opta front panel
// These are predefined in the Opta core as LED_D0, LED_D1, LED_D2, LED_D3
// Mapping to our application:
// LED_D0 = Status LED 1 (Low Pressure fault indicator)
// LED_D1 = Status LED 2 (High Pressure fault indicator)
// LED_D2 = Status LED 3 (Overcurrent fault indicator)
// LED_D3 = Status LED 4 (Undercurrent fault indicator)
// Note: When no faults, all LEDs off except system monitoring via serial

// ============== CONFIGURATION ==============

// Network Settings
byte mac[] = { 0xA8, 0x61, 0x0A, 0x50, 0xA6, 0xB7 };  // Non-const required by Ethernet library
const IPAddress ip(10, 58, 82, 99);
const IPAddress gateway(10, 58, 82, 1);
const IPAddress subnet(255, 255, 255, 0);

// MQTT Settings
const char* mqttBroker = "10.58.82.15";
const int mqttPort = 1883;
const char* mqttUser = "mqtt-opta-pumpcontroller";
const char* mqttPass = "8u074mE6c7DboefkasSJff8IpdjptEJ4w";

// Device Info (for Home Assistant)
const char* deviceName = "Water Pump Controller";
const char* deviceId = "opta_pump";
const char* manufacturer = "Arduino";
const char* model = "Opta";

// MQTT Topics
const char* topicPressure     = "opta/pump/pressure";
const char* topicAmps         = "opta/pump/amps";
const char* topicDepth1       = "opta/pump/depth1";
const char* topicDepth2       = "opta/pump/depth2";
const char* topicStatus       = "opta/pump/status";
const char* topicFault        = "opta/pump/fault";
const char* topicReset        = "opta/pump/reset";
const char* topicAvailability = "opta/pump/availability";
const char* topicMode         = "opta/pump/mode";
const char* topicModeCommand  = "opta/pump/mode/set";

// Sensor Calibration
const float PRESSURE_MAX = 91.8;    // Calibrated: with 81.6 controller read 53.3 when gauge read 60 (81.6 * 60/53.3)
const float PRESSURE_MIN = 0.0;
const float AMP_MAX = 20.0;
const float AMP_MIN = 0.0;
const float DEPTH_MAX = 2.0;      // meters - max depth
const float DEPTH_MIN = 0.0;      // meters - min depth

// Fault Thresholds
const float LOW_PRESSURE_THRESHOLD = 30.0;    // PSI - fault if below this
const float HIGH_PRESSURE_CUTOUT = 60.0;      // PSI - cutout if above this (both ON and AUTO modes)
const float AUTO_PRESSURE_CUTIN = 50.0;       // PSI - cut in at this pressure (AUTO mode only)
const unsigned long PRESSURE_GRACE_PERIOD = 6000; // ms - gives time for the pump to build pressure and be above the LOW_PRESSURE_THRESHOLD
const float OVERCURRENT_THRESHOLD = 11.0;     // Amps - fault if above this
const float UNDERCURRENT_THRESHOLD = 9.2;     // Amps - fault if below this when running
const unsigned long UNDERCURRENT_DELAY = 6000; // ms - must be below for this duration
const unsigned long OVERCURRENT_DELAY = 6000; // ms - must exceed for this duration


// Timing (all const for optimization)
const unsigned long PUBLISH_INTERVAL = 10000; // ms - MQTT Publish Frequency
const unsigned long RECONNECT_INTERVAL = 5000;
const unsigned long DEBOUNCE_DELAY = 50;
const unsigned long ETH_CHECK_INTERVAL = 1000;
const unsigned long MQTT_CONNECT_TIMEOUT = 500;  // Keep reconnect attempts short so control loop stays responsive


// Analog Input Filtering
const int FILTER_WINDOW_SIZE = 20;        // Number of samples to average
const unsigned long FILTER_SAMPLE_INTERVAL = 100;  // ms between samples (20 samples * 100ms = 2 seconds)

// ============== PIN DEFINITIONS ==============

// Analog Inputs
#define PRESSURE_PIN A0      // I1 - Pressure sensor 0-10V
#define AMP_PIN      A1      // I2 - Current sensor 0-10V
#define DEPTH_PIN_1  A3      // I4 - Water depth sensor 1, 4-20mA (0-2m)
#define DEPTH_PIN_2  A4      // I5 - Water depth sensor 2, 4-20mA (0-2m)

// Digital Inputs
#define RESET_BUTTON     A5  // I6 - External reset button (REQUIRES EXTERNAL 10K PULL-UP to +3.3V or +5V)
#define MODE_SELECT_A    A6  // I7 - Mode selector bit 0 (REQUIRES EXTERNAL 10K PULL-UP to +3.3V or +5V)
#define MODE_SELECT_B    A7  // I8 - Mode selector bit 1 (REQUIRES EXTERNAL 10K PULL-UP to +3.3V or +5V)

// IMPORTANT: Opta analog inputs (A3-A7) do NOT support INPUT_PULLUP!
// You MUST add external 10K pull-up resistors:
//   - Connect 10K resistor from I7 to +V (use Opta's +24V or external +5V/+3.3V)
//   - Connect 10K resistor from I8 to +V
//   - Connect switches to pull pins to GND
//
// Mode selector truth table (active LOW with EXTERNAL pull-ups):
// A=HIGH, B=HIGH (11) = OFF mode
// A=LOW,  B=HIGH (01) = PRIME mode (manual priming)
// A=HIGH, B=LOW  (10) = AUTO mode
// A=LOW,  B=LOW  (00) = Reserved/unused

// Relay Outputs
#define PUMP_RELAY  D0       // Relay 1 - Pump control
#define FAULT_LIGHT D1       // Relay 2 - Fault indicator light

// Status LEDs (front panel) - mapped to Opta status LEDs
#define LED_LOW_PRESSURE   LED_D0   // LED 1 - Low pressure fault
#define LED_HIGH_PRESSURE  LED_D1   // LED 2 - High pressure fault
#define LED_OVERCURRENT    LED_D2   // LED 3 - Overcurrent fault
#define LED_UNDERCURRENT   LED_D3   // LED 4 - Undercurrent fault

// ============== OPERATION MODES ==============

enum OperationMode {
  MODE_OFF,   // Pump off, all faults ignored
  MODE_PRIME, // Pump runs while reset button held, ignores all faults, stops at 60 PSI
  MODE_AUTO   // Normal automatic operation with all fault protections
};

// ============== FAULT STATES ==============

enum FaultState {
  FAULT_NONE,
  FAULT_LOW_PRESSURE,
  FAULT_OVERCURRENT,
  FAULT_UNDERCURRENT,
  FAULT_HIGH_PRESSURE
};

// ============== ANALOG INPUT FILTER CLASS ==============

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
  
  // Add a new sample if enough time has passed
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
  
  // Get the averaged value
  float getAverage() const {
    if (sampleCount == 0) return 0.0;
    
    float sum = 0.0;
    for (int i = 0; i < sampleCount; i++) {
      sum += samples[i];
    }
    return sum / sampleCount;
  }
  
  // Check if filter is fully populated
  bool isReady() const {
    return sampleCount >= FILTER_WINDOW_SIZE;
  }
  
  // Reset the filter
  void reset() {
    currentIndex = 0;
    sampleCount = 0;
    lastSampleTime = 0;
  }
};

// ============== GLOBAL VARIABLES ==============

EthernetClient ethClient;
MqttClient mqttClient(ethClient);

// Analog input filters
AnalogFilter pressureFilter;
AnalogFilter ampsFilter;
AnalogFilter depth1Filter;
AnalogFilter depth2Filter;

OperationMode operationMode = MODE_OFF;  // Default to Off mode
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
unsigned long pressureGraceEndTime = 0;  // Time when pressure grace period ends

unsigned long lastPublish = 0;
unsigned long lastReconnect = 0;
unsigned long lastButtonRead = 0;
unsigned long lastResetButtonRead = 0;
unsigned long lastModeRead = 0;
unsigned long lastEthCheck = 0;
bool lastButtonState = LOW;
bool lastResetButtonState = HIGH;  // External button is pulled HIGH, pressed = LOW
bool ethConnected = false;
bool mqttConfigured = false;
bool haDiscoverySent = false;

// ============== SETUP ==============

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Serial.println("=================================");
  Serial.println("Opta Water Pressure Controller");
  Serial.println("With Fault Protection");
  Serial.println("=================================");

  // Initialize relay outputs
  pinMode(PUMP_RELAY, OUTPUT);
  pinMode(FAULT_LIGHT, OUTPUT);
  digitalWrite(PUMP_RELAY, LOW);
  digitalWrite(FAULT_LIGHT, LOW);
  pumpState = false;

  // Initialize status LEDs
  pinMode(LED_LOW_PRESSURE, OUTPUT);
  pinMode(LED_HIGH_PRESSURE, OUTPUT);
  pinMode(LED_OVERCURRENT, OUTPUT);
  pinMode(LED_UNDERCURRENT, OUTPUT);
  updateStatusLEDs();  // Set initial LED state

  // Initialize button inputs
  pinMode(BTN_USER, INPUT);                 // Built-in USER button
  pinMode(RESET_BUTTON, INPUT);             // I6 - external pull-up required
  pinMode(MODE_SELECT_A, INPUT);            // I7 - external pull-up required
  pinMode(MODE_SELECT_B, INPUT);            // I8 - external pull-up required

  // Configure analog resolution
  analogReadResolution(12);

  // Initialize Ethernet & MQTT
  initEthernet();
  initMQTT();

  Serial.println("System ready (non-blocking network).");
  Serial.print("Operation mode: ");
  Serial.println(getModeString(operationMode));
  Serial.print("Low pressure threshold: ");
  Serial.print(LOW_PRESSURE_THRESHOLD);
  Serial.println(" PSI (AUTO mode only)");
  Serial.print("High pressure cutout: ");
  Serial.print(HIGH_PRESSURE_CUTOUT);
  Serial.println(" PSI (AUTO mode), fault in ON mode");
  Serial.print("Auto mode cut in: ");
  Serial.print(AUTO_PRESSURE_CUTIN);
  Serial.println(" PSI");
  Serial.print("Overcurrent threshold: ");
  Serial.print(OVERCURRENT_THRESHOLD);
  Serial.print(" A for ");
  Serial.print(OVERCURRENT_DELAY / 1000);
  Serial.println(" seconds");
  Serial.print("Undercurrent threshold: ");
  Serial.print(UNDERCURRENT_THRESHOLD);
  Serial.print(" A for ");
  Serial.print(UNDERCURRENT_DELAY / 1000);
  Serial.println(" seconds (AUTO mode only)");
  Serial.println("Local control active - network connects in background.");
}

// ============== MAIN LOOP ==============

void loop() {
  // === CRITICAL: Local control always runs first (non-blocking) ===

  // Read sensors
  readSensors();

  // Check for mode selector changes
  checkModeSelector();

  // Check for reset button press (both built-in and external)
  checkResetButton();
  checkExternalResetButton();

  // Check for fault conditions
  checkFaults();

  // Control pump based on state and faults
  updatePumpOutput();

  // === Network tasks (non-blocking) ===

  // Check Ethernet connection status
  checkEthernet();

  // Maintain MQTT connection (only if Ethernet is up)
  if (ethConnected && mqttConfigured) {
    if (!mqttClient.connected()) {
      unsigned long now = millis();
      if (now - lastReconnect >= RECONNECT_INTERVAL) {
        lastReconnect = now;
        reconnectMQTT();
      }
    } else {
      mqttClient.poll();
    }
  }

  // Publish data at interval (only if connected)
  unsigned long now = millis();
  if (now - lastPublish >= PUBLISH_INTERVAL) {
    lastPublish = now;
    publishData();
  }
}

// ============== ETHERNET (NON-BLOCKING) ==============

void initEthernet() {
  Serial.println("Initializing Ethernet (non-blocking)...");
  Ethernet.begin(mac, ip, gateway, gateway, subnet);
  // No delay - connection state checked in loop
}

void checkEthernet() {
  const unsigned long now = millis();
  if (now - lastEthCheck < ETH_CHECK_INTERVAL) return;
  lastEthCheck = now;

  const bool linkUp = (Ethernet.linkStatus() == LinkON);

  if (linkUp != ethConnected) {
    ethConnected = linkUp;
    if (linkUp) {
      Serial.print("Ethernet connected. IP: ");
      Serial.println(Ethernet.localIP());
    } else {
      Serial.println("Ethernet disconnected!");
      // Drop any stale TCP socket immediately; local PLC logic continues regardless.
      ethClient.stop();
    }
  }

  Ethernet.maintain();
}

// ============== MQTT (NON-BLOCKING) ==============

void initMQTT() {
  if (strlen(mqttUser) > 0) {
    mqttClient.setUsernamePassword(mqttUser, mqttPass);
  }

  mqttClient.beginWill(topicAvailability, true, 1);
  mqttClient.print("offline");
  mqttClient.endWill();

  // Set connection timeout to prevent blocking
  mqttClient.setConnectionTimeout(MQTT_CONNECT_TIMEOUT);

  mqttClient.onMessage(onMqttMessage);
  mqttConfigured = true;
  // Don't connect here - let loop() handle it non-blocking
}

void reconnectMQTT() {
  // Skip if Ethernet not connected
  if (!ethConnected) return;

  // Ensure stale sockets from prior failures are cleared before reconnecting.
  ethClient.stop();

  Serial.print("MQTT connecting... ");

  // This will timeout after MQTT_CONNECT_TIMEOUT ms
  if (!mqttClient.connect(mqttBroker, mqttPort)) {
    Serial.print("Failed: ");
    Serial.println(mqttClient.connectError());
    return;
  }

  Serial.println("Connected!");

  // Publish availability
  mqttClient.beginMessage(topicAvailability, true, 1);
  mqttClient.print("online");
  mqttClient.endMessage();

  // Subscribe to topics
  mqttClient.subscribe(topicReset);
  mqttClient.subscribe(topicModeCommand);
  Serial.println("Subscribed to MQTT command topics");

  // Send Home Assistant discovery configs
  if (!haDiscoverySent) {
    sendHADiscovery();
    haDiscoverySent = true;
  }

  // Publish initial status
  publishAllStatus();
}

void onMqttMessage(int messageSize) {
  String topic = mqttClient.messageTopic();

  String message = "";
  while (mqttClient.available()) {
    message += (char)mqttClient.read();
  }
  message.toUpperCase();
  message.trim();

  Serial.print("MQTT [");
  Serial.print(topic);
  Serial.print("]: ");
  Serial.println(message);

  // Handle reset command
  if (topic == topicReset) {
    if (message == "RESET" || message == "1" || message == "CLEAR") {
      resetFault();
    }
    return;
  }

  // Handle remote mode changes
  if (topic == topicModeCommand) {
    if (message == "OFF") {
      setOperationMode(MODE_OFF);
    } else if (message == "PRIME" || message == "ON") {
      setOperationMode(MODE_PRIME);
    } else if (message == "AUTO") {
      setOperationMode(MODE_AUTO);
    }
  }
}

// ============== HOME ASSISTANT DISCOVERY ==============

void sendHADiscovery() {
  Serial.println("Sending Home Assistant discovery configs...");
  
  // Increase MQTT buffer size for larger messages
  mqttClient.setTxPayloadSize(512);

  // --- Pressure Sensor ---
  String pressureJson = "{\"name\":\"Water Pressure\",\"uniq_id\":\"opta_pump_pressure\",\"stat_t\":\"opta/pump/pressure\",\"unit_of_meas\":\"psi\",\"dev_cla\":\"pressure\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:gauge\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_pressure/config", true, 1);
  mqttClient.print(pressureJson);
  mqttClient.endMessage();
  delay(100);  // Small delay between messages

  // --- Amps Sensor ---
  String ampsJson = "{\"name\":\"Pump Current\",\"uniq_id\":\"opta_pump_amps\",\"stat_t\":\"opta/pump/amps\",\"unit_of_meas\":\"A\",\"dev_cla\":\"current\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:current-ac\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_amps/config", true, 1);
  mqttClient.print(ampsJson);
  mqttClient.endMessage();
  delay(100);

  // --- Water Depth Sensor 1 ---
  String depth1Json = "{\"name\":\"Water Depth 1\",\"uniq_id\":\"opta_pump_depth1\",\"stat_t\":\"opta/pump/depth1\",\"unit_of_meas\":\"m\",\"dev_cla\":\"distance\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:waves\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_depth1/config", true, 1);
  mqttClient.print(depth1Json);
  mqttClient.endMessage();
  delay(100);

  // --- Water Depth Sensor 2 ---
  String depth2Json = "{\"name\":\"Water Depth 2\",\"uniq_id\":\"opta_pump_depth2\",\"stat_t\":\"opta/pump/depth2\",\"unit_of_meas\":\"m\",\"dev_cla\":\"distance\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:waves\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_depth2/config", true, 1);
  mqttClient.print(depth2Json);
  mqttClient.endMessage();
  delay(100);

  // --- Pump Status Sensor (read-only) ---
  String statusJson = "{\"name\":\"Water Pump Status\",\"uniq_id\":\"opta_pump_status\",\"stat_t\":\"opta/pump/status\",\"icon\":\"mdi:water-pump\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/binary_sensor/opta_pump_status/config", true, 1);
  mqttClient.print(statusJson);
  mqttClient.endMessage();
  delay(100);

  // --- Fault Status Sensor ---
  String faultJson = "{\"name\":\"Pump Fault\",\"uniq_id\":\"opta_pump_fault\",\"stat_t\":\"opta/pump/fault\",\"icon\":\"mdi:alert-circle\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_fault/config", true, 1);
  mqttClient.print(faultJson);
  mqttClient.endMessage();
  delay(100);

  // --- Reset Button (as a button entity in HA) ---
  String resetJson = "{\"name\":\"Pump Reset\",\"uniq_id\":\"opta_pump_reset\",\"cmd_t\":\"opta/pump/reset\",\"pl_prs\":\"RESET\",\"icon\":\"mdi:restart\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/button/opta_pump_reset/config", true, 1);
  mqttClient.print(resetJson);
  mqttClient.endMessage();
  delay(100);

  // --- Mode Sensor (read-only) ---
  String modeJson = "{\"name\":\"Pump Mode\",\"uniq_id\":\"opta_pump_mode\",\"stat_t\":\"opta/pump/mode\",\"icon\":\"mdi:toggle-switch\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_mode/config", true, 1);
  mqttClient.print(modeJson);
  mqttClient.endMessage();
  delay(100);

  Serial.println("Home Assistant discovery complete!");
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

  // Calculate instantaneous values
  float instantPressure = constrain(mapFloat(voltagePressure, 0.0, 10.0, PRESSURE_MIN, PRESSURE_MAX), PRESSURE_MIN, PRESSURE_MAX);
  float instantAmps = constrain(mapFloat(voltageAmps, 0.0, 10.0, AMP_MIN, AMP_MAX), AMP_MIN, AMP_MAX);
  float instantDepth1 = constrain(mapFloat(voltageDepth1, 2.0, 10.0, DEPTH_MIN, DEPTH_MAX), DEPTH_MIN, DEPTH_MAX);
  float instantDepth2 = constrain(mapFloat(voltageDepth2, 2.0, 10.0, DEPTH_MIN, DEPTH_MAX), DEPTH_MIN, DEPTH_MAX);
  
  // Add samples to filters
  pressureFilter.addSample(instantPressure);
  ampsFilter.addSample(instantAmps);
  depth1Filter.addSample(instantDepth1);
  depth2Filter.addSample(instantDepth2);
  
  // Use filtered values (or instant values if filter not ready yet)
  currentPressure = pressureFilter.isReady() ? pressureFilter.getAverage() : instantPressure;
  currentAmps = ampsFilter.isReady() ? ampsFilter.getAverage() : instantAmps;
  currentDepth1 = depth1Filter.isReady() ? depth1Filter.getAverage() : instantDepth1;
  currentDepth2 = depth2Filter.isReady() ? depth2Filter.getAverage() : instantDepth2;
}

inline float mapFloat(float x, float inMin, float inMax, float outMin, float outMax) {
  return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

// ============== RESET BUTTON ==============

void checkResetButton() {
  const unsigned long now = millis();
  if (now - lastButtonRead < DEBOUNCE_DELAY) return;
  lastButtonRead = now;

  const bool buttonState = digitalRead(BTN_USER);

  // Detect rising edge (button press)
  // In PRIME mode, button is used for pump control, not fault reset
  if (!lastButtonState && buttonState && operationMode != MODE_PRIME) {
    Serial.println("USER button pressed - resetting fault");
    resetFault();
  }

  lastButtonState = buttonState;
}

void checkExternalResetButton() {
  const unsigned long now = millis();
  if (now - lastResetButtonRead < DEBOUNCE_DELAY) return;
  lastResetButtonRead = now;

  const bool buttonState = digitalRead(RESET_BUTTON);

  // Detect falling edge (button press pulls LOW)
  // In PRIME mode, button is used for pump control, not fault reset
  if (lastResetButtonState && !buttonState && operationMode != MODE_PRIME) {
    Serial.println("External RESET button pressed - resetting fault");
    resetFault();
  }

  lastResetButtonState = buttonState;
}

// ============== MODE SELECTOR ==============

void checkModeSelector() {
  const unsigned long now = millis();
  if (now - lastModeRead < DEBOUNCE_DELAY) return;
  lastModeRead = now;

  const bool pinA = digitalRead(MODE_SELECT_A);
  const bool pinB = digitalRead(MODE_SELECT_B);

  // Determine mode from truth table using bit pattern
  OperationMode newMode;
  const uint8_t pattern = (pinA << 1) | pinB;
  
  switch (pattern) {
    case 0b11: newMode = MODE_OFF; break;   // Both HIGH
    case 0b01: newMode = MODE_PRIME; break; // A LOW, B HIGH
    case 0b10: newMode = MODE_AUTO; break;  // A HIGH, B LOW
    default:   newMode = MODE_OFF; break;   // Reserved (both LOW)
  }

  if (newMode != operationMode) {
    setOperationMode(newMode);
  }
}

// ============== OPERATION MODE CONTROL ==============

void setOperationMode(OperationMode newMode) {
  if (operationMode == newMode) return;
  
  operationMode = newMode;
  Serial.print("Mode changed to: ");
  Serial.println(getModeString(operationMode));
  
  // Clear fault when cycling to OFF mode
  if (newMode == MODE_OFF && faultState != FAULT_NONE) {
    Serial.println("Cycling to OFF mode - clearing fault");
    resetFault();
  }
  
  // Update pump state based on new mode
  updatePumpOutput();
  
  // Publish mode change
  publishModeStatus();
}

const char* getModeString(OperationMode mode) {
  switch (mode) {
    case MODE_OFF:   return "OFF";
    case MODE_PRIME: return "PRIME";
    case MODE_AUTO:  return "AUTO";
    default:         return "UNKNOWN";
  }
}

// ============== FAULT HANDLING ==============

void checkFaults() {
  if (operationMode == MODE_OFF || faultState != FAULT_NONE) return;

  const unsigned long now = millis();

  // === PRIME MODE (Manual Priming) ===
  if (operationMode == MODE_PRIME) {
    // PRIME mode ignores all faults
    // Only stops pump at 60 PSI (handled in updatePumpOutput)
    if (overcurrentTiming) overcurrentTiming = false;
    if (undercurrentTiming) undercurrentTiming = false;
    return;
  }

  // === AUTO MODE (Automatic pressure control with full fault protection) ===
  
  // High pressure cutout (not a fault - automatic pressure control)
  if (pumpState && currentPressure >= HIGH_PRESSURE_CUTOUT) {
    pumpState = false;
    digitalWrite(PUMP_RELAY, LOW);
    Serial.print(F("AUTO: High pressure cutout at "));
    Serial.print(currentPressure);
    Serial.println(F(" PSI"));
    publishPumpStatus();
    return;
  }
  
  // Low pressure cut in (automatic pressure control)
  if (!pumpState && currentPressure <= AUTO_PRESSURE_CUTIN) {
    pumpState = true;
    digitalWrite(PUMP_RELAY, HIGH);
    Serial.print(F("AUTO: Pressure cut in at "));
    Serial.print(currentPressure);
    Serial.println(F(" PSI"));
    publishPumpStatus();
    // Start grace period when pump turns on
    pressureGraceEndTime = now + PRESSURE_GRACE_PERIOD;
    Serial.println(F("Starting 6s pressure grace period"));
  }
  
  // Low pressure fault check with grace period
  const bool inGracePeriod = (pressureGraceEndTime > 0 && now < pressureGraceEndTime);
  
  if (!inGracePeriod) {
    if (pressureGraceEndTime > 0) {
      Serial.println(F("Pressure grace period ended"));
      pressureGraceEndTime = 0;
    }
    
    if (pumpState && currentPressure < LOW_PRESSURE_THRESHOLD) {
      triggerFault(FAULT_LOW_PRESSURE);
      return;
    }
  }

  // Overcurrent check
  if (currentAmps > OVERCURRENT_THRESHOLD) {
    if (!overcurrentTiming) {
      overcurrentTiming = true;
      overcurrentStartTime = now;
      Serial.println(F("Overcurrent detected, starting timer..."));
    } else if (now - overcurrentStartTime >= OVERCURRENT_DELAY) {
      triggerFault(FAULT_OVERCURRENT);
      return;
    }
  } else if (overcurrentTiming) {
    Serial.println(F("Current normalized, timer reset"));
    overcurrentTiming = false;
  }

  // Undercurrent check
  if (pumpState && currentAmps <= UNDERCURRENT_THRESHOLD) {
    if (!undercurrentTiming) {
      undercurrentTiming = true;
      undercurrentStartTime = now;
      Serial.println(F("Undercurrent detected, starting timer..."));
    } else if (now - undercurrentStartTime >= UNDERCURRENT_DELAY) {
      triggerFault(FAULT_UNDERCURRENT);
    }
  } else if (undercurrentTiming) {
    Serial.println(F("Current normalized, timer reset"));
    undercurrentTiming = false;
  }
}

void triggerFault(FaultState fault) {
  faultState = fault;
  pumpState = false;
  digitalWrite(PUMP_RELAY, LOW);
  digitalWrite(FAULT_LIGHT, HIGH);  // Turn on fault indicator
  updateStatusLEDs();               // Update front panel LEDs

  const char* faultName = getFaultString(fault);
  Serial.print("!!! FAULT: ");
  Serial.println(faultName);

  // Immediately publish fault status
  publishFaultStatus();
  publishPumpStatus();
}

void resetFault() {
  if (faultState == FAULT_NONE) {
    Serial.println("No fault to reset");
    return;
  }

  Serial.println("Fault cleared - starting 7s pressure grace period");
  faultState = FAULT_NONE;
  overcurrentTiming = false;
  undercurrentTiming = false;
  pressureGraceEndTime = millis() + PRESSURE_GRACE_PERIOD;  // Start grace period
  digitalWrite(FAULT_LIGHT, LOW);  // Turn off fault indicator
  updateStatusLEDs();              // Update front panel LEDs

  publishFaultStatus();
  publishPumpStatus();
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
  // Update LEDs based on fault state - each LED represents a specific fault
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
      // Pump always off in OFF mode
      shouldRun = false;
      break;
      
    case MODE_PRIME: {
      // Pump runs ONLY while reset button is held down
      // Check both built-in USER button and external reset button
      bool resetButtonHeld = (digitalRead(BTN_USER) == HIGH) || (digitalRead(RESET_BUTTON) == LOW);
      
      // Stop pump if pressure reaches 60 PSI (automatic cutout, no fault)
      if (currentPressure >= HIGH_PRESSURE_CUTOUT) {
        shouldRun = false;
        if (pumpState) {
          Serial.print(F("PRIME: Pressure cutout at "));
          Serial.print(currentPressure);
          Serial.println(F(" PSI"));
        }
      } else {
        shouldRun = resetButtonHeld;
      }
      break;
    }
      
    case MODE_AUTO:
      // In AUTO mode, pump control is handled by checkFaults() based on pressure
      // This function only ensures pump is off if there's a fault
      if (faultState != FAULT_NONE) {
        shouldRun = false;
      } else {
        // Don't change pump state - let checkFaults() handle it
        return;
      }
      break;
  }

  if (shouldRun != pumpState) {
    pumpState = shouldRun;
    digitalWrite(PUMP_RELAY, pumpState ? HIGH : LOW);

    Serial.print("Pump: ");
    Serial.println(pumpState ? "ON" : "OFF");

    publishPumpStatus();
  }
}

// ============== MQTT PUBLISHING ==============

void publishData() {
  // Always print status to serial (local monitoring)
  Serial.print(F("P: "));
  Serial.print(currentPressure, 1);
  Serial.print(F(" PSI | A: "));
  Serial.print(currentAmps, 2);
  Serial.print(F(" | D1: "));
  Serial.print(currentDepth1, 2);
  Serial.print(F(" m | D2: "));
  Serial.print(currentDepth2, 2);
  Serial.print(F(" m | Mode: "));
  Serial.print(getModeString(operationMode));
  Serial.print(F(" | Pump: "));
  Serial.print(pumpState ? F("ON") : F("OFF"));
  Serial.print(F(" | Fault: "));
  Serial.print(getFaultString(faultState));
  Serial.print(F(" | Net: "));
  Serial.println(ethConnected ? (mqttClient.connected() ? F("MQTT") : F("ETH")) : F("DOWN"));

  // Only publish to MQTT if connected
  if (!mqttClient.connected()) return;

  mqttClient.beginMessage(topicPressure);
  mqttClient.print(currentPressure, 2);
  mqttClient.endMessage();

  mqttClient.beginMessage(topicAmps);
  mqttClient.print(currentAmps, 2);
  mqttClient.endMessage();

  mqttClient.beginMessage(topicDepth1);
  mqttClient.print(currentDepth1, 2);
  mqttClient.endMessage();

  mqttClient.beginMessage(topicDepth2);
  mqttClient.print(currentDepth2, 2);
  mqttClient.endMessage();
}

void publishAllStatus() {
  publishPumpStatus();
  publishFaultStatus();
  publishModeStatus();
}

void publishPumpStatus() {
  if (!mqttClient.connected()) return;

  mqttClient.beginMessage(topicStatus, true, 1);
  mqttClient.print(pumpState ? "ON" : "OFF");
  mqttClient.endMessage();
}

void publishFaultStatus() {
  if (!mqttClient.connected()) return;

  mqttClient.beginMessage(topicFault, true, 1);
  mqttClient.print(getFaultString(faultState));
  mqttClient.endMessage();
}

void publishModeStatus() {
  if (!mqttClient.connected()) return;

  mqttClient.beginMessage(topicMode, true, 1);
  mqttClient.print(getModeString(operationMode));
  mqttClient.endMessage();
}