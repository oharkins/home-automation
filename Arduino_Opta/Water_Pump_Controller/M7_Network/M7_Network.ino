/*
 * Arduino Opta Water Pressure Controller - M7 Core (Network / MQTT)
 * =================================================================
 * Owns Ethernet + MQTT + Home Assistant discovery ONLY.
 * Pulls live PLC state from M4 over RPC and forwards MQTT commands to M4.
 *
 * Upload target:
 *   Tools > Flash Split: 1.5MB M7 + 0.5MB M4
 *   Tools > Target Core: Main Core (M7)
 *
 * Pair with M4_Control sketch on the M4 Coprocessor.
 *
 * Isolation model:
 * - M4 runs the pump PLC with zero network code
 * - M7 never drives relays/sensors
 * - MQTT connect/publish failures cannot stop local pressure control
 */

#include <RPC.h>
#include <Ethernet.h>
#include <ArduinoMqttClient.h>

// ============== CONFIGURATION ==============

byte mac[] = { 0xA8, 0x61, 0x0A, 0x50, 0xA6, 0xB7 };
const IPAddress ip(10, 58, 82, 99);
const IPAddress gateway(10, 58, 82, 1);
const IPAddress subnet(255, 255, 255, 0);

const char* mqttBroker = "10.58.82.15";
const int mqttPort = 1883;
const char* mqttUser = "mqtt-opta-pumpcontroller";
const char* mqttPass = "8u074mE6c7DboefkasSJff8IpdjptEJ4w";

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

const unsigned long PUBLISH_INTERVAL = 10000;
const unsigned long RECONNECT_INTERVAL = 5000;
const unsigned long ETH_CHECK_INTERVAL = 1000;
const unsigned long MQTT_CONNECT_TIMEOUT = 500;
const unsigned long RPC_PULL_INTERVAL = 250;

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

// ============== GLOBALS ==============

EthernetClient ethClient;
MqttClient mqttClient(ethClient);

float currentPressure = 0.0;
float currentAmps = 0.0;
float currentDepth1 = 0.0;
float currentDepth2 = 0.0;
bool pumpState = false;
FaultState faultState = FAULT_NONE;
OperationMode operationMode = MODE_OFF;

bool ethConnected = false;
bool mqttConfigured = false;
bool haDiscoverySent = false;
bool telemetryValid = false;

unsigned long lastPublish = 0;
unsigned long lastReconnect = 0;
unsigned long lastEthCheck = 0;
unsigned long lastRpcPull = 0;

int lastPublishedPump = -1;
int lastPublishedFault = -1;
int lastPublishedMode = -1;

// ============== FORWARD DECLARATIONS ==============

void initEthernet();
void checkEthernet();
void initMQTT();
void reconnectMQTT();
void onMqttMessage(int messageSize);
void sendHADiscovery();
void pullTelemetryFromM4();
void publishData();
void publishAllStatus();
void publishPumpStatus();
void publishFaultStatus();
void publishModeStatus();
void drainRpcSerial();
bool requestResetOnM4();
bool requestModeOnM4(OperationMode mode);
const char* getModeString(OperationMode mode);
const char* getFaultString(FaultState fault);

// ============== SETUP / LOOP ==============

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Serial.println("=================================");
  Serial.println("Opta Water Pressure Controller");
  Serial.println("M7 Network Core (MQTT isolated)");
  Serial.println("=================================");

  // Boot M4 and open RPC channel. Local PLC starts on the other core.
  if (!RPC.begin()) {
    Serial.println("WARNING: RPC.begin() failed - M4 may not be running");
  } else {
    Serial.println("RPC started - M4 coprocessor booted");
  }

  initEthernet();
  initMQTT();

  Serial.println("M7 ready. Local pump control runs on M4 independently.");
}

void loop() {
  drainRpcSerial();
  pullTelemetryFromM4();

  checkEthernet();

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

  unsigned long now = millis();
  if (now - lastPublish >= PUBLISH_INTERVAL) {
    lastPublish = now;
    publishData();
  }
}

// ============== RPC HELPERS ==============

void drainRpcSerial() {
  while (RPC.available()) {
    Serial.write(RPC.read());
  }
}

void pullTelemetryFromM4() {
  const unsigned long now = millis();
  if (now - lastRpcPull < RPC_PULL_INTERVAL) return;
  lastRpcPull = now;

  // Pull is best-effort. If M4 is busy, keep last known values.
  currentPressure = RPC.call("getPressure").as<float>();
  currentAmps = RPC.call("getAmps").as<float>();
  currentDepth1 = RPC.call("getDepth1").as<float>();
  currentDepth2 = RPC.call("getDepth2").as<float>();
  pumpState = RPC.call("getPump").as<int>() != 0;
  faultState = (FaultState)RPC.call("getFault").as<int>();
  operationMode = (OperationMode)RPC.call("getMode").as<int>();
  telemetryValid = true;

  // Publish retained state immediately on change while MQTT is up.
  if (mqttClient.connected()) {
    if ((int)pumpState != lastPublishedPump) {
      publishPumpStatus();
    }
    if ((int)faultState != lastPublishedFault) {
      publishFaultStatus();
    }
    if ((int)operationMode != lastPublishedMode) {
      publishModeStatus();
    }
  }
}

bool requestResetOnM4() {
  int ok = RPC.call("applyReset").as<int>();
  return ok == 1;
}

bool requestModeOnM4(OperationMode mode) {
  int ok = RPC.call("applyMode", (int)mode).as<int>();
  return ok == 1;
}

// ============== ETHERNET ==============

void initEthernet() {
  Serial.println("Initializing Ethernet (non-blocking)...");
  Ethernet.begin(mac, ip, gateway, gateway, subnet);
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
      ethClient.stop();
    }
  }

  Ethernet.maintain();
}

// ============== MQTT ==============

void initMQTT() {
  if (strlen(mqttUser) > 0) {
    mqttClient.setUsernamePassword(mqttUser, mqttPass);
  }

  mqttClient.beginWill(topicAvailability, true, 1);
  mqttClient.print("offline");
  mqttClient.endWill();

  mqttClient.setConnectionTimeout(MQTT_CONNECT_TIMEOUT);
  mqttClient.onMessage(onMqttMessage);
  mqttConfigured = true;
}

void reconnectMQTT() {
  if (!ethConnected) return;

  ethClient.stop();
  Serial.print("MQTT connecting... ");

  if (!mqttClient.connect(mqttBroker, mqttPort)) {
    Serial.print("Failed: ");
    Serial.println(mqttClient.connectError());
    return;
  }

  Serial.println("Connected!");

  mqttClient.beginMessage(topicAvailability, true, 1);
  mqttClient.print("online");
  mqttClient.endMessage();

  mqttClient.subscribe(topicReset);
  mqttClient.subscribe(topicModeCommand);
  Serial.println("Subscribed to MQTT command topics");

  if (!haDiscoverySent) {
    sendHADiscovery();
    haDiscoverySent = true;
  }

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

  if (topic == topicReset) {
    if (message == "RESET" || message == "1" || message == "CLEAR") {
      if (requestResetOnM4()) {
        Serial.println("Reset command delivered to M4");
      } else {
        Serial.println("Failed to deliver reset command to M4");
      }
    }
    return;
  }

  if (topic == topicModeCommand) {
    OperationMode requested = MODE_OFF;
    bool valid = false;
    if (message == "OFF") {
      requested = MODE_OFF;
      valid = true;
    } else if (message == "PRIME" || message == "ON") {
      requested = MODE_PRIME;
      valid = true;
    } else if (message == "AUTO") {
      requested = MODE_AUTO;
      valid = true;
    }

    if (valid) {
      if (requestModeOnM4(requested)) {
        Serial.print("Mode command delivered to M4: ");
        Serial.println(getModeString(requested));
      } else {
        Serial.println("Failed to deliver mode command to M4");
      }
    }
  }
}

// ============== HOME ASSISTANT DISCOVERY ==============

void sendHADiscovery() {
  Serial.println("Sending Home Assistant discovery configs...");
  mqttClient.setTxPayloadSize(512);

  const char* pressureJson = "{\"name\":\"Water Pressure\",\"uniq_id\":\"opta_pump_pressure\",\"stat_t\":\"opta/pump/pressure\",\"unit_of_meas\":\"psi\",\"dev_cla\":\"pressure\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:gauge\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_pressure/config", true, 1);
  mqttClient.print(pressureJson);
  mqttClient.endMessage();
  delay(50);

  const char* ampsJson = "{\"name\":\"Pump Current\",\"uniq_id\":\"opta_pump_amps\",\"stat_t\":\"opta/pump/amps\",\"unit_of_meas\":\"A\",\"dev_cla\":\"current\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:current-ac\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_amps/config", true, 1);
  mqttClient.print(ampsJson);
  mqttClient.endMessage();
  delay(50);

  const char* depth1Json = "{\"name\":\"Water Depth 1\",\"uniq_id\":\"opta_pump_depth1\",\"stat_t\":\"opta/pump/depth1\",\"unit_of_meas\":\"m\",\"dev_cla\":\"distance\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:waves\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_depth1/config", true, 1);
  mqttClient.print(depth1Json);
  mqttClient.endMessage();
  delay(50);

  const char* depth2Json = "{\"name\":\"Water Depth 2\",\"uniq_id\":\"opta_pump_depth2\",\"stat_t\":\"opta/pump/depth2\",\"unit_of_meas\":\"m\",\"dev_cla\":\"distance\",\"stat_cla\":\"measurement\",\"icon\":\"mdi:waves\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_depth2/config", true, 1);
  mqttClient.print(depth2Json);
  mqttClient.endMessage();
  delay(50);

  const char* statusJson = "{\"name\":\"Water Pump Status\",\"uniq_id\":\"opta_pump_status\",\"stat_t\":\"opta/pump/status\",\"icon\":\"mdi:water-pump\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/binary_sensor/opta_pump_status/config", true, 1);
  mqttClient.print(statusJson);
  mqttClient.endMessage();
  delay(50);

  const char* faultJson = "{\"name\":\"Pump Fault\",\"uniq_id\":\"opta_pump_fault\",\"stat_t\":\"opta/pump/fault\",\"icon\":\"mdi:alert-circle\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_fault/config", true, 1);
  mqttClient.print(faultJson);
  mqttClient.endMessage();
  delay(50);

  const char* resetJson = "{\"name\":\"Pump Reset\",\"uniq_id\":\"opta_pump_reset\",\"cmd_t\":\"opta/pump/reset\",\"pl_prs\":\"RESET\",\"icon\":\"mdi:restart\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/button/opta_pump_reset/config", true, 1);
  mqttClient.print(resetJson);
  mqttClient.endMessage();
  delay(50);

  const char* modeJson = "{\"name\":\"Pump Mode\",\"uniq_id\":\"opta_pump_mode\",\"stat_t\":\"opta/pump/mode\",\"icon\":\"mdi:toggle-switch\",\"avty_t\":\"opta/pump/availability\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"dev\":{\"ids\":[\"opta_pump\"],\"name\":\"Water Pump Controller\",\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}";
  mqttClient.beginMessage("homeassistant/sensor/opta_pump_mode/config", true, 1);
  mqttClient.print(modeJson);
  mqttClient.endMessage();

  Serial.println("Home Assistant discovery complete!");
}

// ============== PUBLISHING ==============

void publishData() {
  Serial.print(F("M7 P: "));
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
  Serial.print(ethConnected ? (mqttClient.connected() ? F("MQTT") : F("ETH")) : F("DOWN"));
  Serial.print(F(" | RPC: "));
  Serial.println(telemetryValid ? F("OK") : F("WAIT"));

  if (!mqttClient.connected() || !telemetryValid) return;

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

  publishPumpStatus();
  publishFaultStatus();
  publishModeStatus();
}

void publishAllStatus() {
  if (!telemetryValid) {
    pullTelemetryFromM4();
  }
  publishPumpStatus();
  publishFaultStatus();
  publishModeStatus();
}

void publishPumpStatus() {
  if (!mqttClient.connected()) return;
  mqttClient.beginMessage(topicStatus, true, 1);
  mqttClient.print(pumpState ? "ON" : "OFF");
  mqttClient.endMessage();
  lastPublishedPump = pumpState ? 1 : 0;
}

void publishFaultStatus() {
  if (!mqttClient.connected()) return;
  mqttClient.beginMessage(topicFault, true, 1);
  mqttClient.print(getFaultString(faultState));
  mqttClient.endMessage();
  lastPublishedFault = (int)faultState;
}

void publishModeStatus() {
  if (!mqttClient.connected()) return;
  mqttClient.beginMessage(topicMode, true, 1);
  mqttClient.print(getModeString(operationMode));
  mqttClient.endMessage();
  lastPublishedMode = (int)operationMode;
}

const char* getModeString(OperationMode mode) {
  switch (mode) {
    case MODE_OFF:   return "OFF";
    case MODE_PRIME: return "PRIME";
    case MODE_AUTO:  return "AUTO";
    default:         return "UNKNOWN";
  }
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
