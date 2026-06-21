/*
 * Arduino Opta Lighting Controller
 * RS485 Modbus Gateway with Home Assistant MQTT Auto-Discovery
 *
 * Features:
 * - Controls 4x N4D8B08 8-channel RS485 relay boards (32 relays total)
 * - Reads relay output states from boards for HA sync
 * - Exposes Opta's own 8 digital inputs (I1-I8) and 4 relay outputs
 * - Non-locking relay control (direct ON/OFF)
 * - Each relay board operates standalone via its own inputs when Opta is offline
 * - Periodic relay state readback for HA synchronization
 * - Home Assistant MQTT auto-discovery for all entities
 * - Non-blocking network: local RS485 polling works even if network is down
 *
 * RS485 Modbus Relay Boards (N4D8B08):
 * =====================================
 * - 4 boards at slave addresses 1, 2, 3, 4
 * - 9600 baud, 8N1
 * - Each board: 8 relay outputs (registers 0x0001-0x0008)
 * - Each board: 8 digital inputs (not polled — momentary, unreliable to catch)
 * - I/O relationship set to "Self-locking" (0x0001) so each physical input
 *   toggles its corresponding relay — boards operate standalone if Opta is offline
 * - Commands: Open (0x01), Close (0x02) via Function Code 06
 * - Read status via Function Code 03
 *
 * Opta Local I/O:
 * ===============
 * - 8 Digital Inputs: I1(A0) through I8(A7) — exposed as binary sensors
 * - 4 Relay Outputs: D0-D3 — exposed as switches (Opta Output 1-4)
 * - 4 Status LEDs: LED_D0-LED_D3 — used for system status
 *
 * MQTT Topics:
 *   Publish:
 *     opta/light/board{1-4}/output{1-8}       - Relay state "ON"/"OFF"

 *     opta/light/opta/input{1-8}              - Opta digital input "ON"/"OFF"
 *     opta/light/opta/output{1-4}             - Opta relay state "ON"/"OFF"
 *     opta/light/availability                 - "online"/"offline"
 *   Subscribe:
 *     opta/light/board{1-4}/output{1-8}/set   - "ON"/"OFF" to control relays
 *     opta/light/opta/output{1-4}/set         - "ON"/"OFF" to control Opta relays
 *
 * BOARD SETUP:
 * ============
 * Core: "Arduino Mbed OS Opta Boards" (stable, NOT Zephyr)
 * Required Libraries:
 * - ArduinoMqttClient
 * - ArduinoRS485
 * - ArduinoModbus
 */

#include <Ethernet.h>
#include <ArduinoMqttClient.h>
#include <ArduinoRS485.h>
#include <ArduinoModbus.h>

// ============== CONFIGURATION ==============

// Number of Modbus relay boards
#define NUM_BOARDS        4
#define RELAYS_PER_BOARD  8


// Modbus slave addresses (set via DIP switches on each board)
const uint8_t boardAddresses[NUM_BOARDS] = { 1, 2, 3, 4 };

// Modbus communication settings
#define MODBUS_BAUDRATE   9600
#define MODBUS_TIMEOUT    100   // ms per transaction

// Network Settings
byte mac[] = { 0xA8, 0x61, 0x0A, 0x50, 0xA6, 0xC1 };
const IPAddress ip(10, 58, 82, 98);
const IPAddress gateway(10, 58, 82, 1);
const IPAddress subnet(255, 255, 255, 0);

// MQTT Settings
const char* mqttBroker = "10.58.82.15";
const int mqttPort = 1883;
const char* mqttUser = "mqtt-opta-lightcontroller";
const char* mqttPass = "CHANGE_ME_LIGHTING_PASSWORD";

// Device Info (for Home Assistant)
const char* deviceName = "Lighting Controller";
const char* deviceId = "opta_light";

// Opta local I/O
#define OPTA_NUM_INPUTS   8
#define OPTA_NUM_OUTPUTS  4

// Opta relay output pins
const int optaOutputPins[OPTA_NUM_OUTPUTS] = { D0, D1, D2, D3 };

// Opta digital input pins
const int optaInputPins[OPTA_NUM_INPUTS] = { A0, A1, A2, A3, A4, A5, A6, A7 };

// Timing
const unsigned long POLL_INTERVAL       = 1000;   // ms - poll modbus boards
const unsigned long RECONNECT_INTERVAL  = 5000;   // ms - MQTT reconnect
const unsigned long ETH_CHECK_INTERVAL  = 1000;   // ms - Ethernet link check
const unsigned long MQTT_CONNECT_TIMEOUT = 2000;  // ms

// ============== STATE STORAGE ==============

// Relay output states [board][relay] — true = ON
bool relayStates[NUM_BOARDS][RELAYS_PER_BOARD];



// Opta local states
bool optaOutputStates[OPTA_NUM_OUTPUTS];
bool optaInputStates[OPTA_NUM_INPUTS];       // Current digital input states
bool optaInputPrevStates[OPTA_NUM_INPUTS];   // For change detection
unsigned long optaInputLastChange[OPTA_NUM_INPUTS];  // Debounce timestamps
const unsigned long INPUT_DEBOUNCE_MS = 50;  // Ignore changes within this window

// ============== GLOBAL OBJECTS ==============

EthernetClient ethClient;
MqttClient mqttClient(ethClient);

// Timing variables
unsigned long lastPoll = 0;
unsigned long lastReconnect = 0;
unsigned long lastEthCheck = 0;
bool ethConnected = false;
bool mqttConfigured = false;

// Modbus polling state machine
uint8_t pollBoardIndex = 0;

// ============== SETUP ==============

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Serial.println(F("================================="));
  Serial.println(F("Opta Lighting Controller"));
  Serial.println(F("RS485 Modbus Gateway"));
  Serial.println(F("================================="));

  // Initialize Opta relay outputs
  for (int i = 0; i < OPTA_NUM_OUTPUTS; i++) {
    pinMode(optaOutputPins[i], OUTPUT);
    digitalWrite(optaOutputPins[i], LOW);
    optaOutputStates[i] = false;
  }

  // Initialize status LEDs (available for future use)
  pinMode(LED_D0, OUTPUT);
  pinMode(LED_D1, OUTPUT);
  pinMode(LED_D2, OUTPUT);
  pinMode(LED_D3, OUTPUT);
  digitalWrite(LED_D0, LOW);
  digitalWrite(LED_D1, LOW);
  digitalWrite(LED_D2, LOW);
  digitalWrite(LED_D3, LOW);

  // Configure Opta inputs as digital
  for (int i = 0; i < OPTA_NUM_INPUTS; i++) {
    pinMode(optaInputPins[i], INPUT);
  }

  // Initialize state arrays
  memset(relayStates, 0, sizeof(relayStates));
  memset(optaInputStates, 0, sizeof(optaInputStates));
  memset(optaInputPrevStates, 0, sizeof(optaInputPrevStates));
  memset(optaInputLastChange, 0, sizeof(optaInputLastChange));

  // Initialize RS485 Modbus RTU client
  Serial.println(F("Initializing Modbus RTU client..."));
  if (!ModbusRTUClient.begin(MODBUS_BAUDRATE)) {
    Serial.println(F("ERROR: Modbus RTU client init failed!"));
  } else {
    ModbusRTUClient.setTimeout(MODBUS_TIMEOUT);
    Serial.println(F("Modbus RTU client ready."));
  }

  // Set I/O relationship to "Self-locking" on each board so physical
  // pushbutton inputs toggle relays — boards work standalone
  configureBoards();

  // Initialize Ethernet & MQTT
  initEthernet();
  initMQTT();

  Serial.println(F("System ready. Local Modbus polling active."));
  Serial.print(F("Boards configured: "));
  Serial.println(NUM_BOARDS);
  Serial.print(F("Total relays: "));
  Serial.println(NUM_BOARDS * RELAYS_PER_BOARD);
}

// ============== MAIN LOOP ==============

void loop() {
  // === LOCAL: Always runs regardless of network ===

  // Read Opta digital inputs (debounced)
  readOptaInputs();

  // Poll Modbus boards (round-robin)
  pollModbusBoards();

  // === NETWORK: Non-blocking ===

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
}

// ============== BOARD CONFIGURATION ==============

void configureBoards() {
  Serial.println(F("Configuring relay boards..."));
  
  for (int b = 0; b < NUM_BOARDS; b++) {
    // Write I/O relationship register (0x00FD) to "Self-locking" (0x0001)
    // Physical input pulled low toggles the corresponding relay
    // Boards operate standalone even when Opta is offline
    int result = ModbusRTUClient.holdingRegisterWrite(
      boardAddresses[b], 0x00FD, 0x0001
    );
    
    if (result == -1) {
      Serial.print(F("  Board "));
      Serial.print(boardAddresses[b]);
      Serial.println(F(": config FAILED (may be offline)"));
    } else {
      Serial.print(F("  Board "));
      Serial.print(boardAddresses[b]);
      Serial.println(F(": I/O set to Self-locking (toggle)"));
    }
    delay(50);  // Small gap between board configs
  }
}

// ============== MODBUS POLLING ==============

void pollModbusBoards() {
  unsigned long now = millis();
  if (now - lastPoll < POLL_INTERVAL) return;
  lastPoll = now;

  uint8_t addr = boardAddresses[pollBoardIndex];

  // Read all 8 relay output registers (0x0001 - 0x0008)
  if (ModbusRTUClient.requestFrom(addr, HOLDING_REGISTERS, 0x0001, RELAYS_PER_BOARD)) {
    for (int r = 0; r < RELAYS_PER_BOARD; r++) {
      long val = ModbusRTUClient.read();
      if (val == -1) continue;  // Read error — skip this relay
      bool newState = (val == 0x0001);  // 0x0001 = Open/ON
      if (newState != relayStates[pollBoardIndex][r]) {
        relayStates[pollBoardIndex][r] = newState;
        // Publish state change immediately if connected
        publishRelayState(pollBoardIndex, r);
      }
    }
  } else {
    Serial.print(F("Modbus read outputs failed, board "));
    Serial.println(addr);
  }

  // Move to next board
  pollBoardIndex = (pollBoardIndex + 1) % NUM_BOARDS;
}

// ============== MODBUS RELAY CONTROL ==============

bool setRelay(uint8_t board, uint8_t relay, bool state) {
  if (board >= NUM_BOARDS || relay >= RELAYS_PER_BOARD) return false;

  uint8_t addr = boardAddresses[board];
  uint16_t reg = 0x0001 + relay;  // Registers 0x0001-0x0008
  
  // Function code 06: Write single register
  // Data: 0x0100 = Open (ON), 0x0200 = Close (OFF)
  uint16_t command = state ? 0x0100 : 0x0200;

  int result = ModbusRTUClient.holdingRegisterWrite(addr, reg, command);

  if (result == -1) {
    Serial.print(F("Modbus write FAILED: board "));
    Serial.print(board + 1);
    Serial.print(F(" relay "));
    Serial.println(relay + 1);
    return false;
  }

  relayStates[board][relay] = state;
  
  Serial.print(F("Board "));
  Serial.print(board + 1);
  Serial.print(F(" Output "));
  Serial.print(relay + 1);
  Serial.print(F(": "));
  Serial.println(state ? F("ON") : F("OFF"));

  return true;
}

// ============== OPTA LOCAL I/O ==============

void readOptaInputs() {
  unsigned long now = millis();
  for (int i = 0; i < OPTA_NUM_INPUTS; i++) {
    bool state = digitalRead(optaInputPins[i]);

    // Debounce: ignore changes within 50ms of last transition
    if (state != optaInputPrevStates[i]) {
      if (now - optaInputLastChange[i] >= INPUT_DEBOUNCE_MS) {
        optaInputPrevStates[i] = state;
        optaInputStates[i] = state;
        optaInputLastChange[i] = now;
        publishOptaInputState(i);
      }
    }
  }
}

void setOptaOutput(uint8_t output, bool state) {
  if (output >= OPTA_NUM_OUTPUTS) return;
  
  optaOutputStates[output] = state;
  digitalWrite(optaOutputPins[output], state ? HIGH : LOW);
  
  Serial.print(F("Opta Output "));
  Serial.print(output + 1);
  Serial.print(F(": "));
  Serial.println(state ? F("ON") : F("OFF"));

  publishOptaOutputState(output);
}

// ============== ETHERNET (NON-BLOCKING) ==============

void initEthernet() {
  Serial.println(F("Initializing Ethernet..."));
  Ethernet.begin(mac, ip, gateway, gateway, subnet);
}

void checkEthernet() {
  unsigned long now = millis();
  if (now - lastEthCheck < ETH_CHECK_INTERVAL) return;
  lastEthCheck = now;

  bool linkUp = (Ethernet.linkStatus() == LinkON);

  if (linkUp != ethConnected) {
    ethConnected = linkUp;
    if (linkUp) {
      Serial.print(F("Ethernet connected. IP: "));
      Serial.println(Ethernet.localIP());
    } else {
      Serial.println(F("Ethernet disconnected!"));
    }
  }

  Ethernet.maintain();
}

// ============== MQTT (NON-BLOCKING) ==============

void initMQTT() {
  if (strlen(mqttUser) > 0) {
    mqttClient.setUsernamePassword(mqttUser, mqttPass);
  }

  // Last Will and Testament
  mqttClient.beginWill("opta/light/availability", true, 1);
  mqttClient.print("offline");
  mqttClient.endWill();

  mqttClient.setConnectionTimeout(MQTT_CONNECT_TIMEOUT);
  mqttClient.onMessage(onMqttMessage);
  mqttConfigured = true;
}

void reconnectMQTT() {
  if (!ethConnected) return;

  Serial.print(F("MQTT connecting... "));

  if (!mqttClient.connect(mqttBroker, mqttPort)) {
    Serial.print(F("Failed: "));
    Serial.println(mqttClient.connectError());
    return;
  }

  Serial.println(F("Connected!"));

  // Publish availability
  mqttClient.beginMessage("opta/light/availability", true, 1);
  mqttClient.print("online");
  mqttClient.endMessage();

  // Subscribe with wildcard — covers all board and opta output commands
  mqttClient.subscribe("opta/light/+/+/set");
  Serial.println(F("Subscribed to opta/light/+/+/set"));

  // Send Home Assistant discovery
  sendHADiscovery();

  // Force publish all current states so HA is in sync after reconnect
  forcePublishAll();
}

void onMqttMessage(int messageSize) {
  // Fixed buffers — no heap allocation
  char topic[64];
  char message[16];

  // Copy topic
  String topicStr = mqttClient.messageTopic();
  topicStr.toCharArray(topic, sizeof(topic));

  // Read message payload
  int len = 0;
  while (mqttClient.available() && len < (int)sizeof(message) - 1) {
    message[len++] = (char)mqttClient.read();
  }
  message[len] = '\0';
  // Drain any remaining bytes
  while (mqttClient.available()) mqttClient.read();

  // Uppercase the message for comparison
  for (int i = 0; i < len; i++) {
    if (message[i] >= 'a' && message[i] <= 'z') message[i] -= 32;
  }
  // Trim trailing whitespace
  while (len > 0 && (message[len-1] == ' ' || message[len-1] == '\n' || message[len-1] == '\r')) {
    message[--len] = '\0';
  }

  Serial.print(F("MQTT ["));
  Serial.print(topic);
  Serial.print(F("]: "));
  Serial.println(message);

  bool stateOn = (strcmp(message, "ON") == 0 || strcmp(message, "1") == 0);

  // Parse board relay commands: opta/light/board{N}/output{N}/set
  if (strncmp(topic, "opta/light/board", 16) == 0) {
    int boardNum = topic[16] - '0';
    // Find "output" in topic and extract relay number
    char* outputPtr = strstr(topic, "output");
    int relayNum = 0;
    if (outputPtr) {
      relayNum = atoi(outputPtr + 6);
    }

    if (boardNum >= 1 && boardNum <= NUM_BOARDS && relayNum >= 1 && relayNum <= RELAYS_PER_BOARD) {
      setRelay(boardNum - 1, relayNum - 1, stateOn);
      publishRelayState(boardNum - 1, relayNum - 1);
    }
    return;
  }

  // Parse Opta output commands: opta/light/opta/output{N}/set
  if (strncmp(topic, "opta/light/opta/output", 22) == 0) {
    int outputNum = atoi(topic + 22);
    if (outputNum >= 1 && outputNum <= OPTA_NUM_OUTPUTS) {
      setOptaOutput(outputNum - 1, stateOn);
    }
    return;
  }
}

// ============== HOME ASSISTANT DISCOVERY ==============

void sendHADiscovery() {
  Serial.println(F("Sending Home Assistant discovery configs..."));
  mqttClient.setTxPayloadSize(512);

  // --- Board Relay Outputs (switches) ---
  for (int b = 0; b < NUM_BOARDS; b++) {
    for (int r = 0; r < RELAYS_PER_BOARD; r++) {
      char uid[32], stateTopic[48], cmdTopic[48], name[32];
      snprintf(uid, sizeof(uid), "opta_light_b%d_o%d", b + 1, r + 1);
      snprintf(stateTopic, sizeof(stateTopic), "opta/light/board%d/output%d", b + 1, r + 1);
      snprintf(cmdTopic, sizeof(cmdTopic), "opta/light/board%d/output%d/set", b + 1, r + 1);
      snprintf(name, sizeof(name), "Board %d Output %d", b + 1, r + 1);

      char configTopic[64];
      snprintf(configTopic, sizeof(configTopic), "homeassistant/switch/%s/config", uid);

      char json[512];
      snprintf(json, sizeof(json),
        "{\"name\":\"%s\",\"uniq_id\":\"%s\","
        "\"stat_t\":\"%s\",\"cmd_t\":\"%s\","
        "\"pl_on\":\"ON\",\"pl_off\":\"OFF\","
        "\"stat_on\":\"ON\",\"stat_off\":\"OFF\","
        "\"icon\":\"mdi:lightbulb\","
        "\"avty_t\":\"opta/light/availability\","
        "\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\","
        "\"dev\":{\"ids\":[\"opta_light\"],\"name\":\"Lighting Controller\","
        "\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}",
        name, uid, stateTopic, cmdTopic
      );

      mqttClient.beginMessage(configTopic, true, 1);
      mqttClient.print(json);
      mqttClient.endMessage();
      delay(50);
    }
  }

  // --- Opta Digital Inputs (binary sensors) ---
  for (int i = 0; i < OPTA_NUM_INPUTS; i++) {
    char uid[32], stateTopic[40], name[24];
    snprintf(uid, sizeof(uid), "opta_light_input%d", i + 1);
    snprintf(stateTopic, sizeof(stateTopic), "opta/light/opta/input%d", i + 1);
    snprintf(name, sizeof(name), "Opta Input %d", i + 1);

    char configTopic[64];
    snprintf(configTopic, sizeof(configTopic), "homeassistant/binary_sensor/%s/config", uid);

    char json[512];
    snprintf(json, sizeof(json),
      "{\"name\":\"%s\",\"uniq_id\":\"%s\","
      "\"stat_t\":\"%s\","
      "\"pl_on\":\"ON\",\"pl_off\":\"OFF\","
      "\"icon\":\"mdi:electric-switch\","
      "\"avty_t\":\"opta/light/availability\","
      "\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\","
      "\"dev\":{\"ids\":[\"opta_light\"],\"name\":\"Lighting Controller\","
      "\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}",
      name, uid, stateTopic
    );

    mqttClient.beginMessage(configTopic, true, 1);
    mqttClient.print(json);
    mqttClient.endMessage();
    delay(50);
  }

  // --- Opta Relay Outputs (switches) ---
  for (int o = 0; o < OPTA_NUM_OUTPUTS; o++) {
    char uid[32], stateTopic[40], cmdTopic[44], name[24];
    snprintf(uid, sizeof(uid), "opta_light_opta_o%d", o + 1);
    snprintf(stateTopic, sizeof(stateTopic), "opta/light/opta/output%d", o + 1);
    snprintf(cmdTopic, sizeof(cmdTopic), "opta/light/opta/output%d/set", o + 1);
    snprintf(name, sizeof(name), "Opta Output %d", o + 1);

    char configTopic[64];
    snprintf(configTopic, sizeof(configTopic), "homeassistant/switch/%s/config", uid);

    char json[512];
    snprintf(json, sizeof(json),
      "{\"name\":\"%s\",\"uniq_id\":\"%s\","
      "\"stat_t\":\"%s\",\"cmd_t\":\"%s\","
      "\"pl_on\":\"ON\",\"pl_off\":\"OFF\","
      "\"stat_on\":\"ON\",\"stat_off\":\"OFF\","
      "\"icon\":\"mdi:electric-switch\","
      "\"avty_t\":\"opta/light/availability\","
      "\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\","
      "\"dev\":{\"ids\":[\"opta_light\"],\"name\":\"Lighting Controller\","
      "\"mf\":\"Arduino\",\"mdl\":\"Opta\"}}",
      name, uid, stateTopic, cmdTopic
    );

    mqttClient.beginMessage(configTopic, true, 1);
    mqttClient.print(json);
    mqttClient.endMessage();
    delay(50);
  }

  Serial.println(F("Home Assistant discovery complete!"));
}

// ============== MQTT PUBLISHING ==============

// Full state sync — only called on MQTT reconnect so HA has current values
void forcePublishAll() {
  if (!mqttClient.connected()) return;

  for (int b = 0; b < NUM_BOARDS; b++) {
    for (int r = 0; r < RELAYS_PER_BOARD; r++) {
      publishRelayState(b, r);
    }
  }
  for (int i = 0; i < OPTA_NUM_INPUTS; i++) {
    publishOptaInputState(i);
  }
  for (int o = 0; o < OPTA_NUM_OUTPUTS; o++) {
    publishOptaOutputState(o);
  }
}

void publishRelayState(uint8_t board, uint8_t relay) {
  if (!mqttClient.connected()) return;

  char topic[48];
  snprintf(topic, sizeof(topic), "opta/light/board%d/output%d", board + 1, relay + 1);

  mqttClient.beginMessage(topic, true, 1);
  mqttClient.print(relayStates[board][relay] ? "ON" : "OFF");
  mqttClient.endMessage();
}

void publishOptaInputState(uint8_t input) {
  if (!mqttClient.connected()) return;

  char topic[40];
  snprintf(topic, sizeof(topic), "opta/light/opta/input%d", input + 1);

  mqttClient.beginMessage(topic, true, 1);
  mqttClient.print(optaInputStates[input] ? "ON" : "OFF");
  mqttClient.endMessage();
}

void publishOptaOutputState(uint8_t output) {
  if (!mqttClient.connected()) return;

  char topic[40];
  snprintf(topic, sizeof(topic), "opta/light/opta/output%d", output + 1);

  mqttClient.beginMessage(topic, true, 1);
  mqttClient.print(optaOutputStates[output] ? "ON" : "OFF");
  mqttClient.endMessage();
}
