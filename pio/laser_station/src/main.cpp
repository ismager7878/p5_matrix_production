#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Arduino.h>
#include <inttypes.h>
#include <errno.h>
#include <utility>
#include <vector>
#include <format>
#include <algorithm>

#include <vl53lx_class.h>
#include "SoftWire.h"

#include "PinMaps.hpp"
#include "RosTypes.hpp"

//------------------ STATION CONFIGURATION -------------


const char* SSID = "matrix_table_mikrotik"; // "TP-Link_21A1"; // 
const char* PASS = "matrix_table2"; // "75237547";
const char* SERVER = "172.20.100.173"; // "192.168.1.102"; 
const String WS_PATH = "/capability"; // The path of the websocket where messages are transmitted and received
const uint16_t WS_PORT = 9000; // Currently assigned as http port to transmit websocket data

const uint32_t STATUS_PUBLISH_INTERVAL_MS = 500; // Publish status every 500 ms

const char* STATION_ID = "b522df9f23b14399aab9b4956ef70699";

const std::vector<RosTypes::Operation> supported_operations = {
  RosTypes::MOUNT_FRONT_BLACK,
  RosTypes::MOUNT_BACK_BLACK,
  RosTypes::MOUNT_FRONT_BLUE,
  RosTypes::MOUNT_BACK_BLUE,
  RosTypes::UNLOAD_PHONE

};
const String CONTROLLER_NAME = "LoadUnloadStationController";

const String ROBOT_IP = "172.20.100.14";

const int16_t STATION_ROTATION = 0; // Range is between -180 and 180 degrees, where 0 is the default orientation of the station
const String STATION_POSITION = "3,1"; // The position of the flyway which the operation is performed. 0,0 is the bottom left flyway

// NOTE: For infite capacity, leave the corresponding entry in MAX_CAPACITY_KEYS empty. The controller will treat it as unlimited capacity for that operation.
const std::vector<uint8_t> MAX_CAPACITY_KEYS = {RosTypes::MOUNT_FRONT_BLACK, RosTypes::MOUNT_BACK_BLACK, RosTypes::MOUNT_FRONT_BLUE, RosTypes::MOUNT_BACK_BLUE}; // Identifiers for the CAPACITY_VALUES array
const std::vector<uint32_t> MAX_CAPACITY_VALUES = {10, 10, 10, 10}; // Corresponding values to the operations in CAPACITY_KEYS, indicating the capacity for each operation


// PinMapElement: {name, pin, direction, type}
// Supported pin types: SERVO, DIST_SENSOR, ON_OFF, ADC_READ, TF_SENSOR Pin{SCL, SDA}
std::vector<PinMaps::PinMapElement> pin_map = {
  {"tf_1", {20, 6}, PinMaps::READ, PinMaps::TF_SENSOR},
  {"tf_2", {20, 16}, PinMaps::READ, PinMaps::TF_SENSOR},
  {"tf_3", {20, 17}, PinMaps::READ, PinMaps::TF_SENSOR},
  {"tf_4", {20, 19}, PinMaps::READ, PinMaps::TF_SENSOR}, 
  {"light_1", 4, PinMaps::READ, PinMaps::ADC_READ},
  {"servo_1", 21, PinMaps::WRITE, PinMaps::SERVO},
  {"servo_2", 7, PinMaps::WRITE, PinMaps::SERVO},
  {"servo_3", 22, PinMaps::WRITE, PinMaps::SERVO},
  {"servo_4", 23, PinMaps::WRITE, PinMaps::SERVO},
};
// ------------- ANYTHING BELOW THIS LINE IS NOT STATION SPECIFIC AND CAN BE USED FOR ALL STATIONS. ---------------------


#define LED_PIN 9
#define LED_COUNT 1

#define TOF_I2C_FREQ  100000
#define TOF_ADDR_7BIT 0x29  // VL53L3CX default address

const int PWM_FREQ = 50;
const int PWM_RES = 14;

std::vector<SoftWire*> bus;
std::vector<VL53LX*> tof_sensors;
std::vector<int> tof_mm;

std::vector<bool> tof_present;
// For each pin_map entry: its index into tof_sensors/tof_present/tof_mm, or -1
// if the entry is not a TF sensor. pin_map and the tof_* vectors are indexed
// differently as soon as pin_map contains anything other than TF sensors.
std::vector<int> pin_to_tof;

WebSocketsClient ws;
Adafruit_NeoPixel status_led(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
RosTypes::StatusMsg station_status = RosTypes::StatusMsg(STATION_ID, RosTypes::OFFLINE, supported_operations, {});

static uint32_t pubSeq = 0; // Publisher sequence indicates which sequence of data is being transmitted

void servoWrite(int servoPin, int angle) {
  int us = map(angle, 0, 180, 500, 2400);   // the range 500-2400 provides full travel between 0 and 180 degrees
  ledcWrite(servoPin, (uint32_t)((us / 20000.0) * ((1 << PWM_RES) - 1)));
}

void initialize_pin_map() {
  pin_to_tof.assign(pin_map.size(), -1);

  for (const auto& pin : pin_map) {
    // Distance sensors always need an output trigger and an input echo, regardless of
    // the signal's direction (which is READ from ROS' point of view).
    if (pin.type == PinMaps::DIST_SENSOR) {
      pinMode(pin.pins[0], OUTPUT); // Trigger pin
      digitalWrite(pin.pins[0], LOW);
      pinMode(pin.pins[1], INPUT);  // Echo pin
      continue;
    }

    if(pin.type == PinMaps::TF_SENSOR) {
      bus.push_back(new SoftWire(pin.pins[1], pin.pins[0]));
      tof_sensors.push_back(new VL53LX(bus.back(), -1));
      tof_mm.push_back(-1);
      pin_to_tof[&pin - &pin_map[0]] = tof_sensors.size() - 1;

      bus.back()->beginBus();
      bus.back()->setClock(TOF_I2C_FREQ);

      bus.back()->beginTransmission(TOF_ADDR_7BIT);
      uint8_t err = bus.back()->endTransmission();
      if (err) {
        Serial.printf("ToF (SDA=%d): not found at 0x%02X (err %d) - skipped\n",
                      pin.pins[1], TOF_ADDR_7BIT, err);

        tof_present.push_back(false);
        continue;
      }

      int status = tof_sensors.back()->InitSensor(TOF_ADDR_7BIT << 1);
      tof_present.push_back(true);
      Serial.printf("ToF(SDA=%d): found, init status = %d\n",
                        pin.pins[1], status);
      
      tof_sensors.back()->VL53LX_StartMeasurement();
      continue;
    }

    if (pin.direction == PinMaps::WRITE || pin.direction == PinMaps::READ_WRITE) {

      pinMode(pin.pin, OUTPUT);
      if (pin.type == PinMaps::ON_OFF) {
        digitalWrite(pin.pin, LOW); // Ensure that all ON_OFF pins are LOW at startup
      }

      if (pin.type == PinMaps::SERVO) {
        ledcAttach(pin.pin, PWM_FREQ, PWM_RES);
        servoWrite(pin.pin, 0); // Initialize servo to 0 degrees
      }


    } else if (pin.direction == PinMaps::READ) {
      pinMode(pin.pin, INPUT);
    }
  }
}

void setup_status_messages(){
  station_status.station_identifier = STATION_ID;
  station_status.state = RosTypes::OFFLINE;
  station_status.supported_operations = supported_operations;
  
  station_status.capacity_keys = MAX_CAPACITY_KEYS;
  station_status.capacity_values = MAX_CAPACITY_VALUES;
  station_status.postion = STATION_POSITION;
  station_status.rotation = STATION_ROTATION;
  station_status.robot_ip = ROBOT_IP;

  station_status.controller_name = CONTROLLER_NAME;

  std::vector<RosTypes::SignalDescriptor> signals;

  for (const auto& pin : pin_map) {
    RosTypes::SignalDescriptor signal;
    signal.name = pin.name;
    signal.direction = pin.direction;

    if (pin.type == PinMaps::ON_OFF) {
      signal.value.type = RosTypes::BOOLEAN;
      signal.value.bool_value = false; // Default to false (LOW)
    } else if (pin.type == PinMaps::SERVO) {
      signal.value.type = RosTypes::INTEGER;
      signal.value.int_value = 0;
    } else if (pin.type == PinMaps::DIST_SENSOR) {
      signal.value.type = RosTypes::FLOAT;
      signal.value.float_value = 0.0; // Default to 0.0 cm
    } else if (pin.type == PinMaps::ADC_READ) {
      signal.value.type = RosTypes::INTEGER;
      signal.value.int_value = 0; // Default to 0 
    } else if (pin.type == PinMaps::TF_SENSOR) {
      signal.value.type = RosTypes::INTEGER;
      signal.value.int_value = -1; // Default to -1 (not detected)
    }

    signals.push_back(signal);
  }

  station_status.signals = signals;
}

//Signal processing functions
double read_ultrasonic_sensor(uint8_t trigger_pin, uint8_t echo_pin) {
  digitalWrite(trigger_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigger_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger_pin, LOW);

  // Wait max 25 ms for the echo, which covers the sensor's ~4 m range
  const unsigned long TIMEOUT_US = 25000;
  unsigned long duration = pulseIn(echo_pin, HIGH, TIMEOUT_US);
  if (duration > 0) {
    return duration * 0.0343 / 2; // distance [cm] = time [us] * speed of sound [cm/us] / 2
  }
  return NAN; // No echo received; the caller decides what to do with a missed read
}


static int pollSensor(int index)
{
   if (!tof_present[index]) return -1;

   uint8_t ready = 0;
   if (tof_sensors[index]->VL53LX_GetMeasurementDataReady(&ready) != 0 || !ready) return -2;

   VL53LX_MultiRangingData_t data;
   int status = tof_sensors[index]->VL53LX_GetMultiRangingData(&data);
   int distance_mm = -1;
   if (status == 0) {
      // Serial.print("ToF sensor '");
      // Serial.print(pin_map[index].name);
      // Serial.print("' found ");
      // Objects are sorted nearest first; keep the closest VALID one
      // (RangeStatus 0). Anything else is a failed/unreliable measurement.
      for (int j = 0; j < data.NumberOfObjectsFound; j++) {
         if (data.RangeData[j].RangeStatus == VL53LX_RANGESTATUS_RANGE_VALID) {
            distance_mm = data.RangeData[j].RangeMilliMeter;
            // Serial.print("ToF sensor '");
            // Serial.print(pin_map[index].name);
            // Serial.print("' distance: ");
            // Serial.print(distance_mm);
            // Serial.println(" mm");
            break;
         }
      }
   }
   tof_sensors[index]->VL53LX_ClearInterruptAndStartMeasurement();
   return distance_mm;
}

// HC-SR04 style sensors need ~60 ms between pings, otherwise the previous ping's
// echoes are still bouncing around and reads time out or come back wrong.
const uint32_t DIST_READ_INTERVAL_MS = 60;
// Only report 0 ("nothing in range") after this many consecutive misses, so a single
// dropped echo doesn't make the value flicker to 0.
const uint8_t DIST_MAX_MISSES = 5;

void perform_reads(){
  static uint32_t last_read_ms = 0;
  static uint8_t misses = 0;

  for (auto& pin : pin_map) {
    if (pin.direction == PinMaps::READ || pin.direction == PinMaps::READ_WRITE) {
      if (pin.type == PinMaps::DIST_SENSOR) {
         if (millis() - last_read_ms < DIST_READ_INTERVAL_MS) {
            continue;
          }
          last_read_ms = millis();
        double distance = read_ultrasonic_sensor(pin.pins[0], pin.pins[1]);
        if (isnan(distance)) {
          if (misses < DIST_MAX_MISSES) {
            misses++;
            continue; // Keep the last valid value
          }
          distance = 0.0;
        } else {
          misses = 0;
        }
        for (auto& signal : station_status.signals) {
          if (signal.name == pin.name) {
            signal.value.float_value = distance;
            continue;
          }
        }
      }
      if (pin.type == PinMaps::ADC_READ) {
        int adc_value = analogRead(pin.pin);
        for (auto& signal : station_status.signals) {
          if (signal.name == pin.name) {
            signal.value.int_value = adc_value;
            continue;
          }
        }
      }
      if (pin.type == PinMaps::TF_SENSOR) {
        int tof_index = pin_to_tof[&pin - &pin_map[0]];
        int distance_mm = tof_index >= 0 ? pollSensor(tof_index) : -1;
        if (distance_mm == -2) {
          continue; // Not ready yet, skip this cycle
        }
        // Serial.print("ToF sensor '");
        // Serial.print(pin.name);
        // Serial.print("' distance: ");
        // if (distance_mm >= 0) {
        //   Serial.print(distance_mm);
        //   Serial.println(" mm");
        // } else {
        //   Serial.println("not detected");
        // }
        for (auto& signal : station_status.signals) {
          if (signal.name == pin.name) {
            signal.value.int_value = distance_mm;
            continue;
          }
        }
      }

    }
  }
}

// Turn on the LED with the color corresponding to the station state
static void ledOn(uint8_t state) {
  switch (state) {
    case RosTypes::OFFLINE:
      status_led.setPixelColor(0, status_led.Color(0, 0, 0));   // Off (other LEDs indicate ESP is on)
      break;
    case RosTypes::IDLE:
      status_led.setPixelColor(0, status_led.Color(0, 20, 0));    // Green
      break;
    case RosTypes::BUSY:
      status_led.setPixelColor(0, status_led.Color(20, 20, 0));   // Yellow
      break;
    case RosTypes::MAINTENANCE:
      status_led.setPixelColor(0, status_led.Color(0, 0, 20));    // Blue
      break;
    case RosTypes::FAULT:
      status_led.setPixelColor(0, status_led.Color(20, 0, 0));    // Red
      break;
    case RosTypes::WAITING_FOR_ROS:
      status_led.setPixelColor(0, status_led.Color(20, 0, 0));   // Purple
      break;
    default:
      status_led.setPixelColor(0, status_led.Color(20, 20, 20)); // White for unknown state
      break;
  }
  status_led.show();
}

// Build the JSON status payload sent to the server. This describes the station's
// identity, state, supported operations and the current values of all signals so
// the controller can decide whether to accept new commands or report a fault.
static void constructStatusMsg(JsonDocument &doc) {
  doc.clear();

  doc["station_identifier"] = STATION_ID;
  doc["state"] = station_status.state;
  doc["controller_name"] = station_status.controller_name;
  doc["position"] = station_status.postion;
  doc["rotation"] = station_status.rotation;
  doc["robot_ip"] = ROBOT_IP;
  
  JsonArray capacity_keys = doc["capacity_keys"].to<JsonArray>();
  for (const uint8_t key : station_status.capacity_keys) {
    capacity_keys.add(key);
  }
  JsonArray capacity_values = doc["capacity_values"].to<JsonArray>();
  for (const uint32_t value : station_status.capacity_values) {
    capacity_values.add(value);
  }

  JsonArray operations = doc["supported_operations"].to<JsonArray>();
  for (const RosTypes::Operation op : supported_operations) {
    operations.add(op);
  }

  JsonArray signals = doc["signals"].to<JsonArray>();

  for (const RosTypes::SignalDescriptor &signal : station_status.signals) {
    JsonObject signalObj = signals.add().to<JsonObject>();
    signalObj["name"] = signal.name;
    signalObj["direction"] = signal.direction;

    JsonObject valueObj = signalObj["value"].to<JsonObject>();
    valueObj["type"] = signal.value.type;

    switch (signal.value.type) {
      case RosTypes::BOOLEAN:
        valueObj["bool_value"] = signal.value.bool_value;
        break;
      case RosTypes::INTEGER:
        // ParameterValue.integer_value is int64; the rclnodejs bridge only accepts
        // int64 as a BigInt string like "42n" and rejects plain JSON numbers.
        valueObj["integer_value"] = String(signal.value.int_value) + "n";
        break;
      case RosTypes::FLOAT:
        // ParameterValue names this field double_value; unknown keys are silently dropped.
        valueObj["double_value"] = signal.value.float_value;
        break;
      case RosTypes::STRING:
        valueObj["string_value"] = signal.value.string_value;
        break;
      default:
        // Handle unknown type if necessary
        break;
    }
  }
}

// This function applies a specified SignalDescriptor from ROS2 to signal_stored, 
// such that said signal can be stored for further use on the ESP and as feedback
// to the ROS2 side of things
// Returns bool to specify if recived signal was properly received
// This is static because it is only used by other static functions and to make 
// naming variables not conflict with other variables

static bool applySignalDescriptor(JsonObjectConst descriptor) {

  Serial.println("Applying signal descriptor:");
  
  // Extract the name, value (datatype unspecified), and actual type of value
  const String name = descriptor["name"].as<String>();
  JsonObjectConst value = descriptor["value"];  // value is a ParameterValue() on ROS2 side, hence keep it as Json
  uint8_t type = value["type"] | 0;             // Default to 0, as 0 indicate "no type"

  if (name.isEmpty()) {
    Serial.println("Ignoring signal descriptor with an empty name");
    return false;
  }

  if (type == 0) {
    Serial.printf("Signal '%s' has an invalid type\n", name.c_str());
    return false;
  }

  PinMaps::PinMapElement* pin = nullptr;
  for (auto& p : pin_map) {
    if (p.name == name) {
      pin = &p;
      break;
    }
  }

  if (!pin) {
    Serial.printf("Signal '%s' does not correspond to any known pin\n", name.c_str());
    return false;
  }

  if(pin->direction == PinMaps::READ) {
    Serial.printf("Signal '%s' is read-only and cannot be set\n", name.c_str());
    return false;
  }

  switch (pin->type) {
    case PinMaps::ON_OFF:
      if (type != RosTypes::BOOLEAN) {
        Serial.printf("Signal '%s' expects a boolean value\n", name.c_str());
        return false;
      }
      Serial.printf("Setting pin '%s' (pin %d) to %s\n", name.c_str(), pin->pin, value["bool_value"] | false ? "HIGH" : "LOW");
      digitalWrite(pin->pin, value["bool_value"] | false ? HIGH : LOW);  
      
      break;

    case PinMaps::SERVO:
      if (type != RosTypes::INTEGER) {
        Serial.printf("Signal '%s' expects an integer value\n", name.c_str());
        return false;
      }
      // The bridge sends int64 as a BigInt string ("90n"); strtoll stops at the 'n'.
      // Plain numbers are still accepted. Defaults to 0 degrees if not specified.
      Serial.printf("Setting servo '%s' to %s degrees\n", name.c_str(), value["integer_value"].as<const char*>());  
      servoWrite(pin->pin, value["integer_value"].is<const char*>()
                             ? (int)strtoll(value["integer_value"].as<const char*>(), nullptr, 10)
                             : (int)(value["integer_value"] | 0));
      break;

    case PinMaps::DIST_SENSOR:
      Serial.printf("Signal '%s' is read-only and cannot be set\n", name.c_str());
      return false;

    default:
      Serial.printf("Signal '%s' has an unknown pin type\n", name.c_str());
      return false;
  }
  return true;
}

// This function reads all SignalDescriptors provided by ROS2 one at a time
// in the function applySignalDescriptor.
static bool applySignalDescriptors(JsonArrayConst signals) {
  bool allApplied = true;
  for (JsonObjectConst descriptor : signals) {
    if (!applySignalDescriptor(descriptor)) {
      allApplied = false;
    }
  }
  return allApplied;
}

// All incoming WebSocket payloads are parsed here. The frame may contain an ACK for
// a previously sent publish, an error report, or a command object that updates local
// signal values. Each command is validated before it is applied so an invalid array or
// type does not corrupt the station state.
static void handleFrame(const uint8_t* data, size_t len) {
  static JsonDocument doc;
  doc.clear();

  Serial.printf("Received frame: %.*s\n", (int)len, (char*)data);
  // This function puts all the data inside the JsonDocument doc.
  // And if it fails to do so, return
  if (deserializeJson(doc, data, len)) {
    return;
  }

  if (strcmp(doc["event"] | "", "message") == 0) {
    JsonVariantConst payload_received = doc["payload"];
    static JsonDocument command_payload;
    JsonArrayConst signals = payload_received["signals"].as<JsonArrayConst>();

    Serial.printf("Received command with %u signals\n", signals.size());
    if (signals.isNull() && payload_received["data"].is<const char*>()) {
      command_payload.clear();
      DeserializationError err = deserializeJson(
        command_payload,
        payload_received["data"].as<const char*>()
      );
      if (err) {
        Serial.printf("Invalid command JSON: %s\n", err.c_str());
        return;
      }
      signals = command_payload["signals"].as<JsonArrayConst>();
    }

    if (signals.isNull()) {
      Serial.println("Invalid command: expected a SignalDescriptorArray payload");
      return;
    }
    
    const bool applied = applySignalDescriptors(signals);
    if (!applied) {
      Serial.println("Command contained one or more signals that were not applied");
    }
  }
}

// Triggers whenever the websocket receives a message from wifi
static void onWsEvent(WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED: {
      Serial.println("Station state set to IDLE; ws connected");
      station_status.state = RosTypes::IDLE;

      // This ensures the publisher stays connected by subscribing to the command
      // channel for this station.
      JsonDocument subscription;
      subscription["id"] = "sub";
      subscription["kind"] = "subscribe";
      
      // substring simply removes the slash (/) from the existing string
      subscription[WS_PATH.substring(1)] = std::format("/station_esp/{}/cmd", STATION_ID).c_str();

      String text;
      serializeJson(subscription, text);
      ws.sendTXT(text);
      break;
    }
    case WStype_DISCONNECTED:
      Serial.println("Station state set to OFFLINE; ws disconnected");
      station_status.state = RosTypes::WAITING_FOR_ROS;
      break;
    case WStype_TEXT:
      handleFrame(payload, len);
      break;
    case WStype_ERROR:
      Serial.println("Station state set to FAULT; WebSocket error!");
      station_status.state = RosTypes::FAULT;
      if (payload && len > 0) {
        Serial.printf("Error: %.*s\n", (int)len, (char*)payload);
      }
      break;
  }
}

// Connect the ESP to the local WiFi network and then bring up the WebSocket client.
// The firmware continues to run the dispense logic while the connection is still in
// progress, which keeps the hardware responsive during startup and reconnection.
void connect_to_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // before begin(): no modem sleep latency
  WiFi.begin(SSID, PASS);

  Serial.println("Connecting to Wifi...");
  while (WiFi.status() != WL_CONNECTED) {}

  Serial.println("\nWiFi connected!");

  Serial.print("ESP IP: ");
  Serial.println(WiFi.localIP());

  Serial.print("Subnet Mask: ");
  Serial.println(WiFi.subnetMask());

  Serial.print("Gateway IP: ");
  Serial.println(WiFi.gatewayIP());

  Serial.print("Signal strength: ");
  Serial.print(WiFi.RSSI());
  Serial.println(" dBm");

  Serial.print("WebSocket server: ");
  Serial.println(SERVER);

  station_status.state = RosTypes::WAITING_FOR_ROS;

}
void connect_to_ros() {
  static bool started = false;
  if (!started) {
    ws.begin(SERVER, WS_PORT, WS_PATH);
    ws.onEvent(onWsEvent);
    ws.setReconnectInterval(5000);
    ws.enableHeartbeat(15000, 3000, 2);
    started = true;
  }
  ws.loop();   // drives the connect and fires WStype_CONNECTED -> IDLE
}

void publish_status() {

  static uint32_t last_publish_time = 0;
  
  if (millis() - last_publish_time < STATUS_PUBLISH_INTERVAL_MS) {
    return; // Only publish every 1 second
  }
  last_publish_time = millis();

  JsonDocument status_msg;

  constructStatusMsg(status_msg);

  pubSeq++;
      
  static JsonDocument publish_msg;
  publish_msg.clear();
  publish_msg["id"] = pubSeq;
  publish_msg["kind"] = "publish"; 
  publish_msg[WS_PATH.substring(1)] = // The bridge expects the capability name without the leading slash.
    std::format("/station_esp/{}/status", STATION_ID).c_str();
  publish_msg["payload"] = status_msg;

  static String text;
  text.clear();
  text.reserve(measureJson(publish_msg));
  serializeJson(publish_msg, text);
  ws.sendTXT(text); // auto res = ws.sendTXT(text);
  //}

}

void setup() {
  Serial.begin(115200);

  initialize_pin_map();
  setup_status_messages();

  status_led.begin();
}

// Keep the station state machine active, publishes status at a fixed interval when the 
// WebSocket is ready, listens for incoming frames, and runs the mechanical dispense cycle
// as a background action.
void loop() {

  switch (station_status.state) {
    case RosTypes::OFFLINE:
      Serial.println("Station state set to OFFLINE; attempting to connect to WiFi...");
      connect_to_wifi();
      break;
    case RosTypes::WAITING_FOR_ROS:
      Serial.println("Station state set to WAITING_FOR_ROS; attempting to connect to ROS...");
      connect_to_ros();
      ws.loop();
      break;
    case RosTypes::BUSY:
      ws.loop();
      publish_status(); // Publish status every 100 ms
      break;
    case RosTypes::IDLE:
      ws.loop();
      perform_reads(); // Read all signals from the ESP and update signal_stored accordingly
      publish_status(); // Publish status every 100 ms
      break;
    case RosTypes::MAINTENANCE:
      break;
  }

  ledOn(station_status.state); // Update LED state of ESP regularly for visual feedback

  // Delay for 1 millisecond
}