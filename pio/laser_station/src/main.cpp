#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Arduino.h>
#include <inttypes.h>
#include <errno.h>
#include <utility>
#include <vector>

#define LED_PIN 8
#define LED_COUNT 1

// WiFi and WebSocket configuration
const char* stationID = "a401326602484881b0a2dae3b7a99bff"; // ORIGNAL UUID: "a4013266-0248-4881-b0a2-dae3b7a99bff";
const char* SSID = "TP-Link_285E"; // "TP-Link_21A1"; // 
const char* PASS = "gruppe543"; // "75237547";
const char* SERVER = "192.168.0.106"; // "192.168.1.102"; 
String WS_PATH = "/capability"; // The path of the websocket where messages are transmitted and received

const uint16_t WS_PORT = 9000; // Currently assigned as http port to transmit websocket data

// Number of signal values of each compatible datatype
const uint8_t signal_count_bool = 1;
const uint8_t signal_count_int = 4;
const uint8_t signal_count_double = 2;
const uint8_t signal_count_string = 1;

// ATTENTION: THERE CAN ONLY BE ONE VECTOR OF EACH OF THE BELOW DATATYPES!!!
// Notice throughout the program that when said arrays are called,
// they are not done so as arrays of vectors.
// They are, rather called in if statements stating if e.g. 
// signal_count_byte_array == 1
const bool signal_count_byte_array = 1;
const bool signal_count_bool_array = 1; 
const bool signal_count_int_array = 1;
const bool signal_count_double_array = 1;;
const bool signal_count_string_array = 1;

// Number of signal values sent via wifi
const uint8_t signal_count =  signal_count_bool + 
                              signal_count_int + 
                              signal_count_double + 
                              signal_count_string + 
                              signal_count_byte_array +
                              signal_count_bool_array +
                              signal_count_int_array +
                              signal_count_double_array +
                              signal_count_string_array;

struct SignalDescriptor {
  // Booleans
  String bool_name[signal_count_bool]           = {"bool_test"};
  uint8_t bool_direction[signal_count_bool]     = {2};
  uint8_t bool_type                             = 1;
  bool bool_value[signal_count_bool]            = {0};

  // Integers
  String int_name[signal_count_int]             = {"int_test", "station_state", "servo_A_pos", "servo_B_pos"};
  uint8_t int_direction[signal_count_int]       = {2, 2, 1, 1};
  uint8_t int_type                              = 2;
  int64_t int_value[signal_count_int]           = {0, 255, 0, 0};

  // double
  String double_name[signal_count_double]       = {"double_test", "distance_1"};
  uint8_t double_direction[signal_count_double] = {2, 0};
  uint8_t double_type                           = 3;
  double double_value[signal_count_double]      = {0.0, 0.0};

  // Strings
  String string_name[signal_count_string]       = {"string_test"};
  uint8_t string_direction[signal_count_string] = {2};
  uint8_t string_type                           = 4;
  String string_value[signal_count_string]      = {"0"};

  // Vector array of bytes (uint8_t)
  String byte_array_name                        = "byte_array_test";
  uint8_t byte_array_direction                  = 2;
  uint8_t byte_array_type                       = 5;
  std::vector<uint8_t> byte_array_value         = std::vector<uint8_t>({0});

  // Vector array of bools
  String bool_array_name                        = "bool_array_test";
  uint8_t bool_array_direction                  = 2;
  uint8_t bool_array_type                       = 6;
  std::vector<bool> bool_array_value            = std::vector<bool>({0});

  // Vector array of integers
  String int_array_name                         = "int_array_test";
  uint8_t int_array_direction                   = 2;
  uint8_t int_array_type                        = 7;
  std::vector<int64_t> int_array_value          = std::vector<int64_t>({0});

  // Vector array of doubles
  String double_array_name                      = "double_array_test";
  uint8_t double_array_direction                = 2;
  uint8_t double_array_type                     = 8;
  std::vector<double> double_array_value        = std::vector<double>({0.0});

  // Vector array of string
  String string_array_name                      = "string_array_test";
  uint8_t string_array_direction                = 2;
  uint8_t string_array_type                     = 9;
  std::vector<String> string_array_value        = std::vector<String>({"0"});
};

SignalDescriptor signal_stored;

// This enum is dedicated to provide context of which signals are used when
enum signal_names {
  // Booleans

  // int
  SIGNAL_STATION_STATE = 1,
  SIGNAL_SERVO_A_POS = 2,
  SIGNAL_SERVO_B_POS = 3,

  // double
  SIGNAL_DISTANCE_1 = 1,

  // String

  // byte array

  // Bool array
  
  // Int array

  // Double array

  // String array
};

/*
THIS IS WHAT IS USED SPECIFICALLY FOR THE PCB STATION
REMOVE THE BELOW AND EVERYTHING THAT USES SAID VARIABLES AND FUNCTIONS FOR OTHER STATIONS
*/

// Pin definitions
const uint8_t servoPin_A = 10; // Servo pin 1
const uint8_t servoPin_B = 11; // Servo pin 2
const uint8_t trigPin = 2;     // Ultrasonic sensor trigger
const uint8_t echoPin = 3;     // Ultrasonic sensor echo

double read_ultrasonic_sensor(uint8_t trigger_pin, uint8_t echo_pin) {
  digitalWrite(trigger_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigger_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigger_pin, LOW);

  // Read pulses for max 10ms -> get about 100cm max
  long TIMEOUT_TIME = 10000;
  unsigned long duration = pulseIn(echo_pin, HIGH, TIMEOUT_TIME);
  if (duration > 0) {
    return duration * 0.0343 / 2; // distance = time (s) * speed_of_sound (m/s) / 2
  }
  return NULL; // Don't assign anything in case nothing is received by pulse
}

// Servo frequency and resolution ensures servo rotates according to assigned angle in function servoWrite(int)
const int freq = 50;
const int resolution = 14;

// Local function used to write to a servo motor an angle to travel to
void servoWrite(int servoPin, int angle) {
  int us = map(angle, 0, 180, 500, 2400);   // the range 500-2400 provides full travel between 0 and 180 degrees
  ledcWrite(servoPin, (uint32_t)((us / 20000.0) * ((1 << resolution) - 1)));
}

void loop_dispensing() {
  servoWrite(servoPin_A, signal_stored.int_value[SIGNAL_SERVO_A_POS]);
  servoWrite(servoPin_B, 180-signal_stored.int_value[SIGNAL_SERVO_B_POS]);
}

void PCB_station_init() {
  // initialize pins
  pinMode(servoPin_A, OUTPUT);
  pinMode(servoPin_B, OUTPUT);
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  // Use the LEDC peripheral to control the servo motors
  ledcAttach(servoPin_A, freq, resolution);
  ledcAttach(servoPin_B, freq, resolution);

  // tell servo to go to position in variable 'pos'
  servoWrite(servoPin_A, 180);
  servoWrite(servoPin_B, 0);
}

/*
PCB station variables and functions end here
*/

WebSocketsClient ws;
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
JsonDocument status_msg;

static uint32_t pubSeq = 0; // Publisher sequence indicates which sequence of data is being transmitted

enum LedState {
  STATION_DISCONNECTED_FROM_WIFI = 255,
  STATION_OFFLINE = 0,
  STATION_IDLE = 1,
  STATION_BUSY = 2,
  STATION_MAINTENANCE = 3,
  STATION_FAULT = 4
};

// Turn on the LED with the color corresponding to the station state
static void ledOn(uint8_t state) {

  signal_stored.int_value[SIGNAL_STATION_STATE] = state;

  switch (state) {
    case STATION_DISCONNECTED_FROM_WIFI:
      strip.setPixelColor(0, strip.Color(0, 0, 0));   // Off (other LEDs indicate ESP is on)
      break;
    case STATION_OFFLINE:
      strip.setPixelColor(0, strip.Color(20, 20, 20));  // White
      break;
    case STATION_IDLE:
      strip.setPixelColor(0, strip.Color(20, 20, 0));   // Yellow
      break;
    case STATION_BUSY:
      strip.setPixelColor(0, strip.Color(0, 20, 0));    // Green
      break;
    case STATION_MAINTENANCE:
      strip.setPixelColor(0, strip.Color(0, 0, 20));    // Blue
      break;
    case STATION_FAULT:
      strip.setPixelColor(0, strip.Color(20, 0, 0));    // Red
      break;
  }
  strip.show();
}

// Build the JSON status payload sent to the server. This describes the station's
// identity, state, supported operations and the current values of all signals so
// the controller can decide whether to accept new commands or report a fault.
static void constructStatusMsg(JsonDocument &doc, uint8_t state) {
  doc.clear();

  doc["station_identifier"] = stationID;
  doc["state"] = state;

  JsonArray operations = doc["supported_operations"].to<JsonArray>();
  operations.add(3); // This is a PCB-station. Hence, add value 3 to "supported_operations"

  JsonArray signals = doc["signals"].to<JsonArray>();

  // Updates all boolean signals in status_msg
  for (int i=0; i<signal_count_bool; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.bool_name[i];
    signal["direction"] = signal_stored.bool_direction[i];

    signal["value"]["type"] = signal_stored.bool_type;
    signal["value"]["bool_value"] = signal_stored.bool_value[i];
  }

  // Updates all integer signals in status_msg
  for (int i=0; i<signal_count_int; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.int_name[i];
    signal["direction"] = signal_stored.int_direction[i];

    signal["value"]["type"] = signal_stored.int_type;

    // Sprint int64_t value into char to send properly via wifi
    char integer_value[22];
    snprintf(integer_value, sizeof(integer_value), "%" PRId64 "n", signal_stored.int_value[i]);
    signal["value"]["integer_value"] = integer_value;
  }

  // Updates all double signals in status_msg
  for (int i=0; i<signal_count_double; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.double_name[i];
    signal["direction"] = signal_stored.double_direction[i];

    signal["value"]["type"] = signal_stored.double_type;
    signal["value"]["double_value"] = signal_stored.double_value[i];
  }

  // Updates all string signals in status_msg
  for (int i=0; i<signal_count_string; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.string_name[i];
    signal["direction"] = signal_stored.string_direction[i];

    signal["value"]["type"] = signal_stored.string_type;
    signal["value"]["string_value"] = signal_stored.string_value[i];
  }

  // Updates all byte/uint8_t array signals in status_msg
  if (signal_count_byte_array == 1) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.byte_array_name;
    signal["direction"] = signal_stored.byte_array_direction;

    signal["value"]["type"] = signal_stored.byte_array_type;
    JsonArray byte_values = signal["value"].createNestedArray("byte_array_value");
    for (const uint8_t value : signal_stored.byte_array_value) {
      byte_values.add(value);
    }
  }

  // Updates all bool array signals in status_msg
  if (signal_count_bool_array == 1) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.bool_array_name;
    signal["direction"] = signal_stored.bool_array_direction;

    signal["value"]["type"] = signal_stored.bool_array_type;
    JsonArray bool_values = signal["value"].createNestedArray("bool_array_value");
    for (const bool value : signal_stored.bool_array_value) {
      bool_values.add(value);
    }
  }

  // Updates all int array signals in status_msg
  if (signal_count_int_array == 1) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.int_array_name;
    signal["direction"] = signal_stored.int_array_direction;

    signal["value"]["type"] = signal_stored.int_array_type;
    JsonArray int_values = signal["value"].createNestedArray("integer_array_value");
    for (const int64_t value : signal_stored.int_array_value) {
      // Sprint int64_t value into char to send properly via wifi
      char integer_value[22];
      snprintf(integer_value, sizeof(integer_value), "%" PRId64 "n", value);
      int_values.add(integer_value);
    }
  }

  // Updates all double array signals in status_msg
  if (signal_count_double_array == 1) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.double_array_name;
    signal["direction"] = signal_stored.double_array_direction;

    signal["value"]["type"] = signal_stored.double_array_type;
    JsonArray double_values = signal["value"].createNestedArray("double_array_value");
    for (const double value : signal_stored.double_array_value) {
      double_values.add(value);
    }
  }

  // Updates all string array signals in status_msg
  if (signal_count_string_array == 1) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.string_array_name;
    signal["direction"] = signal_stored.string_array_direction;

    signal["value"]["type"] = signal_stored.string_array_type;
    JsonArray string_values = signal["value"].createNestedArray("string_array_value");
    for (const String& value : signal_stored.string_array_value) {
      string_values.add(value);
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

  // Extract the name, value (datatype unspecified), and actual type of value
  const String name = descriptor["name"].as<String>();
  JsonObjectConst value = descriptor["value"];  // value is a ParameterValue() on ROS2 side, hence keep it as Json
  uint8_t type = value["type"] | 0;             // Default to 0, as 0 indicate "no type"

  if (name.isEmpty()) {
    Serial.println("Ignoring signal descriptor with an empty name");
    return false;
  }

  // apply booleans from received SignalDescriptor
  if (type == signal_stored.bool_type) {
    JsonVariantConst item = value["bool_value"];
    if (!item.is<bool>()) {
      Serial.printf("Signal '%s' requires a boolean value\n", name.c_str());
      return false;
    }

    // For every existing boolean in SignalDescriptor, 
    // check if input name matches and direction is not 0 
    // (meaning ROS only takes this variable as input, and thus cannot overwrite the variable)
    for (int i = 0; i < signal_count_bool; i++) {
      if (signal_stored.bool_name[i] == name && 
          signal_stored.bool_direction[i] != 0) {
        signal_stored.bool_value[i] = item.as<bool>();
        return true;
      }
    }
  } 

  // apply integers from received SignalDescriptor
  else if (type == signal_stored.int_type) {
    JsonVariantConst item = value["integer_value"];

    // When dealing with a raw int64_t received from ROS2, it is received as an object (const char*),
    // hence it must be converted into a "long long" aka. int64_t
    char* end;
    int64_t parsed = strtoll(item, &end, 10); // the "10" specifies that it is in base 10
    errno = 0;

    // Check for overflow with ERANGE and for wrong datatype with end
    if (errno == ERANGE || item == end) {
      Serial.printf("Signal '%s' requires an integer value\n", name.c_str());
      return false;
    }

    for (int i = 0; i < signal_count_int; i++) {
      if (signal_stored.int_name[i] == name &&
          signal_stored.int_direction[i] != 0) {
        signal_stored.int_value[i] = parsed;
        return true;
      }
    }

  // apply doubles from received SignalDescriptor
  } else if (type == signal_stored.double_type) {
    JsonVariantConst item = value["double_value"];
    if (!item.is<double>()) {
      Serial.printf("Signal '%s' requires a numeric value\n", name.c_str());
      return false;
    }
    for (int i = 0; i < signal_count_double; i++) {
      if (signal_stored.double_name[i] == name &&
          signal_stored.double_direction[i] != 0) {
        signal_stored.double_value[i] = item.as<double>();
        return true;
      }
    }

  // apply strings from received SignalDescriptor
  } else if (type == signal_stored.string_type) {
    JsonVariantConst item = value["string_value"];
    if (!item.is<const char*>()) {
      Serial.printf("Signal '%s' requires a string value\n", name.c_str());
      return false;
    }
    for (int i = 0; i < signal_count_string; i++) {
      if (signal_stored.string_name[i] == name && 
          signal_stored.string_direction[i] != 0) {
        signal_stored.string_value[i] = item.as<String>();
        return true;
      }
    }
  
  // apply byte arrays from received SignalDescriptor
  } else if (type == signal_stored.byte_array_type) {
    JsonArrayConst items = value["byte_array_value"].as<JsonArrayConst>();
    if (items.isNull()) {
      Serial.printf("Signal '%s' requires a byte array\n", name.c_str());
      return false;
    }
    if (signal_count_byte_array == 1) {
      if (signal_stored.byte_array_name == name &&
          signal_stored.byte_array_direction != 0) {
        std::vector<uint8_t> updated;
        updated.reserve(items.size()); // Allocates space for the size of items array

        // Extract raw int64_t from const char*, which turns it out
        // can be directly extracted as the desired datatype.
        for (JsonVariantConst item : items) {
          if (!item.is<uint8_t>()) {
            Serial.printf("Signal '%s' byte values must be in [0, 255]\n", name.c_str());
            return false;
          }
          updated.push_back(item.as<uint8_t>());
        }
        signal_stored.byte_array_value = updated;
        return true;
      }
    }
  
  // apply boolean arrays from received SignalDescriptor
  } else if (type == signal_stored.bool_array_type) {
    JsonArrayConst items = value["bool_array_value"].as<JsonArrayConst>();
    if (items.isNull()) {
      Serial.printf("Signal '%s' requires a boolean array\n", name.c_str());
      return false;
    }
    if (signal_count_bool_array == 1) {
      if (signal_stored.bool_array_name == name && 
          signal_stored.bool_array_direction != 0) {
        std::vector<bool> updated;
        updated.reserve(items.size()); // Allocates space for the size of items array

        // Extract raw int64_t from const char*, which turns it out
        // can be directly extracted as the desired datatype.
        for (JsonVariantConst item : items) {
          if (!item.is<bool>()) {
            Serial.printf("Signal '%s' requires only boolean array values\n", name.c_str());
            return false;
          }
          updated.push_back(item.as<bool>());
        }
        signal_stored.bool_array_value = updated;
        return true;
      }
    }
  
  // apply integer arrays from received SignalDescriptor
  } else if (type == signal_stored.int_array_type) {
    JsonArrayConst items = value["integer_array_value"].as<JsonArrayConst>();
    if (items.isNull()) {
      Serial.printf("Signal '%s' requires an integer array\n", name.c_str());
      return false;
    }
    if (signal_count_int_array == 1) {
      if (signal_stored.int_array_name == name &&
          signal_stored.int_array_direction != 0) {
        std::vector<int64_t> updated;
        updated.reserve(items.size()); // Allocates space for the size of items array

        // Extract raw int64_t from const char*, which turns it out
        // can be directly extracted as the desired datatype.
        for (JsonVariantConst item : items) {
          int64_t parsed;
          if (item.is<int64_t>()) {
            parsed = item.as<int64_t>();
          }
          else {
            Serial.printf("Signal '%s' requires only integer array values\n", name.c_str());
            return false;
          }

          updated.push_back(parsed);
        }
        signal_stored.int_array_value = updated;
        return true;
      }
    }
  
  // apply double arrays from received SignalDescriptor
  } else if (type == signal_stored.double_array_type) {
    JsonArrayConst items = value["double_array_value"].as<JsonArrayConst>();
    if (items.isNull()) {
      Serial.printf("Signal '%s' requires a numeric array\n", name.c_str());
      return false;
    }
    if (signal_count_double_array == 1) {
      if (signal_stored.double_array_name == name && 
          signal_stored.double_array_direction != 0) {
        std::vector<double> updated;
        updated.reserve(items.size()); // Allocates space for the size of items array

        // Extract raw int64_t from const char*, which turns it out
        // can be directly extracted as the desired datatype.
        for (JsonVariantConst item : items) {
          if (!item.is<double>()) {
            Serial.printf("Signal '%s' requires only numeric array values\n", name.c_str());
            return false;
          }
          updated.push_back(item.as<double>());
        }
        signal_stored.double_array_value = updated;
        return true;
      }
    }
  
  // apply string arrays from received SignalDescriptor
  } else if (type == signal_stored.string_array_type) {
    JsonArrayConst items = value["string_array_value"].as<JsonArrayConst>();
    if (items.isNull()) {
      Serial.printf("Signal '%s' requires a string array\n", name.c_str());
      return false;
    }
    if (signal_count_string_array == 1) {
      if (signal_stored.string_array_name == name &&
          signal_stored.string_array_direction != 0) {
        std::vector<String> updated;
        updated.reserve(items.size()); // Allocates space for the size of items array

        // Extract raw int64_t from const char*, which turns it out
        // can be directly extracted as the desired datatype.
        for (JsonVariantConst item : items) {
          if (!item.is<const char*>()) {
            Serial.printf("Signal '%s' requires only string array values\n", name.c_str());
            return false;
          }
          updated.push_back(item.as<String>());
        }
        signal_stored.string_array_value = std::move(updated); // Moves each string element elementwise
        return true;
      }
    }
  } 
  
  // Parameter type spans from 1-9. Any other SignalDescriptor types used will not be registered
  else {
    Serial.printf("Signal '%s' has unsupported parameter type %u\n", name.c_str(), type);
    return false;
  }

  // At this point, if no names match any of the SignalDescriptor types, render SignalDescriptor unread
  Serial.printf(
    "No writable ESP signal named '%s' has parameter type %u\n",
    name.c_str(),
    type
  );
  return false;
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

  // This function puts all the data inside the JsonDocument doc.
  // And if it fails to do so, return
  if (deserializeJson(doc, data, len)) {
    return;
  }

  if (strcmp(doc["event"] | "", "message") == 0) {
    JsonVariantConst payload_received = doc["payload"];
    static JsonDocument command_payload;
    JsonArrayConst signals = payload_received["signals"].as<JsonArrayConst>();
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

    constructStatusMsg(status_msg, signal_stored.int_value[SIGNAL_STATION_STATE]);
    
    // Publish status message every PUB_PERIOD_US microseconds. This is done for stability
      //if (wsReady && (int32_t)(micros() - nextPubUs) >= 0) {
        
    pubSeq++;
        
    static JsonDocument publish_msg;
    publish_msg.clear();
    publish_msg["id"] = pubSeq;
    publish_msg["kind"] = "publish"; 
    publish_msg[WS_PATH.substring(1)] = // The bridge expects the capability name without the leading slash.
      "/station_esp/a401326602484881b0a2dae3b7a99bff/receive_from_esp";
    publish_msg["payload"] = status_msg;

    static String text;
    text.clear();
    text.reserve(measureJson(publish_msg));
    serializeJson(publish_msg, text);
    ws.sendTXT(text); // auto res = ws.sendTXT(text);
    //}

    Serial.print("Current signal values -> ");

    // Booleans
    for (int i = 0; i < signal_count_bool; i++) {
      Serial.print(signal_stored.bool_name[i]);
      Serial.printf(": %s, ", signal_stored.bool_value[i] ? "true" : "false");
    }

    // Integers
    for (int i = 0; i < signal_count_int; i++) {
      Serial.print(signal_stored.int_name[i]);
      Serial.printf(": %" PRId64 ", ", signal_stored.int_value[i]);
    }

    // doubles
    for (int i = 0; i < signal_count_double; i++) {
      Serial.print(signal_stored.double_name[i]);
      Serial.printf(": %.17g, ", signal_stored.double_value[i]);
    }

    // Strings
    for (int i = 0; i < signal_count_string; i++) {
      Serial.print(signal_stored.string_name[i]);
      Serial.printf(": %s, ", signal_stored.string_value[i]);
    }

    // Byte arrays
    if (signal_count_byte_array == 1) {
      Serial.print(signal_stored.byte_array_name);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.byte_array_value.size(); j++) {
          Serial.printf("%i, ", signal_stored.byte_array_value[j]);
      }
      Serial.print("), ");
    }

    // Bool arrays
    if (signal_count_bool_array == 1) {
      Serial.print(signal_stored.bool_array_name);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.bool_array_value.size(); j++) {
          Serial.printf("%s, ", signal_stored.bool_array_value[j] ? "true" : "false");
      }
      Serial.print("), ");
    }

    // Int arrays
    if (signal_count_int_array == 1) {
      Serial.print(signal_stored.int_array_name);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.int_array_value.size(); j++) {
          Serial.printf("%" PRId64 ", ", signal_stored.int_array_value[j]);
      }
      Serial.print("), ");
    }

    // double arrays
    if (signal_count_double_array == 1) {
      Serial.print(signal_stored.double_array_name);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.double_array_value.size(); j++) {
          Serial.printf("%f, ", signal_stored.double_array_value[j]);
      }
      Serial.print("), ");
    }

    // String arrays
    if (signal_count_string_array) {
      Serial.print(signal_stored.string_array_name);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.string_array_value.size(); j++) {
          Serial.printf("%s, ", signal_stored.string_array_value[j].c_str());
      }
      Serial.print("), ");
    }

    Serial.println();

  }
}

// Triggers whenever the websocket receives a message from wifi
static void onWsEvent(WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED: {
      Serial.println("Station state set to IDLE; ws connected");
      signal_stored.int_value[SIGNAL_STATION_STATE] = STATION_IDLE;

      // This ensures the publisher stays connected by subscribing to the command
      // channel for this station.
      JsonDocument subscription;
      subscription["id"] = "sub";
      subscription["kind"] = "subscribe";
      
      // substring simply removes the slash (/) from the existing string
      subscription[WS_PATH.substring(1)] = "/station_esp/a401326602484881b0a2dae3b7a99bff/send_to_esp";

      String text;
      serializeJson(subscription, text);
      ws.sendTXT(text);
      break;
    }
    case WStype_DISCONNECTED:
      Serial.println("Station state set to OFFLINE; ws disconnected");
      signal_stored.int_value[SIGNAL_STATION_STATE] = STATION_OFFLINE;
      break;
    case WStype_TEXT:
      handleFrame(payload, len);
      break;
    case WStype_ERROR:
      Serial.println("Station state set to FAULT; WebSocket error!");
      signal_stored.int_value[SIGNAL_STATION_STATE] = STATION_FAULT;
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

  signal_stored.int_value[SIGNAL_STATION_STATE] = STATION_OFFLINE;

  // Begin and configure websocket
  ws.begin(SERVER, WS_PORT, WS_PATH.c_str());
  ws.onEvent(onWsEvent);                      // this event handler gets prompted using ws.loop()
  ws.setReconnectInterval(1000);              // Set in ms how long to wait before sending connection msg again

  // Maintains connection with server, 
  // sends ping every 15s, expects pong within 3s, 
  // disconnects after 2 missed pongs
  ws.enableHeartbeat(15000, 3000, 2);
}

void setup() {
  Serial.begin(115200);

  PCB_station_init();

  // Initialize the NeoPixel strip
  strip.begin();
}

// Keep the station state machine active, publishes status at a fixed interval when the 
// WebSocket is ready, listens for incoming frames, and runs the mechanical dispense cycle
// as a background action.
void loop() {

  switch (signal_stored.int_value[SIGNAL_STATION_STATE]) {
    // In this state, the ESP is not connected to the WiFi
    case STATION_DISCONNECTED_FROM_WIFI:
      connect_to_wifi();
      break;

    // In this state, the ESP is connected to the WiFi, but cannot find the server
    case STATION_OFFLINE:

    // In this state, the ESP is connected to the WiFi and is able to find the server
    case STATION_IDLE:

    // In this state, the station is set to dispense a PCB
    case STATION_BUSY:

    // In this state, the station is getting reconfigured
    case STATION_MAINTENANCE:
    
    // In this state, the station wifi connection is suffering from an error. Try to publish said error
    case STATION_FAULT:
      ws.loop();          // Send and receive using wifi
      loop_dispensing();  // Allow dispensing to occur
      signal_stored.double_value[SIGNAL_DISTANCE_1] = read_ultrasonic_sensor(trigPin, echoPin);

  }

  ledOn(signal_stored.int_value[SIGNAL_STATION_STATE]); // Update LED state of ESP regularly for visual feedback

  //delay(1);
}