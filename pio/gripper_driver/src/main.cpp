#include <WiFi.h>
#include <stdio.h>

namespace {

constexpr char kSsid[] = "matrix_table_mikrotik";
constexpr char kPassword[] = "matrix_table2";
constexpr uint16_t kServerPort = 9001;
const IPAddress kLocalIp(172, 20, 100, 167);
const IPAddress kGateway(172, 20, 0, 1);
const IPAddress kSubnet(255, 254, 0, 0);
const IPAddress kDns(172, 20, 0, 1);
constexpr uint8_t kOutputPins[] = {2, 11, 8, 0, 6, 4};
constexpr size_t kOutputPinCount = sizeof(kOutputPins) / sizeof(kOutputPins[0]);
constexpr size_t kCommandBufferSize = 32;

WiFiServer server(kServerPort);
WiFiClient activeClient;
bool serverStarted = false;
char commandBuffer[kCommandBufferSize];
size_t commandLength = 0;
bool commandTooLong = false;

bool isOutputPin(unsigned int pin) {
  for (size_t i = 0; i < kOutputPinCount; ++i) {
    if (kOutputPins[i] == pin) {
      return true;
    }
  }
  return false;
}

void handleCommand(char* command) {
  unsigned int pin = 0;
  unsigned int state = 0;
  char trailingCharacter = '\0';

  if (sscanf(command, "SET %u %u %c", &pin, &state, &trailingCharacter) != 2) {
    activeClient.println("ERR expected: SET <pin> <0|1>");
    return;
  }

  if (state > 1) {
    activeClient.println("ERR state must be 0 or 1");
    return;
  }

  if (!isOutputPin(pin)) {
    activeClient.println("ERR pin is not controllable");
    return;
  }

  digitalWrite(pin, state == 1 ? HIGH : LOW);
  activeClient.printf("OK pin=%u state=%u\n", pin, state);
  Serial.printf("Set GPIO %u to %u\n", pin, state);
}

void resetCommand() {
  commandLength = 0;
  commandTooLong = false;
}

void handleClientInput() {
  while (activeClient.connected() && activeClient.available() > 0) {
    const char character = static_cast<char>(activeClient.read());

    if (character == '\r') {
      continue;
    }

    if (character == '\n') {
      if (commandTooLong) {
        activeClient.println("ERR command too long");
      } else {
        commandBuffer[commandLength] = '\0';
        handleCommand(commandBuffer);
      }
      resetCommand();
      continue;
    }

    if (!commandTooLong) {
      if (commandLength < kCommandBufferSize - 1) {
        commandBuffer[commandLength++] = character;
      } else {
        commandTooLong = true;
      }
    }
  }

  if (!activeClient.connected()) {
    activeClient.stop();
    resetCommand();
  }
}

void startServer() {
  server.begin();
  serverStarted = true;
  Serial.print("TCP server listening at ");
  Serial.print(WiFi.localIP());
  Serial.print(':');
  Serial.println(kServerPort);
  Serial.println("Send one command per line, for example: SET 2 1");
}

}  // namespace

void setup() {
  Serial.begin(115200);

  for (size_t i = 0; i < kOutputPinCount; ++i) {
    pinMode(kOutputPins[i], OUTPUT);
    digitalWrite(kOutputPins[i], LOW);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  if (!WiFi.config(kLocalIp, kGateway, kSubnet, kDns)) {
    Serial.println("Failed to configure static Wi-Fi address");
    while (true) {
      delay(1000);
    }
  }
  WiFi.begin(kSsid, kPassword);

  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  startServer();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    if (activeClient) {
      activeClient.stop();
      resetCommand();
    }
    if (serverStarted) {
      server.stop();
      serverStarted = false;
    }
    delay(100);
    return;
  }

  if (!serverStarted) {
    startServer();
  }

  if (!activeClient || !activeClient.connected()) {
    activeClient.stop();
    resetCommand();
    activeClient = server.accept();
    if (activeClient) {
      activeClient.setNoDelay(true);
      Serial.print("TCP client connected: ");
      Serial.println(activeClient.remoteIP());
    }
  }

  if (activeClient) {
    handleClientInput();
  }

  delay(1);
}
