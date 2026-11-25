#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>

#define LED_PIN   8
#define LED_COUNT 1

bool ledState = false;

const char* SSID = "TP-Link_285E";
const char* PASS = "gruppe543";

const char* HOST = "192.168.0.103";  // Computer running the bridge
const uint16_t PORT = 9001;

const char* PUB_PATH = "/capability/publish/topic";
const char* SUB_PATH = "/capability/subscribe/response_topic";

WiFiClient sseClient;
HTTPClient http;
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

// Publish at 5 Hz without catching up after a slow HTTP request.
void publishTask(void*) {
  String url = String("http://") + HOST + ":" + PORT + PUB_PATH;

  const TickType_t publishPeriod = pdMS_TO_TICKS(200);
  TickType_t lastWake = xTaskGetTickCount();

  while (true) {
    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("Publish to " + url);
      http.setTimeout(500);
      // The bridge may not provide a Content-Length header. Closing the
      // connection makes http.getString() finish when the response is done.
      http.setReuse(false);

      if (!http.begin(url)) {
        Serial.println("Publish failed: could not initialize HTTP client");
      } else {
        http.addHeader("Content-Type", "application/json");
        http.addHeader("Connection", "close");

        int code = http.POST("{\"data\":\"Hello from ESP32\"}");
        if (code > 0) {
          http.getString();  // Drain response body
        } else {
          Serial.printf("Publish failed: %d (%s)\n", code,
                        http.errorToString(code).c_str());
        }

        http.end();
      }
    } else {
      Serial.println("Publish failed: WiFi not connected");
    }

    // If the request took longer than one period, discard missed deadlines.
    // Otherwise vTaskDelayUntil() would immediately run several iterations
    // back-to-back to catch up.
    const TickType_t now = xTaskGetTickCount();
    if (now - lastWake >= publishPeriod) {
      lastWake = now;
    }
    vTaskDelayUntil(&lastWake, publishPeriod);
  }
}

void ledToggle(){
    ledState = !ledState;
    strip.setPixelColor(0, ledState ? strip.Color(50, 0, 0) : strip.Color(0, 0, 0));
    strip.show();
}

// Read one SSE event line at a time
void handleSSELine(String& line) {
  if (line.startsWith("data:")) {
    String data = line.substring(5);
    data.trim();

    Serial.print("Received event: ");
    Serial.println(data);
    JsonDocument doc;
    deserializeJson(doc, data);
    if (doc["data"] == "toggle") {
        Serial.println("Toggling LED");
      ledToggle();  // Toggle the LED
    }
  }

  line = "";
}

// Persistent SSE subscription
void subscribeTask(void*) {
  String line;
  line.reserve(256);

  while (true) {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("subscribeTask: WiFi not connected, waiting...");
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (!sseClient.connected()) {
      sseClient.stop();

      if (!sseClient.connect(HOST, PORT)) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
      sseClient.setNoDelay(true);

      sseClient.print(
          String("GET ") + SUB_PATH + " HTTP/1.1\r\n" + "Host: " + HOST + ":" +
          PORT + "\r\n" + "Accept: text/event-stream\r\n" +
          "Cache-Control: no-cache\r\n" + "Connection: keep-alive\r\n\r\n");

      // Read HTTP response headers
      String status = sseClient.readStringUntil('\n');
      Serial.println(status);

      while (sseClient.connected()) {
        String header = sseClient.readStringUntil('\n');
        if (header == "\r" || header.length() == 0) break;
      }

      if (!status.startsWith("HTTP/1.1 200") &&
          !status.startsWith("HTTP/1.0 200")) {
        sseClient.stop();
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
    }

    // Non-blocking stream processing
    while (sseClient.available()) {
      char c = sseClient.read();

      if (c == '\n') {
        handleSSELine(line);  // Empty line separates events
      } else if (c != '\r' && line.length() < 512) {
        line += c;
      }
    }

    if (!sseClient.connected()) {
      sseClient.stop();
      line = "";
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.begin(SSID, PASS);
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
  }
  strip.begin();
  strip.show(); // Initialize all pixels to 'off'

  // Modem sleep saves power but adds variable latency to network traffic.
  WiFi.setSleep(false);

  xTaskCreate(publishTask, "publisher", 6144, nullptr, 1, nullptr);

  // Process incoming SSE data before starting another publish request.
  xTaskCreate(subscribeTask, "subscriber", 6144, nullptr, 2, nullptr);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }