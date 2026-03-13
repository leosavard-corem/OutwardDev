// ============================================================================
//  ControleMoteurSplit.ino — Main sketch
//  All globals live here so every .ino file in the sketch can see them.
// ============================================================================

#include <WiFi.h>
#include <WiFiClient.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <Preferences.h>
#include <ArduinoJson.h>

// --- OBJECT INSTANTIATION ---
Preferences preferences;

// ── Credentials ───────────────────────────────────────────────────────────────
const char* ssid          = "R25Ws49L";
const char* password      = "RECF0W4Ft3R&&";
const char* mqtt_server   = "10.10.206.18";
const char* mqtt_username = "Corem";
const char* mqtt_password = "Corem123";
const int   mqtt_port     = 1883;
const char* device_name   = "ESP32_motorDriver";
const char* ota_password  = "Corem123";

WiFiClient   espClient;
PubSubClient client(espClient);

// ── MQTT topics ────────────────────────────────────────────────────────────────
// commands — inbound:  Node-RED → ESP32
// state    — outbound: ESP32 → Node-RED (telemetry + diagnostics merged into
//            one JSON on one topic so only one publish() per heartbeat is
//            needed — keeps the 512-byte TX buffer well within limits)
const char* commandTopic = "leTopicDeLeo/deuxiemeProjet/commands";
const char* stateTopic   = "leTopicDeLeo/deuxiemeProjet/state";

// ── Publish timing ─────────────────────────────────────────────────────────────
unsigned long heartbeatInterval = 500;    // ms — controlled from dashboard
unsigned long lastPublishTime   = 0;
const unsigned long kMinPublish = 50;     // hard TX-buffer cooldown floor (ms)
bool forcePublish               = false;  // set by callback for immediate update

// ── Motor state ────────────────────────────────────────────────────────────────
int  currentSpeed       = 0;   // live PWM value currently on the enable pin
int  targetLogicalSpeed = 0;   // 0-255 user-facing speed (matches dashboard slider)
int  minPWM = 0;
int  maxPWM = 255;

bool rampEnabled           = true;
int  rampDelayMs           = 10;   // ms per PWM step during a reversal
unsigned long lastRampTime = 0;

// ── Direction enum ─────────────────────────────────────────────────────────────
// Using a plain enum (not enum class) so values participate in switch-case
// without scope qualification, allowing the compiler to emit a jump table
// for any switch block with three or more cases.
//
// DIR_STOP = 0 is intentional: any zero-initialised Direction variable is
// in the safe state before setup() runs, and the value can be stored in NVS
// as an int for future use without any conversion.
enum Direction {
  DIR_STOP    = 0,
  DIR_FORWARD = 1,
  DIR_REVERSE = 2
};
enum DirtyFlag : uint32_t {
  FLAG_SPEED      = 1 << 0, FLAG_PWM        = 1 << 1, FLAG_DIR       = 1 << 2,
  FLAG_UPTIME     = 1 << 3, FLAG_RAM        = 1 << 4, FLAG_RSSI      = 1 << 5,
  FLAG_RECONNECTS = 1 << 6, FLAG_FAILED     = 1 << 7, FLAG_MIN_PWM   = 1 << 8,
  FLAG_MAX_PWM    = 1 << 9, FLAG_RAMP_EN    = 1 << 10, FLAG_RAMP_DELAY = 1 << 11,
  FLAG_HEARTBEAT  = 1 << 12, FLAG_CONN_FAILS = 1 << 13, FLAG_PUB_FAILS = 1 << 14
};
uint32_t dirtyFlags = 0; // Set these bits elsewhere when values change

// Direction state: plain enum integers — single-instruction comparisons,
// no heap allocation, compiler can generate jump tables for switch blocks.
Direction currentDir        = DIR_STOP;
Direction targetDir         = DIR_STOP;
bool directionChangePending = false;  // true while a reversal ramp is executing

// ── Motor pins ─────────────────────────────────────────────────────────────────
const int motor1Pin1 = 27;
const int motor1Pin2 = 14;
const int enable1Pin = 26;

// ── PWM channel ────────────────────────────────────────────────────────────────
const int pwmFreq       = 30000;
const int pwmChannel    = 0;
const int pwmResolution = 8;

// ── Diagnostics counters ───────────────────────────────────────────────────────
int totalMqttReconnects = 0;
int failedConnections   = 0;
int totalMqttConnFailures = 0; // Cumulative failed connection attempts
int totalPublishFailures   = 0; // Cumulative failed publishes

// ── Reconnect timestamps ───────────────────────────────────────────────────────
unsigned long lastReconnectAttempt  = 0;
unsigned long lastWifiReconnAttempt = 0;



// ── Direction helpers ──────────────────────────────────────────────────────────
// strToDirection() is called exactly once per incoming MQTT command to convert
// the JSON string to an enum value.  All subsequent comparisons throughout the
// codebase operate on the integer enum — single-instruction equality checks,
// zero heap cost, and eligible for jump-table generation by the compiler.
Direction strToDirection(const char* s) {
  if (!s) return DIR_STOP;
  if (strcmp(s, "forward") == 0) return DIR_FORWARD;
  if (strcmp(s, "reverse") == 0) return DIR_REVERSE;
  return DIR_STOP;  // "stop" or any unrecognised value → safe default
}

// directionToStr() is called exactly once per outbound state publish to
// produce the JSON "direction" string field.  Returns a pointer to a string
// literal (static storage duration) — no allocation, no copy.
const char* directionToStr(Direction d) {
  switch (d) {
    case DIR_FORWARD: return "forward";
    case DIR_REVERSE: return "reverse";
    case DIR_STOP:    // fall-through intentional
    default:          return "stop";
  }
}


// ============================================================================
//  OTA SETUP
//  OTA (Over-the-Air) firmware updates allow you to reflash the device over
//  WiFi without physical access.  Essential for any device that will be
//  deployed in the field.
//
//  Safety: all motors and DAC outputs are stopped before flashing begins.
//  Never assume hardware is in a known state during an OTA update — the
//  flashing process can take several seconds and main loop() is suspended.
// ============================================================================


// ============================================================================
//  WIFI BACKSTOP
//  WiFi.setAutoReconnect(true) in setup_wifi() handles the vast majority
//  of transient drops.  This function is a manual backstop that fires only
//  if the driver has not recovered within 30 seconds.
//
//  Why 30 seconds?  Less than that and you are fighting the driver's own
//  reconnection backoff.  More than that and the device goes unresponsive
//  for too long in a real outage.
// ============================================================================

void wifiReconnect() {
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastWifiReconnAttempt < 30000) return;
  lastWifiReconnAttempt = now;

  Serial.println("📶 WiFi lost — manual reconnect attempt…");
  WiFi.disconnect(true);   // true = also clear the stored AP record
  delay(100);
  WiFi.begin(ssid, password);
}


// ── setup ──────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Bring motor to a safe stopped state before anything else so the motor
  // cannot run during WiFi/MQTT setup, even after a mid-operation reboot.
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(enable1Pin, OUTPUT);
  ledcAttachChannel(enable1Pin, pwmFreq, pwmResolution, pwmChannel);
  ledcWrite(enable1Pin, 0);
  applyDirectionPins(DIR_STOP);  // enum value — no string literal, no strcmp


  // ── Boot reason ──────────────────────────────────────────────────────────
  // Log the reason for this boot.  This is critical diagnostic information:
  // ESP_RST_POWERON   = clean power-on or power-loss recovery (expected)
  // ESP_RST_BROWNOUT  = supply voltage dropped too low — check your power supply
  // ESP_RST_TASK_WDT  = watchdog fired — loop() was blocked too long
  // ESP_RST_PANIC     = firmware crash — check for stack overflow or null pointer
  // ESP_RST_SW        = intentional ESP.restart() call
  esp_reset_reason_t resetReason = esp_reset_reason();
  const char* resetStr = "unknown";
  switch (resetReason) {
    case ESP_RST_POWERON:  resetStr = "power-on";        break;
    case ESP_RST_BROWNOUT: resetStr = "brown-out";       break;
    case ESP_RST_TASK_WDT: resetStr = "watchdog";        break;
    case ESP_RST_PANIC:    resetStr = "panic/crash";     break;
    case ESP_RST_SW:       resetStr = "software reset";  break;
    case ESP_RST_DEEPSLEEP:resetStr = "deep-sleep wake"; break;
    default:               resetStr = "other";           break;
  }
  Serial.printf("🔁 Boot reason: %s\n", resetStr);

  // ── Auto-resume ───────────────────────────────────────────────────────────
  // If the restored direction is non-stop and speed is non-zero, the motor
  // was running when power was lost.  Apply the direction pins and PWM
  // immediately so the system returns to its prior operational state.
  //
  // This runs BEFORE setup_wifi() so the motor resumes as fast as possible —
  // motor control does not depend on network availability.
  //
  // Safety note: if this behaviour is ever undesirable (e.g. the system is
  // installed in a context where unattended auto-start is a hazard), set
  // currentDir = DIR_STOP here unconditionally and remove the auto-resume block.
  if (currentDir != DIR_STOP && targetLogicalSpeed > 0) {
    Serial.printf("▶️  Auto-resume: direction=%s  pwm=%d\n",
                  directionToStr(currentDir), targetLogicalSpeed);
    applyDirectionPins(currentDir);
    currentSpeed = targetLogicalSpeed;
    ledcWrite(enable1Pin, currentSpeed);
  } else {
    // Ensure a clean stopped state — direction pins already set in the
    // hardware initialisation block above.
    currentDir   = DIR_STOP;
    currentSpeed = 0;
  }

  setup_wifi();

  client.setServer(mqtt_server, mqtt_port);
  client.setKeepAlive(20);     // ping broker every 60 s
  client.setSocketTimeout(15);  // TCP read timeout (s) — prevents infinite hangs
  client.setBufferSize(1024);
  client.setCallback(callback);
  setup_ota();
  forcePublish = true; //send an initialization payload to Node-RED

  Serial.println("✅ Setup complete.");
}

// ── loop ───────────────────────────────────────────────────────────────────────
void loop() {
  ArduinoOTA.handle();

  // handleRamp runs every tick regardless of network state so a reversal in
  // progress is never frozen by a reconnect attempt.
  handleRamp();

  // Manual WiFi watchdog — backstop for cases where the auto-reconnect stalls.
  wifiReconnect();

  // Only enter the MQTT path when WiFi is confirmed up. Without this guard,
  // failedConnections increments during WiFi outages and can reach the reboot
  // threshold for the wrong reason.
  if (WiFi.status() == WL_CONNECTED) {
    if (!client.connected()) {
      reconnect();
    } else {
      client.loop();   // processes inbound packets — may invoke callback()
      publishState();  // one outbound publish per heartbeat (or forcePublish)
    }
  }
}