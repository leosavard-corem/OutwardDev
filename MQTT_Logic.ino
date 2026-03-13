// ============================================================================
//  MQTT_Logic.ino — Callback, single-publish state function
// ============================================================================

// ── MQTT receive callback ──────────────────────────────────────────────────────
// Hard rules for this function:
//   1. No NVS writes          — use dirty flags only.
//   2. No heap allocations    — Direction is an enum (integer), JsonDocument is
//                               on the stack (StaticJsonDocument), no Arduino
//                               String objects anywhere in this file.
//   3. No client.publish()    — set forcePublish and let loop() handle it.
//                               Calling publish() inside the receive callback
//                               can corrupt the shared read/write buffer that
//                               PubSubClient uses for both directions.

void callback(char* topic, byte* payload, unsigned int length) {
  Serial.printf("\n📥 [%s] ", topic);
  for (unsigned int i = 0; i < length; i++) Serial.print((char)payload[i]);
  Serial.println();

  if (strcmp(topic, commandTopic) != 0) return;

  StaticJsonDocument<512> doc;
  if (deserializeJson(doc, payload, length)) {
    Serial.println("⚠️  JSON parse error — message ignored.");
    return;
  }

  // ── Speed ──────────────────────────────────────────────────────────────────
  if (doc.containsKey("speed")) {
    targetLogicalSpeed = doc["speed"].as<int>();
    if (currentDir != DIR_STOP) { 
      currentSpeed = targetLogicalSpeed;
      ledcWrite(enable1Pin, currentSpeed);
    }
    dirtyFlags |= FLAG_SPEED;
  }

  // ── Deadzone limits ────────────────────────────────────────────────────────
  if (doc.containsKey("min_pwm")) {
    minPWM = doc["min_pwm"].as<int>();
    dirtyFlags |= FLAG_MIN_PWM;
  }
  if (doc.containsKey("max_pwm")) {
    maxPWM = doc["max_pwm"].as<int>();
    dirtyFlags |= FLAG_MAX_PWM;
  }

  // ── Direction ──────────────────────────────────────────────────────────────
  if (doc.containsKey("direction")) {
    Direction newDir = strToDirection(doc["direction"].as<const char*>());
    if (newDir != currentDir) { 
      targetDir = newDir;
      bool fromRunning = (currentDir == DIR_FORWARD || currentDir == DIR_REVERSE);
      bool toRunning   = (newDir     == DIR_FORWARD || newDir     == DIR_REVERSE);
      bool isReversal  = rampEnabled && fromRunning && toRunning;

      if (isReversal) {
        directionChangePending = true;
      } else {
        if (newDir == DIR_STOP) {
          currentSpeed = 0;
          ledcWrite(enable1Pin, 0);
        }
        applyDirectionPins(newDir); 
        currentDir = newDir;
        dirtyFlags |= FLAG_DIR; // <-- Moved inside the else block
      }
    }
  }

  // ── Ramp configuration ─────────────────────────────────────────────────────
  if (doc.containsKey("ramp_enabled")) {
    rampEnabled = doc["ramp_enabled"].as<bool>();
    dirtyFlags |= FLAG_RAMP_EN;
  }
  if (doc.containsKey("ramp_delay")) {
    rampDelayMs = doc["ramp_delay"].as<int>();
    dirtyFlags |= FLAG_RAMP_DELAY;
  }

  // ── Heartbeat ──────────────────────────────────────────────────────────────
  if (doc.containsKey("heartbeat_ms")) {
    unsigned long newHB = doc["heartbeat_ms"].as<unsigned long>();
    if (newHB >= 50) {
      heartbeatInterval = newHB;
      Serial.printf("💓 Heartbeat → %lu ms\n", heartbeatInterval);
      dirtyFlags |= FLAG_HEARTBEAT;
    }
  }
}

/*
bool toPublish = false;

void callback(char* topic, byte* payload, unsigned int length) {

  Serial.printf("\n📥 [%s] ", topic);
  for (unsigned int i = 0; i < length; i++) Serial.print((char)payload[i]);
  Serial.println();

  // strcmp is allocation-free; avoids the String(topic) == ... pattern which
  // would heap-allocate a temporary String object on every message.
  if (strcmp(topic, commandTopic) != 0) return;

  toPublish = false;
  StaticJsonDocument<512> doc;
  if (deserializeJson(doc, payload, length)) {
    Serial.println("⚠️  JSON parse error — message ignored.");
    return;
  }

  // ── Speed ──────────────────────────────────────────────────────────────────
  if (doc.containsKey("speed")) {
    targetLogicalSpeed = doc["speed"].as<int>();

    // Speed changes apply instantly everywhere except when stopped.
    // The ramp is exclusively for forward↔reverse direction reversals.
    if (currentDir != DIR_STOP) {  // single integer comparison — no strcmp
      currentSpeed = targetLogicalSpeed;
      ledcWrite(enable1Pin, currentSpeed);
    }
    toPublish = true;
  }

  // ── Deadzone limits ────────────────────────────────────────────────────────
  if (doc.containsKey("min_pwm")) {
    minPWM          = doc["min_pwm"].as<int>();
  }
  if (doc.containsKey("max_pwm")) {
    maxPWM          = doc["max_pwm"].as<int>();
  }

  // ── Direction ──────────────────────────────────────────────────────────────
  if (doc.containsKey("direction")) {
    // strToDirection() is the only point in the entire codebase where a
    // direction string is parsed.  After this, every comparison is an integer
    // equality check on the enum value.
    Direction newDir = strToDirection(doc["direction"].as<const char*>());

    if (newDir != currentDir) {  // integer comparison — single CPU instruction
      targetDir = newDir;

      // Ramp only fires for a live forward↔reverse swap.  Everything else
      // (stop→forward, stop→reverse, anything→stop) is instantaneous.
      // The two conditions below are integer range checks, not string walks.
      bool fromRunning = (currentDir == DIR_FORWARD || currentDir == DIR_REVERSE);
      bool toRunning   = (newDir     == DIR_FORWARD || newDir     == DIR_REVERSE);
      bool isReversal  = rampEnabled && fromRunning && toRunning;

      if (isReversal) {
        // handleRamp() will execute the ramp-down → relay flip → ramp-up sequence.
        // Mark direction dirty now so NVS is updated once the reversal completes.
        directionChangePending = true;
      } else {
        if (newDir == DIR_STOP) {
          // Hard stop: zero PWM immediately, both speed trackers cleared
          currentSpeed = 0;
          ledcWrite(enable1Pin, 0);
        }
        applyDirectionPins(newDir);  // enum value — switch-case in MotorBehaviours
        currentDir       = newDir;
      }
      toPublish = true;
    }
  }

  // ── Ramp configuration ─────────────────────────────────────────────────────
  if (doc.containsKey("ramp_enabled")) {
    rampEnabled   = doc["ramp_enabled"].as<bool>();
    toPublish  = true;
  }
  if (doc.containsKey("ramp_delay")) {
    rampDelayMs        = doc["ramp_delay"].as<int>();
    toPublish       = true;
  }

  // ── Heartbeat ──────────────────────────────────────────────────────────────
  if (doc.containsKey("heartbeat_ms")) {
    unsigned long newHB = doc["heartbeat_ms"].as<unsigned long>();
    if (newHB >= 50) {
      heartbeatInterval  = newHB;
      Serial.printf("💓 Heartbeat → %lu ms\n", heartbeatInterval);
    }
  }

  if (toPublish == true) {
    forcePublish = true;
  }
}

*/

// ── State publisher ────────────────────────────────────────────────────────────

void publishState() {
  if (!client.connected()) return;

  unsigned long now = millis();
  bool intervalElapsed = (now - lastPublishTime >= heartbeatInterval);
  bool cooldownElapsed = (now - lastPublishTime >= kMinPublish);

  // Mark periodic telemetry as dirty if the heartbeat interval has elapsed
  if (intervalElapsed) {
    dirtyFlags |= (FLAG_UPTIME | FLAG_RAM | FLAG_RSSI);
  }

  if (!(dirtyFlags || forcePublish) || !cooldownElapsed) return;

  StaticJsonDocument<768> doc;

  if (forcePublish || (dirtyFlags & FLAG_SPEED)) doc["speed"] = targetLogicalSpeed;
  if (forcePublish || (dirtyFlags & FLAG_PWM)) doc["pwm"] = currentSpeed;
  if (forcePublish || (dirtyFlags & FLAG_DIR)) doc["direction"] = directionToStr(currentDir);
  if (forcePublish || (dirtyFlags & FLAG_UPTIME)) doc["uptime"] = now / 1000;
  if (forcePublish || (dirtyFlags & FLAG_RAM)) doc["free_ram"] = ESP.getFreeHeap();
  if (forcePublish || (dirtyFlags & FLAG_RSSI)) doc["rssi"] = WiFi.RSSI();
  if (forcePublish || (dirtyFlags & FLAG_RECONNECTS)) doc["reconnects"] = totalMqttReconnects;
  if (forcePublish || (dirtyFlags & FLAG_FAILED)) doc["failed"] = failedConnections;
  if (forcePublish || (dirtyFlags & FLAG_MIN_PWM)) doc["min_pwm"] = minPWM;
  if (forcePublish || (dirtyFlags & FLAG_MAX_PWM)) doc["max_pwm"] = maxPWM;
  if (forcePublish || (dirtyFlags & FLAG_RAMP_EN)) doc["ramp_enabled"] = rampEnabled;
  if (forcePublish || (dirtyFlags & FLAG_RAMP_DELAY)) doc["ramp_delay"] = rampDelayMs;
  if (forcePublish || (dirtyFlags & FLAG_HEARTBEAT)) doc["heartbeat_ms"] = (int)heartbeatInterval;
  if (forcePublish || (dirtyFlags & FLAG_CONN_FAILS)) doc["conn_fails"] = totalMqttConnFailures;
  if (forcePublish || (dirtyFlags & FLAG_PUB_FAILS)) doc["pub_fails"] = totalPublishFailures;

  if (doc.size() == 0) return;

  char buf[768];
  size_t len = serializeJson(doc, buf, sizeof(buf));
  if (len >= sizeof(buf) - 1) {
    Serial.println("⚠️  State JSON truncated — increase buf[]!");
    return;
  }

if (!client.publish(stateTopic, buf)) {
    totalPublishFailures++;
    dirtyFlags |= FLAG_PUB_FAILS; 
    Serial.println("⚠️  publish() failed — buffer full. Retrying next tick.");
    // REMOVED: client.disconnect(); 
  } else {
    lastPublishTime = now;
    forcePublish    = false;
    dirtyFlags      = 0; // Clear all flags on successful publish
  }
}

/*
void publishState() {
  if (!client.connected()) return;

  unsigned long now = millis();
  bool intervalElapsed = (now - lastPublishTime >= heartbeatInterval);
  bool cooldownElapsed = (now - lastPublishTime >= kMinPublish);

  if (!(intervalElapsed || forcePublish) || !cooldownElapsed) return;

  // Track previous states to calculate delta
  static int l_speed = -1, l_pwm = -1, l_min_pwm = -1, l_max_pwm = -1, l_ramp_delay = -1;
  static int l_reconnects = -1, l_failed = -1, l_conn_fails = -1, l_pub_fails = -1, l_hb = -1;
  static uint32_t l_ram = 0, l_uptime = 0;
  static int32_t l_rssi = 100;
  static bool l_ramp = !rampEnabled;
  static int l_dir = -1; 

  StaticJsonDocument<768> doc;
  uint32_t currentUptime = now / 1000;
  uint32_t currentRam = ESP.getFreeHeap();
  int32_t currentRssi = WiFi.RSSI();

  toPublish = false;
  forcePublish = false;

  // Only append to payload if the value changed or publish is forced
  if (toPublish || targetLogicalSpeed != l_speed) { doc["speed"] = (l_speed = targetLogicalSpeed); }
  if (toPublish || currentSpeed != l_pwm) { doc["pwm"] = (l_pwm = currentSpeed); }
  if (toPublish || (int)currentDir != l_dir) { doc["direction"] = directionToStr(currentDir); l_dir = (int)currentDir; }
  if (toPublish || currentUptime != l_uptime) { doc["uptime"] = (l_uptime = currentUptime); }
  if (toPublish || currentRam != l_ram) { doc["free_ram"] = (l_ram = currentRam); }
  if (toPublish || currentRssi != l_rssi) { doc["rssi"] = (l_rssi = currentRssi); }
  if (toPublish || totalMqttReconnects != l_reconnects) { doc["reconnects"] = (l_reconnects = totalMqttReconnects); }
  if (toPublish || failedConnections != l_failed) { doc["failed"] = (l_failed = failedConnections); }
  if (toPublish || minPWM != l_min_pwm) { doc["min_pwm"] = (l_min_pwm = minPWM); }
  if (toPublish || maxPWM != l_max_pwm) { doc["max_pwm"] = (l_max_pwm = maxPWM); }
  if (toPublish || rampEnabled != l_ramp) { doc["ramp_enabled"] = (l_ramp = rampEnabled); }
  if (toPublish || rampDelayMs != l_ramp_delay) { doc["ramp_delay"] = (l_ramp_delay = rampDelayMs); }
  if (toPublish || (int)heartbeatInterval != l_hb) { doc["heartbeat_ms"] = (l_hb = heartbeatInterval); }
  if (toPublish || totalMqttConnFailures != l_conn_fails) { doc["conn_fails"] = (l_conn_fails = totalMqttConnFailures); }
  if (toPublish || totalPublishFailures != l_pub_fails) { doc["pub_fails"] = (l_pub_fails = totalPublishFailures); }

  lastPublishTime = now;
  forcePublish    = toPublish;

  // Abort if no fields changed
  if (doc.size() == 0){return;}

  char buf[768];
  size_t len = serializeJson(doc, buf, sizeof(buf));
  if (len >= sizeof(buf) - 1) {
    Serial.println("⚠️  State JSON truncated — increase buf[]!");
    return;
  }

  if (!client.publish(stateTopic, buf)) {
    // Note: totalPublishFailures will be caught on the next delta loop
    totalPublishFailures++;
    Serial.println("⚠️  publish() failed — buffer full or disconnected.");
    client.disconnect(); // Kill the stale socket immediately
  }
}
*/

/*
// Publishes ONE JSON payload to ONE topic per heartbeat (or on forcePublish).
// Merging telemetry and diagnostics eliminates the second publish() call that
// previously kept the TX buffer near its 512-byte limit.
//
// directionToStr() is called here — the single point where the enum is
// converted back to a string for JSON serialisation.
void publishState() {
  if (!client.connected()) return;

  unsigned long now = millis();
  bool intervalElapsed = (now - lastPublishTime >= heartbeatInterval);
  bool cooldownElapsed = (now - lastPublishTime >= kMinPublish);

  if (!(intervalElapsed || forcePublish) || !cooldownElapsed) return;

  lastPublishTime = now;
  forcePublish    = false;

  // StaticJsonDocument lives on the stack — no heap allocation.
  StaticJsonDocument<768> doc;
  doc["speed"]      = targetLogicalSpeed;       // logical 0-255 (matches slider)
  doc["pwm"]        = currentSpeed;             // live PWM output (lags during ramp)
  doc["direction"]  = directionToStr(currentDir); // enum → string literal, no alloc
  doc["uptime"]     = now / 1000;               // seconds since boot
  doc["free_ram"]   = ESP.getFreeHeap();
  doc["rssi"]       = WiFi.RSSI();              // dBm
  doc["reconnects"] = totalMqttReconnects;
  doc["failed"]     = failedConnections;
  doc["min_pwm"]       = minPWM;
  doc["max_pwm"]       = maxPWM;
  doc["ramp_enabled"]  = rampEnabled;
  doc["ramp_delay"]    = rampDelayMs;
  doc["heartbeat_ms"]  = (int)heartbeatInterval;
  doc["conn_fails"] = totalMqttConnFailures; // Cumulative failed attempts
  doc["pub_fails"]  = totalPublishFailures;  // Cumulative failed publishes

  char buf[768];
  size_t len = serializeJson(doc, buf, sizeof(buf));
  if (len >= sizeof(buf) - 1) {
    Serial.println("⚠️  State JSON truncated — increase buf[]!");
    return;
  }

  if (!client.publish(stateTopic, buf)) {
    totalPublishFailures++;
    Serial.println("⚠️  publish() failed — buffer full or disconnected.");
    client.disconnect(); //  Kill the stale socket immediately
  }
}
*/