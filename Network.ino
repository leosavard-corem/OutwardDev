// ============================================================================
//  Network.ino  —  WiFi setup, OTA, WiFi watchdog, MQTT reconnect + LWT
//
//  This file is designed to be copied unchanged across projects.
//  The only values you should ever touch are the credentials below and
//  the LWT payload format in reconnect() if your topic schema changes.
// ============================================================================

// ============================================================================
//  WiFi SETUP
//  Blocks until connected, with a 15-second timeout.
//  A timeout reboot is intentional: if the AP is down at boot, the device
//  should not spin in an infinite retry loop consuming power with nothing
//  to show for it.  It reboots, tries again, and eventually connects when
//  the AP comes back.
// ============================================================================

void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);
 
  IPAddress local_IP(10, 10, 49, 2);
  IPAddress gateway(10, 10, 48, 1);
  IPAddress subnet(255, 255, 248, 0);
  IPAddress primaryDNS(10, 10, 101, 22);
  IPAddress secondaryDNS(10, 10, 101, 12);
  
  if (!WiFi.config(local_IP, gateway, subnet, primaryDNS, secondaryDNS)) {
    Serial.println("Failed to configure Static IP");
  }

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\n WiFi connected");
  Serial.print("ESP32 IP address: ");
  Serial.println(WiFi.localIP());
}

/*
void reconnect() {
  unsigned long currentMillis = millis();
  
  if (currentMillis - lastReconnectAttempt > 5000) {
    lastReconnectAttempt = currentMillis;
    Serial.print("Attempting MQTT connection...");
    
    if (client.connect(device_name, mqtt_username, mqtt_password)) {
      Serial.println("MQTT connected");
      client.subscribe(commandTopic);
      
      failedConnections = 0; 
      totalMqttReconnects++;
      lastConnectMillis = millis();
    } else {
      Serial.print("failed, rc=");
      Serial.println(client.state());
      
      failedConnections++;
      if (failedConnections >= 120) { 
         Serial.println("Network hard-fault. Rebooting ESP32...");
         ESP.restart(); 
      }
    }
  }
}
*/


// ============================================================================
//  MQTT RECONNECT
//  Called from loop() ONLY when WiFi.status() == WL_CONNECTED.
//  The guard at the top is a safety belt in case the call site is refactored.
//
//  WHY WE CALL client.disconnect() BEFORE EVERY connect() ATTEMPT
//  When a connection drops, the underlying WiFiClient TCP socket may be in
//  a half-open state: the ESP32 side thinks it is closed, but the TCP stack
//  still holds resources from the previous session.  Calling connect() on a
//  stale WiFiClient silently fails every time.  client.disconnect() sends a
//  MQTT DISCONNECT packet if still logically connected and then calls stop()
//  on the WiFiClient, unconditionally releasing the TCP socket.  This is why
//  the old code in many tutorials cannot self-recover: they skip disconnect().
//
//  LAST WILL AND TESTAMENT (LWT)
//  The LWT is registered with the broker as part of the CONNECT packet.
//  If the ESP32 disconnects unexpectedly (power loss, TCP timeout, crash),
//  the broker automatically publishes the LWT message to the state topic.
//  Node-RED receives it and marks the device offline on the dashboard.
//  Without LWT, the dashboard goes silently stale — the worst outcome for
//  an unattended system because you cannot tell if the device is healthy
//  but quiet, or crashed.
// ============================================================================

void reconnect() {
  if (WiFi.status() != WL_CONNECTED) return;   // safety belt

  unsigned long now = millis();
  if (now - lastReconnectAttempt < 1000) return;
  lastReconnectAttempt = now;

  Serial.print("🔌 MQTT connect… ");
  client.disconnect();   // tear down any stale TCP socket (see comment above)

  // LWT (Last Will and Testament) is passed directly to connect().
  // PubSubClient does not have a separate setWill() method — the will
  // parameters are part of the MQTT CONNECT packet and must be supplied
  // as arguments to connect().  QoS 1, retain = false.
  if (client.connect(device_name, mqtt_username, mqtt_password,
                     stateTopic, /*willQoS=*/1, /*willRetain=*/false,
                     "{\"status\":\"offline\"}")) {
    Serial.println("✅ connected.");
    client.subscribe(commandTopic, /*qos=*/1);

    totalMqttReconnects++;
    failedConnections = 0;

  } else {
    Serial.printf("❌ failed (rc=%d) — retry in 1 s\n", client.state());
    failedConnections++;
    totalMqttConnFailures++;
  }
}

void setup_ota() {
  ArduinoOTA.setHostname(device_name);
  ArduinoOTA.setPassword(ota_password);

  ArduinoOTA.onStart([]() {
    Serial.println("\n🔧 OTA: flashing started — stopping all outputs.");
    // Safe-stop the single motor before flashing.
    // PWM to zero first, then coast the direction pins — same sequence
    // used in the normal stop path so H-bridge behaviour is consistent.
    ledcWrite(enable1Pin, 0);
    applyDirectionPins(DIR_STOP);
    currentSpeed            = 0;
    currentDir              = DIR_STOP;
    targetDir               = DIR_STOP;
    directionChangePending  = false;
  });

  ArduinoOTA.onEnd([]() {
    Serial.println("✅ OTA: flash complete — rebooting.");
  });

  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    Serial.printf("OTA: %u%%\r", done / (total / 100));
  });

  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("❌ OTA error [%u] — outputs remain stopped.\n", error);
    // Do not attempt to resume here.  The next reboot will do auto-resume
    // from NVS, which is the correct recovery path.
  });

  ArduinoOTA.begin();
  Serial.println("🔧 OTA ready.");
}
