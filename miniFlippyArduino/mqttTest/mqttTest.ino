#include <WiFi.h>
#include <PubSubClient.h>

// ---------- WiFi ----------
const char* ssid = "MIT";
const char* password = "y5RPhhDj#w";

// ---------- MQTT ----------
// Replace with your computer's IP address running Mosquitto
const char* mqtt_server = "10.31.140.158";
WiFiClient wifiClient;
PubSubClient client(wifiClient);

unsigned long lastMsg = 0;

// ---------- MQTT callback ----------
void callback(char* topic, byte* message, unsigned int length) {
  Serial.print("Message arrived on topic: ");
  Serial.println(topic);

  Serial.print("Message: ");
  String msg;
  for (int i = 0; i < length; i++) {
    msg += (char)message[i];
  }
  Serial.println(msg);

  // Publish back to another topic
  client.publish("test/out", ("Arduino received: " + msg).c_str());

  digitalWrite(LED_BUILTIN, HIGH);  // turn the LED on (HIGH is the voltage level)
  delay(500);                      // wait for a second
  digitalWrite(LED_BUILTIN, LOW);   // turn the LED off by making the voltage LOW
  delay(1000);
}

// ---------- Reconnect to MQTT ----------
void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection... ");
    if (client.connect("giga_r1_client", "emenezes", "flippy")) {
      Serial.println("connected");

      // Subscribe
      client.subscribe("test/in");

    } else {
      Serial.print("failed, rc=");
      Serial.println(client.state());
      Serial.println("Trying again in 2 seconds...");
      delay(2000);
    }
  }
}



void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED_BUILTIN, OUTPUT);

  // WiFi connect
  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, password);
  

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected.");
  Serial.println(WiFi.localIP());

  IPAddress testIP;
  if (!WiFi.hostByName(mqtt_server, testIP)) {
      Serial.println("DNS lookup failed!");
  }
  Serial.print("Broker resolved to: ");
  Serial.println(testIP);

  // WiFiClient test;
  // Serial.print("Connecting test TCP socket... ");
  // if (test.connect(testIP, 1883)) {
  //     Serial.println("TCP OK");
  // } else {
  //     Serial.println("TCP FAILED");
  // }

  // MQTT setup
  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);
}

void loop() {
  // Maintain MQTT connection
  if (!client.connected()) {
    reconnect();
  }
  client.loop();
}
