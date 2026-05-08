
#include <WiFi.h>
#include <PubSubClient.h>
#include <Servo.h>

// ---------- WiFi ----------
const char* ssid = "MIT";
const char* password = "y5RPhhDj#w";

// ---------- MQTT ----------
// Replace with your computer's IP address running Mosquitto
const char* mqtt_server = "10.31.140.158";
WiFiClient wifiClient;
PubSubClient client(wifiClient);

unsigned long lastMsg = 0;

// Thruster Pin Setup
byte T1 = 4;
Servo servo1;
int pwm1 = 1500;

byte T2 = 5;
Servo servo2;
int pwm2 = 1500;

byte T3 = 6;
Servo servo3;
int pwm3 = 1500;

byte T4 = 7;
Servo servo4;
int pwm4 = 1500;

int stop_pwm = 1500;
int max_pwm = 1700; //bounds
int min_pwm = 1300; //bounds
int pwm_input = 1500;

int FAILSAFE_TIMEOUT = 500; \
int lastCommandTime; 



void setup() {

  Serial.begin(115200);
  delay(1000);
  
  // WiFi connect
  Serial.println("Connecting to WiFi...");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected.");
  Serial.print("Local IP: ");
  Serial.println(WiFi.localIP());

  client.setServer(mqtt_server, 1883);
  client.setCallback(mqttCallback);

  servo1.attach(T1);
  servo2.attach(T2);
  servo3.attach(T3);
  servo4.attach(T4);
  setThrusters(stop_pwm, stop_pwm, stop_pwm, stop_pwm);
  Serial.println("Starting Up ESCs");
  delay(7000);
  
  lastCommandTime = millis();
  

}

void loop() {
  // Maintain MQTT connection
  if (!client.connected()) {
    reconnect();
  }
  client.loop();

  if (millis() - lastCommandTime > FAILSAFE_TIMEOUT) {
    setThrusters(stop_pwm, stop_pwm, stop_pwm, stop_pwm);
  }

}


void setThrusters(int t1, int t2, int t3, int t4) {
  servo1.writeMicroseconds(t1);
  servo2.writeMicroseconds(t2);
  servo3.writeMicroseconds(t3);
  Serial.print("Setting T4: ");
  Serial.println(t4);
  servo4.writeMicroseconds(t4);
}

void mqttCallback(char* topic, byte* message, unsigned int length) {

  Serial.print("Message: ");

  String msg;
  for (int i = 0; i < length; i++) {
    msg += (char)message[i];
  }

  float thrusterValues[4] = {0};
  int start = 0;
  int idx = 0;
  msg += ','; // Add trailing comma to simplify parsing
  for (int i = 0; i < length+1; i++) {
    if (msg[i] == ',' && idx < 4) {
      String valStr = msg.substring(start, i);
      Serial.print(valStr);
      Serial.print(" ");
      thrusterValues[idx] = valStr.toFloat();
      idx++;
      start = i + 1;
    }
  }
  Serial.println();

  lastCommandTime = millis();
  setThrusters(int(thrusterValues[0]), int(thrusterValues[1]), int(thrusterValues[2]), int(thrusterValues[3]));

}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection... ");
    if (client.connect("arduino_client", "emenezes", "flippy")) { // Don't think I need the username and password, but it's here just in case
      Serial.println("connected");
      client.subscribe("thrusters");
    } 

    else {
      Serial.print("failed, rc=");
      Serial.println(client.state());
      Serial.println("Trying again in 2 seconds...");
      delay(2000);
    }
  }
}
