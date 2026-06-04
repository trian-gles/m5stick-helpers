#include <WiFi.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>

///// WIFI
// Replace with your network credentials
const char* ssid     = "TP-Link_B454";
const char* password = "26527062";

IPAddress subnet(255, 255, 255, 0);
IPAddress gateway(192,168,0,1);

WiFiUDP Udp;                                // A UDP instance to let us send and receive packets over UDP
const IPAddress localIP(192,168,0,123);  // 192.168.0.100
const IPAddress outIP(192,168,0,255);
const unsigned int outPort = 8888;          // remote port to receive OSC
const unsigned int localPort = 8888; 

void wifiSetup(){
  if (!WiFi.config(localIP, gateway, subnet)) 
  {
    Serial.println("Configuration Failed!");
    M5.Display.print("Configuration Failed!");
  }

  WiFi.begin(ssid, password);

  Serial.print("Connecting to WiFi...");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Udp.begin(localPort);
  M5.Display.println("Connected!");
}