#include <M5Unified.h>
#include "fusion.h"
#include "OSC.h"


void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);

  auto cfg = M5.config();
  M5.begin(cfg);
  IMUSetup();
  wifiSetup();
}

int32_t currTime = 0;


void updateCallback() {
  //M5.Lcd.fillScreen(BLACK);
  //M5.Lcd.setCursor(0, 0);
  //M5.Display.printf("EULER : %f %f %f \n", euler[0], euler[1], euler[2]);
  int32_t sec = millis() / 1000;
  if (sec - currTime > 0.05)
    SendRotation();
  currTime = sec;
  //delay(20);
}

void SendRotation(){
  OSCMessage msg("/rotation");
  msg.add(euler[0]);
  msg.add(euler[2]);
  msg.add(euler[3]);
  Udp.beginPacket(outIP, outPort);
  msg.send(Udp);
  Udp.endPacket();
}

void loop() {
  M5.update();
  IMULoop(updateCallback);

}
