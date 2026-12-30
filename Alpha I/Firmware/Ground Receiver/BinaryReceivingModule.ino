#include <SoftwareSerial.h>
#include <string.h>

SoftwareSerial e32(3, 2);

//telemetry packet
struct Packet {
  float roll;
  float pitch;
  float acc;
  float altitude;
  float lat;
  float lng;
};

Packet data;

void setup() {
  Serial.begin(115200);
  e32.begin(9600);
}

void loop() {
  //check bytes
  if (e32.available() >= (int)(sizeof(Packet) + 2)) {
    //check header
    if (e32.read() == 0xAA && e32.read() == 0x55) {
      //read binary data
      e32.readBytes((byte*)&data, sizeof(Packet));

      Serial.print(data.roll * 180.0 / PI, 0);
      Serial.print(",");
      Serial.print(data.pitch * 180.0 / PI, 0);
      Serial.print(",");
      Serial.print(data.acc, 0);
      Serial.print(",");
      Serial.print(data.altitude, 0);
      Serial.print(",");
      Serial.print(data.lat, 6);
      Serial.print(",");
      Serial.println(data.lng, 6);
    }
  }
}
