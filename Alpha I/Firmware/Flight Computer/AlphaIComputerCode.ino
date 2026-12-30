#include <Wire.h>
#include <Adafruit_ICM20948.h>
#include <Adafruit_MPL3115A2.h>
#include <SoftwareSerial.h>
#include <TinyGPS++.h>

//sensors
Adafruit_ICM20948 icm;
Adafruit_MPL3115A2 baro;

TinyGPSPlus gps;
SoftwareSerial ss(5, 6);

//telemetry packet
struct Packet {
  float roll;
  float pitch;
  float altitude;
  float accV;
  float lat;
  float lon;
};

Packet data;

//attitude estimates
float roll = 0;
float pitch = 0;

float outRoll = 0;
float outPitch = 0;


unsigned long tIMU = 0;
unsigned long tGPS = 0;
unsigned long tOUT = 0;
unsigned long lastMicros = 0;

//filter weight
float alpha = 0.85;

void setup() {
  Serial.begin(230400);
  Wire.begin();
  Wire.setClock(400000);

  if (!icm.begin_I2C()) {
    while (1);
  }

  if (!baro.begin()) {
    while (1);
  }

  baro.setSeaPressure(1013.25);

  ss.begin(9600);

  lastMicros = micros();
}

void loop() {
  unsigned long now = millis();

  //imu and altitude 10 Hz
  if (now - tIMU >= 100) {
    tIMU = now;

    sensors_event_t accel, gyro, temp, mag;
    icm.getEvent(&accel, &gyro, &temp, &mag);

    float ax = accel.acceleration.x;
    float ay = accel.acceleration.y;
    float az = accel.acceleration.z;

    float gx = gyro.gyro.x;
    float gy = gyro.gyro.y;

    //time step
    unsigned long nowMic = micros();
    float dt = (nowMic - lastMicros) * 1e-6;
    lastMicros = nowMic;

    if (dt > 0.05) dt = 0.05;

    //acceleration magnitude
    float norm = sqrt(ax*ax + ay*ay + az*az);
    if (norm == 0) norm = 1;

    //accelerometer angles
    float rollAcc  = atan2(ay, az);
    float pitchAcc = atan2(-ax, sqrt(ay*ay + az*az));

    //gyroscope integration
    roll  += gx * dt;
    pitch += gy * dt;

    //complementary filter
    roll  = alpha * roll  + (1 - alpha) * rollAcc;
    pitch = alpha * pitch + (1 - alpha) * pitchAcc;

    outRoll = roll;
    outPitch = pitch;

    //acceleration projection
    float gxv = -sin(outRoll);
    float gyv = sin(outPitch) * cos(outRoll);
    float gzv = cos(outPitch) * cos(outRoll);

    data.accV = ax * gxv + ay * gyv + az * gzv;

    //altitude
    data.altitude = baro.getAltitude();
  }

  //read gps
  if (now - tGPS >= 2000) {
    tGPS = now;

    while (ss.available()) {
      gps.encode(ss.read());
    }

    if (gps.location.isValid()) {
      data.lat = gps.location.lat();
      data.lon = gps.location.lng();
    } else {
      data.lat = 0;
      data.lon = 0;
    }
  }

  //binary telemetry
  if (now - tOUT >= 50) {
    tOUT = now;

    data.roll = outRoll;
    data.pitch = outPitch;

    byte header[2] = {0xAA, 0x55};
    Serial.write(header, 2);
    Serial.write((byte*)&data, sizeof(Packet));
  }
}
