#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

//wifi
constexpr char NETWORK_NAME[] = "Sidereus";
constexpr char WIFI_PASSWORD[] = "Sidereus2026";
static_assert(sizeof(WIFI_PASSWORD)>=9 && sizeof(WIFI_PASSWORD)<=64,"Wi-Fi password must contain 8 to 63 characters");
constexpr uint32_t WEB_INTERVAL_MS = 200;


constexpr bool SERIAL_ONLY = false;

#if defined(ARDUINO_ARCH_ESP32) && !ARDUINO_USB_CDC_ON_BOOT
#warning "For native USB on Sidereus, set USB CDC On Boot to Enabled and upload again"
#endif

//const pins
constexpr int IMU_CS = 10, IMU_MOSI = 11, IMU_SCK = 12, IMU_MISO = 13;
constexpr int SD_CS_PIN = 14;
constexpr int BMP_SDA_PIN = 7, BMP_SCL_PIN = 8;
constexpr int GPS_RX_PIN = 42;
constexpr int BUZZER_PIN = 5;
constexpr int LED_RGB_PIN = 17;
//50 hz servo PWM
constexpr int SERVO_PINS[2]={38,39};
constexpr int CENTER_MIN_US=1350, CENTER_MAX_US=1650;
constexpr int SERVO_DIRECTION[2]={1,1};   //set either value to -1 to reverse that servo
constexpr bool SWAP_AXES=false;
constexpr float US_PER_DEGREE[2]={10.0f,10.0f};
constexpr float TRAVEL_LIMIT_DEG=15.0f;
constexpr float ZERO_TOLERANCE_DEG=5.0f; //maximum deviation from vertical during calibration
constexpr uint32_t SERVO_TIMEOUT_MS=3000;
constexpr uint32_t INITIAL_COLOR = 0x002800;        //green rgb
constexpr uint8_t INITIAL_NOTE = 84;                 //C6
constexpr uint16_t DUTY_BUZZER = 100;
constexpr uint32_t TIMEOUT_AUDIO_MS = 3000;
constexpr uint32_t BAUD_GPS[] = {9600, 38400, 115200};
constexpr uint32_t PRINT_INTERVAL_MS = 250, ZERO_MS = 3000;
constexpr float G0 = 9.80665f, DEGREES_PER_RADIAN = 57.2957795f;

bool imuOk = false, bmpOk = false;
uint8_t imuId = 0, bmpId = 0, bmpAddress = 0;
uint32_t tImu = 0, tBmp = 0, imuStart = 0, bmpStart = 0;
uint32_t nImu = 0, nBmp = 0;
bool zeroImu = false, zeroBmp = false;
float acc[3], gyro[3], filtered[3], reference[3], bias[3], tempImu;
float pressure, tempBmp, p0, filteredPressure;


void readSPI(uint8_t reg, uint8_t *buffer, int n) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_CS, LOW);
  SPI.transfer(reg | 0x80);
  for (int i = 0; i < n; ++i) buffer[i] = SPI.transfer(0);
  digitalWrite(IMU_CS, HIGH);
  SPI.endTransaction();
}

uint8_t imuRegister(uint8_t reg) {
  uint8_t b;
  readSPI(reg, &b, 1);
  return b;
}

void writeSPI(uint8_t reg, uint8_t valueByte) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_CS, LOW);
  SPI.transfer(reg & 0x7F);
  SPI.transfer(valueByte);
  digitalWrite(IMU_CS, HIGH);
  SPI.endTransaction();
}

bool startIMU() {
  writeSPI(0x76, 0);
  imuId = imuRegister(0x75);
  if (imuId != 0x44) return false;
  writeSPI(0x11, 0x01);
  delay(25);
  writeSPI(0x4F, 0x68);                  //gyroscope +/-500 degrees/s at 100 Hz
  writeSPI(0x50, 0x68);                  //accelerometer +/-4 g at 100 Hz
  writeSPI(0x4E, 0x0F);                  //both sensors in low-noise mode
  delay(100);
  return imuRegister(0x4F) == 0x68 && imuRegister(0x50) == 0x68 &&
         (imuRegister(0x4E) & 0x0F) == 0x0F;
}

int16_t readInt16(const uint8_t *b) {
  return int16_t((uint16_t(b[0]) << 8) | b[1]);
}

float magnitude(const float *v) {
  return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

float axisAngle(const float *v, int i) {
  return DEGREES_PER_RADIAN * atan2f(v[i], hypotf(v[(i+1)%3], v[(i+2)%3]));
}

float inc[3] = {};
bool tiltValid = false;
void updateTilt(uint32_t nowMs) {
  tiltValid = imuOk && zeroImu && tImu && nowMs-tImu<=300 &&
      fabsf(magnitude(acc)-1.0f)<=0.12f && magnitude(filtered)>=0.6f;
  if (tiltValid) {
    for (int i=0; i<3; ++i)
      inc[i]=axisAngle(filtered,i)-axisAngle(reference,i);
  }
}

// Only the Arduino loop writes to the pins. The HTTP task queues validated commands.
QueueHandle_t commandQueue = nullptr;
uint32_t rgbColor = INITIAL_COLOR;
bool ledOn = true, toneActive = false, pwmReady = false, audioError = false;
uint8_t midiNote = INITIAL_NOTE;
uint32_t lastAudioKeepalive = 0, lastColorUpdate = 0;

void writeColor() {
  const uint32_t c = ledOn ? rgbColor : 0;
  rgbLedWrite(LED_RGB_PIN,(c>>16)&255,(c>>8)&255,c&255);
  lastColorUpdate = millis();
}

void stopAudio() {
  if (pwmReady && !ledcWrite(BUZZER_PIN,0)) {
    ledcDetach(BUZZER_PIN);
    pwmReady=false;
    audioError=true;
  }
  if (!pwmReady) {
    pinMode(BUZZER_PIN,OUTPUT);
    digitalWrite(BUZZER_PIN,LOW);
  }
  toneActive=false;
}

void playNote() {
  const uint32_t hz = (uint32_t)lroundf(440.0f*powf(2.0f,(int(midiNote)-69)/12.0f));
  bool ok;
  if (!pwmReady) {
    pwmReady=ledcAttachChannel(BUZZER_PIN,hz,10,4);
    ok=pwmReady;
  } else {
    ok=ledcWrite(BUZZER_PIN,0) && ledcChangeFrequency(BUZZER_PIN,hz,10)>0;
  }
  if (!ok || !ledcWrite(BUZZER_PIN,DUTY_BUZZER)) {
    stopAudio();
    audioError=true;
    return;
  }
  audioError=false;
  toneActive=true;
}

//bench gimbal
int centerUs[2]={1500,1500}, requestedUs[2]={1500,1500}, savedUs[2]={1500,1500};
bool servosOn=false, followingTilt=false, pwmFault=false, saveError=false;
uint32_t lastServoContact=0, lastStepMs=0;
void calibrateSensors();

bool validCenter(int us) {
  return us>=CENTER_MIN_US && us<=CENTER_MAX_US;
}

void loadCenters() {
  Preferences mem;
  if (!mem.begin("sidereus",true)) return;
  uint32_t packedCenters=mem.getUInt("centri",0);
  mem.end();
  int a=int(packedCenters>>16), b=int(packedCenters&65535u);
  if (!validCenter(a) || !validCenter(b)) return;
  centerUs[0]=savedUs[0]=requestedUs[0]=a;
  centerUs[1]=savedUs[1]=requestedUs[1]=b;
}

void saveCenters() {
  if (centerUs[0]==savedUs[0] && centerUs[1]==savedUs[1] && !saveError) return;
  Preferences mem;
  saveError=true;
  if (!mem.begin("sidereus",false)) return;
  uint32_t packedCenters=(uint32_t(centerUs[0])<<16) | uint32_t(centerUs[1]);
  bool ok=mem.putUInt("centri",packedCenters)==sizeof(packedCenters) && mem.getUInt("centri",0)==packedCenters;
  mem.end();
  if (ok) {
    savedUs[0]=centerUs[0]; savedUs[1]=centerUs[1];
    saveError=false;
  }
}

void disableServos() {
  for (int i=0;i<2;++i) {
    if (servosOn) { ledcWrite(SERVO_PINS[i],0); ledcDetach(SERVO_PINS[i]); }
    pinMode(SERVO_PINS[i],OUTPUT);
    digitalWrite(SERVO_PINS[i],LOW);
  }
  servosOn=followingTilt=false;
}

bool writeServo(int i,int us) {
  //50 Hz, 20000 us period
  us=constrain(us,1000,2000);
  uint32_t duty=(uint32_t(us)*16384u+10000u)/20000u;
  if (!ledcWrite(SERVO_PINS[i],duty)) {
    pwmFault=true;
    disableServos();
    return false;
  }
  requestedUs[i]=us;
  return true;
}

void enableServos(uint32_t nowMs) {
  if (servosOn) return;
  pwmFault=true;
  if (!ledcAttachChannel(SERVO_PINS[0],50,14,0)) return;
  if (!ledcAttachChannel(SERVO_PINS[1],50,14,1)) {
    ledcDetach(SERVO_PINS[0]);
    disableServos();
    return;
  }
  servosOn=true; followingTilt=false; lastServoContact=nowMs; lastStepMs=nowMs;
  if (!writeServo(0,centerUs[0]) || !writeServo(1,centerUs[1])) return;
  pwmFault=false;
}

float deviationFromVertical(const float *v) {
  return DEGREES_PER_RADIAN*atan2f(fabsf(v[2]),hypotf(v[0],v[1]));
}

bool verticalReferenceValid() {
  return zeroImu && magnitude(reference)>0.8f &&
    deviationFromVertical(reference)<=ZERO_TOLERANCE_DEG;
}

bool canFollow(uint32_t nowMs) {
  return verticalReferenceValid() && tiltValid && tImu && nowMs-tImu<=300;
}

bool readTilt(float *angles) {
  const float *u=reference;
  const float h=hypotf(u[0],u[1]), n=magnitude(u);
  if (h<0.7f) return false;
  float rightward=(u[1]*filtered[0]-u[0]*filtered[1])/h;
  float along=(u[0]*filtered[0]+u[1]*filtered[1])/h;
  float upward=(along*h+u[2]*filtered[2])/n;
  float forward=(filtered[2]*h-u[2]*along)/n;
  if (upward<=0.0f) return false;
  angles[0]=DEGREES_PER_RADIAN*atan2f(-rightward,upward);
  angles[1]=DEGREES_PER_RADIAN*atan2f(-forward,upward);
  return true;
}

void updateServos(uint32_t nowMs) {
  if (!servosOn || nowMs-lastStepMs<20) return;
  lastStepMs=nowMs;
  float angles[2]={0,0};
  if (followingTilt && (!canFollow(nowMs) || !readTilt(angles))) {
    // If a reading becomes invalid, return to center and require manual reactivation of tilt tracking.
    followingTilt=false;
  }
  for (int i=0;i<2;++i) {
    float a=followingTilt ? angles[SWAP_AXES ? 1-i : i] : 0;
    a=fmaxf(-TRAVEL_LIMIT_DEG,fminf(TRAVEL_LIMIT_DEG,a));
    if (fabsf(a)<0.3f) a=0;
    int targetUs=centerUs[i]+lroundf(SERVO_DIRECTION[i]*US_PER_DEGREE[i]*a);
    int delta=targetUs-requestedUs[i];
    if (delta && !writeServo(i,requestedUs[i]+constrain(delta,-6,6))) return;
  }
}

void processCommands(uint32_t nowMs) {
  if (servosOn && nowMs-lastServoContact>=SERVO_TIMEOUT_MS) disableServos();
  if (toneActive && nowMs-lastAudioKeepalive>=TIMEOUT_AUDIO_MS) stopAudio();
  uint32_t c;
  for (int i=0; i<8 && commandQueue && xQueueReceive(commandQueue,&c,0)==pdTRUE; ++i) {
    const char commandType = char(c>>24);
    const uint32_t v = c & 0xFFFFFFu;
    switch (commandType) {
      case 'V':
        if (v==1) enableServos(nowMs);
        else disableServos();
        break;
      case 'H':
        if (servosOn) lastServoContact=nowMs;
        break;
      case 'X': case 'Y':
        if (servosOn && !followingTilt && validCenter(v)) {
          centerUs[commandType=='X'?0:1]=int(v);
          saveError=false;
          lastServoContact=nowMs;
        }
        break;
      case 'M':
        followingTilt=servosOn && v==1 && canFollow(nowMs);
        break;
      case 'S':
        if (servosOn && !followingTilt) saveCenters();
        break;
      case 'C':
        calibrateSensors();
        break;
      case 'L':
        rgbColor=v;
        ledOn=(v!=0);
        writeColor();
        break;
      case 'E':
        ledOn=(v==1);
        if (ledOn && !rgbColor) rgbColor=INITIAL_COLOR;
        writeColor();
        break;
      case 'N':
        midiNote=uint8_t(v);
        if (toneActive) playNote();
        break;
      case 'B':
        if (v==1) { lastAudioKeepalive=nowMs; playNote(); }
        else stopAudio();
        break;
      case 'K':
        if (toneActive) lastAudioKeepalive=nowMs;
        break;
    }
  }
  if (millis()-lastColorUpdate>=1000) writeColor();
}

void updateIMU(uint32_t nowMs) {
  if (imuRegister(0x75) != 0x44 || !(imuRegister(0x2D) & 0x08)) return;
  uint8_t b[14];
  readSPI(0x1D, b, 14);                  //temperature, accelerometer, gyroscope
  for (int j = 0; j < 14; j += 2)
    if (readInt16(b+j) == -32768) return;
  tempImu = 25.0f + readInt16(b) / 132.48f;
  bool stationary = true;
  if (nowMs - tImu > 300 && !zeroImu) nImu = 0;
  for (int i = 0; i < 3; ++i) {
    acc[i] = readInt16(b+2+2*i) / 8192.0f;
    gyro[i] = readInt16(b+8+2*i) / 65.5f;
    if (fabsf(gyro[i]) > 4.0f) stationary = false;
    if (!zeroImu && nImu && fabsf(acc[i]-reference[i]) > 0.025f) stationary = false;
    if (!tImu || nowMs - tImu > 300) filtered[i] = acc[i];
    else filtered[i] += 0.10f * (acc[i]-filtered[i]);
  }
  tImu = nowMs;
  if (zeroImu) return;
  if (!stationary || fabsf(magnitude(acc)-1.0f) > 0.10f) { nImu = 0; return; }
  if (!nImu) imuStart = nowMs;
  ++nImu;
  for (int i = 0; i < 3; ++i) {
    reference[i] += (acc[i]-reference[i]) / nImu;
    bias[i] += (gyro[i]-bias[i]) / nImu;
  }
  if (nowMs-imuStart >= ZERO_MS && nImu >= 100) {
    zeroImu = true;
    memcpy(filtered, reference, sizeof(filtered));
  }
}

//BMP585, Bosch BST-BMP585-DS003 SDO low 0x46, SDO high 0x47.
char bmpError[170] = "";
bool bmpResetAttempted = false, bmpPorSeen = false, waitingForNVM = false;
char bmpTrace[144] = "";
uint8_t bmpReadyCount = 0;
uint32_t lastNvmCheck = 0;
uint8_t busStatus = 0;
size_t bytesReceivedBMP = 0;
bool stopBMP = false;

bool readI2C(uint8_t reg, uint8_t *b, size_t n) {
  bytesReceivedBMP = 0;
  Wire.beginTransmission(bmpAddress);
  Wire.write(reg);
  busStatus = Wire.endTransmission(stopBMP);
  if (busStatus != 0) return false;
  bytesReceivedBMP = Wire.requestFrom(bmpAddress, n);
  if (bytesReceivedBMP != n) return false;
  for (size_t i = 0; i < n; ++i) b[i] = Wire.read();
  return true;
}

bool writeI2C(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(bmpAddress);
  Wire.write(reg);
  Wire.write(v);
  busStatus = Wire.endTransmission();
  return busStatus == 0;
}

bool readBMP(uint8_t reg, uint8_t *b, size_t n) {
  if (readI2C(reg,b,n)) return true;
  snprintf(bmpError,sizeof(bmpError),
           "read failed at reg 0x%02X | Wire=%u | bytes %u/%u",
           reg,busStatus,(unsigned)bytesReceivedBMP,(unsigned)n);
  return false;
}

bool writeBMPConfig(uint8_t reg, uint8_t value) {
  for (int i=0; i<3; ++i) {
    if (writeI2C(reg,value)) { delay(3); return true; }
    delay(5);
  }
  snprintf(bmpError,sizeof(bmpError),
           "write failed at reg 0x%02X <- 0x%02X | Wire=%u",reg,value,busStatus);
  return false;
}

bool waitForBMP(uint8_t reg, uint8_t mask, uint8_t expected, const char *phase) {
  uint8_t observed = 0;
  for (int i=0; i<20; ++i) {
    if (readBMP(reg,&observed,1)) {
      if ((observed & mask) == expected) {
        bmpError[0] = 0;
        Serial.printf("BMP  | %s OK | reg 0x%02X = 0x%02X\n",phase,reg,observed);
        return true;
      }
      snprintf(bmpError,sizeof(bmpError),
               "%s | reg 0x%02X read 0x%02X | expected 0x%02X with mask 0x%02X",
               phase,reg,observed,expected,mask);
    }
    delay(5);
  }
  return false;
}

//bmp configuration
bool configureBMP() {
  uint8_t modeBits;
  if (!readBMP(0x37,&modeBits,1)) return false;
  if (!writeBMPConfig(0x37,modeBits & 0xFC)) return false;
  if (!waitForBMP(0x37,0x03,0x00,"standby")) return false;
  if (!writeBMPConfig(0x37,0xD4)) return false; // standby with deep standby disabled, 20 Hz
  if (!waitForBMP(0x37,0xFF,0xD4,"standby output rate")) return false;
  if (!writeBMPConfig(0x36,0x59)) return false; // 8x pressure and 2x temperature oversampling
  if (!waitForBMP(0x36,0x7F,0x59,"OSR and pressure")) return false;
  if (!writeBMPConfig(0x15,0x01)) return false;
  if (!writeBMPConfig(0x37,0xD5)) return false; // normal mode at 20 Hz
  return waitForBMP(0x37,0x7F,0x55,"normal mode");
}

//bosh check
void logBMPStatus(const char *phase) {
  uint8_t statusBytes[2]={}, singleValue=0;
  bool burstReadOK=readI2C(0x27,statusBytes,2);
  bool singleReadOK=readI2C(0x28,&singleValue,1);
  char v1[8]="--", v2[8]="--", vint[8]="--";
  if (burstReadOK) {
    snprintf(vint,sizeof(vint),"0x%02X",statusBytes[0]);
    snprintf(v1,sizeof(v1),"0x%02X",statusBytes[1]);
  }
  if (singleReadOK) snprintf(v2,sizeof(v2),"0x%02X",singleValue);
  Serial.printf("BMP  | %s | I2C %s | INT=%s STATUS burst=%s single=%s\n",
                phase,stopBMP ? "STOP+START" : "Sr",vint,v1,v2);
  //keep the results available to phones that connect after startup.
  size_t usedLength=strlen(bmpTrace);
  snprintf(bmpTrace+usedLength,sizeof(bmpTrace)-usedLength,"%s%s %s/%s",
           usedLength ? " | " : "",phase,v1,v2);
}

bool checkBmpNVM() {
  //STATUS bit 1 = NVM ready, bit 2 = error. Bit 0 is reserved.
  uint8_t v=0;
  unsigned readyCount=0;
  for (int i=0; i<40; ++i) {
    if (readBMP(0x28,&v,1)) {
      if ((v & 0x0E)==0x02) {
        if (++readyCount>=2) {
          bmpError[0]=0;
          Serial.printf("BMP  | NVM status OK | STATUS=0x%02X\n",v);
          return true;
        }
      } else {
        readyCount=0;
        snprintf(bmpError,sizeof(bmpError),
          "NVM status | STATUS 0x28=0x%02X RDY=%d ERR=%d | %s",
          v,(v>>1)&1,(v>>2)&1,(v&4) ? "NVM error" : "NVM not ready");
      }
    } else readyCount=0;
    delay(5);
  }
  if (readyCount) snprintf(bmpError,sizeof(bmpError),"unstable NVM status, send R to retry");
  return false;
}

bool resetBMP() {
  //reset the barometer
  uint8_t beforeReset;
  if (!readBMP(0x27,&beforeReset,1)) return false;
  bmpResetAttempted=true;
  Serial.println("BMP  | barometer soft reset");
  (void)writeI2C(0x7E,0xB6);
  delay(30);
  if (!waitForBMP(0x01,0xFF,0x51,"ID after reset")) return false;
  bool por=waitForBMP(0x27,0x10,0x10,"POR after reset");
  bmpPorSeen=por;
  logBMPStatus("after reset");
  if (!checkBmpNVM()) {
    uint8_t statusByte;
    waitingForNVM=por && readI2C(0x28,&statusByte,1) && (statusByte & 0x0E)==0;
    lastNvmCheck=millis();
    return false;
  }
  if (!por) {
    snprintf(bmpError,sizeof(bmpError),"reset unconfirmed, POR missing from register 0x27");
    return false;
  }
  return true;
}

bool startBMP() {
  stopBMP = false;
  waitingForNVM=bmpResetAttempted=bmpPorSeen=false;
  bmpReadyCount=0;
  bmpTrace[0]=0;
  bmpError[0] = 0;
  bmpId = 0;
  uint8_t unexpectedAddress = 0;
  for (int attempt=0; attempt<3; ++attempt) {
    for (bmpAddress=0x46; bmpAddress<=0x47; ++bmpAddress) {
      uint8_t id;
      if (!readI2C(0x01,&id,1)) continue;
      bmpId = id;
      if (id==0x51) break;
      unexpectedAddress = bmpAddress;
    }
    if (bmpId==0x51) break;
    delay(10);
  }
  if (bmpId!=0x51) {
    bmpAddress = 0;
    if (unexpectedAddress)
      snprintf(bmpError,sizeof(bmpError),"I2C 0x%02X | ID 0x%02X, expected 0x51",unexpectedAddress,bmpId);
    else
      snprintf(bmpError,sizeof(bmpError),"no readable ID at 0x46/0x47 | SDA 7, SCL 8");
    return false;
  }
  Serial.printf("BMP  | I2C 0x%02X | ID 0x51 OK\n",bmpAddress);
  logBMPStatus("startup");
  bool nvmReady = checkBmpNVM();
  if (!nvmReady) {
    Serial.printf("BMP  | initial check | %s\n",bmpError);
    stopBMP = true;
    uint8_t id;
    if (!readI2C(0x01,&id,1) || id != 0x51) stopBMP = false;
    logBMPStatus("second check");
    nvmReady = checkBmpNVM();
  }
  if (nvmReady && configureBMP()) return true;
  Serial.printf("BMP  | before recovery | %s\n",bmpError);
  uint8_t statusByte, id;
  if (!readI2C(0x01,&id,1) || id!=0x51 || !readI2C(0x28,&statusByte,1)) return false;
  if ((statusByte & 0x0C)!=0) {
    snprintf(bmpError,sizeof(bmpError),"NVM status | STATUS 0x28=0x%02X ERR=%d CMD_ERR=%d | reset skipped",
             statusByte,(statusByte>>2)&1,(statusByte>>3)&1);
    return false;
  }
  if (!resetBMP()) return false;
  return configureBMP();
}

void pollNVM(uint32_t nowMs) {
  if (!waitingForNVM || nowMs-lastNvmCheck<1000) return;
  lastNvmCheck=nowMs;
  uint8_t id, statusByte;
  if (!readBMP(0x01,&id,1) || id!=0x51 || !readBMP(0x28,&statusByte,1)) {
    bmpReadyCount=0;
    return;
  }
  if ((statusByte & 0x0E)!=0x02) {
    bmpReadyCount=0;
    if (statusByte & 0x0C) waitingForNVM=false;
    snprintf(bmpError,sizeof(bmpError),"NVM status | 0x28=0x%02X RDY=%d ERR=%d CMD_ERR=%d",
            statusByte,(statusByte>>1)&1,(statusByte>>2)&1,(statusByte>>3)&1);
    return;
  }
  if (++bmpReadyCount<2) return;
  waitingForNVM=false;
  Serial.println("BMP  | NVM ready after delay, retrying configuration");
  bmpOk=configureBMP();
}

uint32_t readInt24(const uint8_t *b) {
  return uint32_t(b[0]) | (uint32_t(b[1]) << 8) | (uint32_t(b[2]) << 16);
}

void updateBMP(uint32_t nowMs) {
  uint8_t statusByte, b[6];
  if (!readBMP(0x27, &statusByte, 1)) return;
  if (!(statusByte & 1)) {
    if (!tBmp || nowMs-tBmp > 500)
      snprintf(bmpError,sizeof(bmpError),"waiting for data | INT_STATUS 0x27 = 0x%02X",statusByte);
    return;
  }
  if (!readBMP(0x1D, b, 6)) return;
  int32_t rawT = int32_t(readInt24(b));
  if (rawT & 0x800000) rawT -= 0x1000000;
  float t = rawT / 65536.0f;
  float p = readInt24(b+3) / 64.0f;
  if (t < -40 || t > 85 || p < 30000 || p > 125000) {
    snprintf(bmpError,sizeof(bmpError),"reading out of range | %.2f C | %.1f Pa",t,p);
    return;
  }
  bmpError[0] = 0;
  if (nowMs-tBmp > 500 && !zeroBmp) nBmp = 0;
  tBmp = nowMs;
  tempBmp = t;
  pressure = p;
  if (!zeroBmp) {
    if (!nBmp) bmpStart = nowMs;
    p0 += (p-p0) / (++nBmp);
    filteredPressure = p0;
    if (nowMs-bmpStart >= ZERO_MS && nBmp >= 25) zeroBmp = true;
  } else filteredPressure += 0.15f*(p-filteredPressure);
}

float relativeAltitude() {
  return 44330.0f * (1.0f-powf(filteredPressure/p0, 0.190295f));
}


char sentence[144];
size_t posNmea = 0;
uint32_t tBaud = 0, tNmea = 0, tGga = 0, tRmc = 0, gpsBytes = 0;
unsigned baudIndex = 0;
bool ggaValid = false, rmcValid = false;
int satellites = -1;
double latGga, lonGga, latRmc, lonRmc;
float gpsAltitude = NAN, speedKmh = NAN;

void openGPS(unsigned rateIndex) {
  baudIndex = rateIndex;
  if (tBaud) Serial1.end();
  Serial1.setRxBufferSize(2048);
  Serial1.begin(BAUD_GPS[rateIndex], SERIAL_8N1, GPS_RX_PIN, -1);
  posNmea = gpsBytes = tNmea = tGga = tRmc = 0;
  ggaValid = rmcValid = false;
  tBaud = millis();
}

int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c-'0';
  if (c >= 'A' && c <= 'F') return c-'A'+10;
  if (c >= 'a' && c <= 'f') return c-'a'+10;
  return -1;
}

double parseCoordinate(const char *s, char hemisphere, bool lat) {
  if (!*s || (lat ? (hemisphere!='N' && hemisphere!='S') : (hemisphere!='E' && hemisphere!='W'))) return NAN;
  char *endPtr;
  double dm = strtod(s, &endPtr);
  if (*endPtr || !isfinite(dm) || dm < 0) return NAN;
  double degreesPart = floor(dm/100), minutesPart = dm - degreesPart*100;
  double v = degreesPart + minutesPart/60;
  if (minutesPart >= 60 || v > (lat ? 90 : 180)) return NAN;
  return (hemisphere=='S' || hemisphere=='W') ? -v : v;
}

void parseNMEA(uint32_t nowMs) {
  char *endPtr = strchr(sentence, '*');
  if (!endPtr || endPtr-sentence < 7 || sentence[6]!=',' || strlen(endPtr+1)!=2) return;
  int a = hexDigit(endPtr[1]), b = hexDigit(endPtr[2]);
  if (a < 0 || b < 0) return;
  uint8_t checksum = 0;
  for (char *p = sentence+1; p < endPtr; ++p) checksum ^= uint8_t(*p);
  if (checksum != 16*a+b) return;
  tNmea = nowMs;
  *endPtr = 0;
  char *f[22] = {sentence};
  int n = 1;
  for (char *p = sentence; p < endPtr && n < 22; ++p) {
    if (*p == ',') { *p = 0; f[n++] = p+1; }
  }
  if (n >= 11 && !strcmp(f[0]+3,"GGA")) {
    tGga = nowMs;
    satellites = *f[7] ? atoi(f[7]) : -1;
    latGga = parseCoordinate(f[2],f[3][0],true);
    lonGga = parseCoordinate(f[4],f[5][0],false);
    ggaValid = atoi(f[6]) > 0 && isfinite(latGga) && isfinite(lonGga);
    gpsAltitude = (*f[9] && f[10][0]=='M') ? atof(f[9]) : NAN;
  } else if (n >= 8 && !strcmp(f[0]+3,"RMC")) {
    tRmc = nowMs;
    latRmc = parseCoordinate(f[3],f[4][0],true);
    lonRmc = parseCoordinate(f[5],f[6][0],false);
    rmcValid = f[2][0]=='A' && isfinite(latRmc) && isfinite(lonRmc);
    speedKmh = *f[7] ? atof(f[7])*1.852f : NAN;
  }
}

void receiveGPS(uint32_t nowMs) {
  for (int i = 0; i < 512 && Serial1.available(); ++i) {
    char c = char(Serial1.read());
    ++gpsBytes;
    if (c=='$') { posNmea=0; sentence[posNmea++]=c; }
    else if (!posNmea) continue;
    else if (c=='\r' || c=='\n') {
      sentence[posNmea]=0;
      parseNMEA(nowMs);
      posNmea=0;
    } else if (posNmea < sizeof(sentence)-1 && c>=32 && c<=126) sentence[posNmea++]=c;
    else posNmea=0;
  }
  if ((!tNmea && nowMs-tBaud > 4500) || (tNmea && nowMs-tNmea > 8000)) {
    openGPS((baudIndex+1) % (sizeof(BAUD_GPS)/sizeof(BAUD_GPS[0])));
  }
}

void printGPS(uint32_t nowMs) {
  Serial.printf("GPS  | %lu baud | ", (unsigned long)BAUD_GPS[baudIndex]);
  if (!tNmea || nowMs-tNmea > 3500) {
    if (tNmea) Serial.println("NMEA stream interrupted");
    else if (gpsBytes) Serial.println("bytes received, no valid NMEA sentences");
    else Serial.println("no UART data");
    return;
  }
  bool gga = tGga && nowMs-tGga <= 3500, rmc = tRmc && nowMs-tRmc <= 3500;
  Serial.print("NMEA OK | ");
  if (gga && satellites >= 0) Serial.printf("satellites used %d | ", satellites);
  if (!gga && !rmc) { Serial.println("waiting for GGA/RMC"); return; }
  if ((gga && !ggaValid) || (rmc && !rmcValid)) {
    Serial.println("no valid fix");
    return;
  }
  Serial.printf("FIX | lat %.6f | lon %.6f", gga ? latGga : latRmc, gga ? lonGga : lonRmc);
  if (gga && isfinite(gpsAltitude)) Serial.printf(" | altitude above sea level %.1f m", gpsAltitude);
  if (rmc && isfinite(speedKmh)) Serial.printf(" | %.1f km/h", speedKmh);
  Serial.println();
}

uint32_t calibrationId = 0;

void calibrateSensors() {
  followingTilt=false;
  ++calibrationId;
  tiltValid=false;
  nImu = nBmp = 0;
  zeroImu = zeroBmp = false;
  p0 = 0;
  memset(reference,0,sizeof(reference));
  memset(bias,0,sizeof(bias));
  Serial.println("Calibrating. Hold the board still for 3-4 seconds.");
}

void retryBMPOnly() {
  tBmp=nBmp=0;
  zeroBmp=false;
  p0=filteredPressure=0;
  ++calibrationId;
  bmpOk=startBMP();
  if (!bmpOk) Serial.printf("BMP  | %s\n",bmpError);
  else Serial.println("BMP  | configured, setting the pressure reference");
}

void startTest() {
  if (servosOn) disableServos();
  tiltValid=false;
  tImu = tBmp = 0;
  Serial.println("[3/5] Starting ICM-42686-P");
  imuOk = startIMU();
  Serial.println(imuOk ? "ICM OK" : "ICM missing or configuration failed");
  Serial.println("[4/5] Starting BMP585");
  bmpOk = startBMP();
  if (!bmpOk) Serial.printf("BMP  | %s\n",bmpError);
  Serial.println("[5/5] Starting GPS UART");
  openGPS(0);
  calibrateSensors();
}

void printReadings(uint32_t nowMs) {
  Serial.printf("\n--- SIDEREUS  %.1f s  |  C recalibrate  |  B retry barometer  |  R retry sensors ---\n", nowMs/1000.0f);
  if (!imuOk) Serial.printf("ICM  | SPI/config ERROR. ID 0x%02X, expected 0x44. Check CS10, SCK12, MISO13, MOSI11.\n", imuId);
  else if (!tImu || nowMs-tImu > 300) Serial.println("ICM  | correct ID, data missing or stale");
  else {
    Serial.printf("ICM  | OK 0x%02X | internal temperature %.2f C | ", imuId, tempImu);
    if (!zeroImu) Serial.printf("hold the board still, calibrating %.1f/%.1f s\n",
                               nImu ? (nowMs-imuStart)/1000.0f : 0.0f, ZERO_MS/1000.0f);
    else Serial.println("reference set");
    Serial.printf("ACC  | X %+.3f  Y %+.3f  Z %+.3f m/s^2 | magnitude %.3f g\n",
                  acc[0]*G0,acc[1]*G0,acc[2]*G0,magnitude(acc));
    if (zeroImu) {
      Serial.printf("GYRO | X %+.2f  Y %+.2f  Z %+.2f deg/s\n",
                    gyro[0]-bias[0],gyro[1]-bias[1],gyro[2]-bias[2]);
      if (!tiltValid)
        Serial.println("TILT | motion detected, tilt reading unreliable");
      else {
        Serial.printf("TILT | X %+.2f  Y %+.2f  Z %+.2f degrees from reference\n",
                      inc[0],inc[1],inc[2]);
      }
    } else Serial.printf("GYRO | X %+.2f  Y %+.2f  Z %+.2f deg/s before calibration\n",gyro[0],gyro[1],gyro[2]);
  }
  if (!bmpOk || !tBmp || nowMs-tBmp > 500) {
    Serial.print("BMP  | ");
    if (bmpAddress) Serial.printf("I2C 0x%02X | ID 0x51 detected | ",bmpAddress);
    Serial.println(bmpError[0] ? bmpError : "waiting for first reading");
  } else {
    Serial.printf("BMP  | OK I2C 0x%02X | %.2f hPa | %.2f C | ",bmpAddress,pressure/100.0f,tempBmp);
    if (zeroBmp) Serial.printf("relative altitude %+.2f m\n",relativeAltitude());
    else Serial.println("averaging initial pressure");
  }
  printGPS(nowMs);
}

//the following web dashboard was generated using AI
static const char DASHBOARD_HTML[] PROGMEM =
  "<!doctype html>\n"
  "<html lang=\"en\">\n"
  "<head>\n"
  "<meta charset=\"utf-8\">\n"
  "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1,viewport-fit=cover\">\n"
  "<meta name=\"theme-color\" content=\"#091116\"><link rel=\"icon\" href=\"data:,\">\n"
  "<title>Sidereus · Sensors</title>\n"
  "<style>\n"
  "*{box-sizing:border-box}body{margin:0;color:#f0f7fa;background:#091116;font:15px system-ui,sans-serif;font-variant-numeric:tabular-nums;color-scheme:dark;--a:#5ce2d2;--mut:#a1b6c1;--line:#253740;--gol"
  "d:#ffcb7c;--red:#ff8883}\n"
  "main{width:min(100%,850px);margin:auto;padding:16px 14px calc(18px + env(safe-area-inset-bottom))}\n"
  "header,.row,.tag,.tabs{display:flex;align-items:center;justify-content:space-between;gap:8px}header{margin:2px 2px 16px}\n"
  "h1,h2,p{margin:0}h1{font-size:16px;font-weight:720;letter-spacing:3px;display:flex;align-items:center;gap:9px}\n"
  "h2{font-size:16px;letter-spacing:-.3px}svg{width:29px;height:29px;fill:none;stroke:var(--a);stroke-width:1.55}\n"
  "section{padding:16px;border:1px solid var(--line);border-radius:17px;background:#101c23;min-width:0}\n"
  ".tag{font-size:12px;color:var(--gold);font-weight:600;justify-content:flex-start}.tag:before{content:\"\";width:7px;height:7px;background:currentColor;border-radius:50%;flex:none}\n"
  ".ok{color:var(--a)}.err{color:var(--red)}.green{color:#7ce6a0}\n"
  "small,footer,.sub{color:var(--mut);font-size:12px}footer{margin:14px 3px 0}\n"
  "#note{margin:0 0 12px;color:var(--gold);line-height:1.4;font-size:14px}\n"
  ".grid{display:grid;grid-template-columns:1fr;gap:12px}.hero{grid-column:1/-1;background:linear-gradient(130deg,#14272e,#0f1c25)}\n"
  ".tabs{gap:4px;padding:4px;background:#09151c;border-radius:12px}button{font:inherit;font-weight:600;flex:1;background:transparent;border:0;color:var(--mut);min-height:36px;border-radius:9px;font-size:"
  "13px;cursor:pointer}\n"
  "button[aria-pressed=true]{color:#102226;background:var(--a)}\n"
  "#big{font-size:clamp(35px,8vw,48px);font-weight:550;letter-spacing:-1.6px}\n"
  "#unit{color:var(--a);font-size:18px;margin-left:6px}.value{margin-top:10px;align-items:baseline}\n"
  "canvas{width:100%;height:100px;display:block;margin:4px 0 0}\n"
  "table{width:100%;border-collapse:collapse;table-layout:fixed;margin:8px 0 4px;font-size:clamp(13px,3.8vw,16px)}\n"
  "td,th{padding:8px 0;text-align:right;font-weight:550}td{border-top:1px solid var(--line)}td:first-child,th:first-child{text-align:left;width:26%}\n"
  "th,td:first-child{color:var(--mut);font-size:12px}th:nth-child(2){color:var(--a)}th:nth-child(3){color:#a7beff}th:nth-child(4){color:var(--gold)}\n"
  ".info{display:grid;grid-template-columns:1fr 1fr;gap:14px 8px;margin-top:12px}\n"
  ".info b{display:block;font-size:18px;font-weight:550;margin-top:2px;white-space:nowrap;letter-spacing:-.4px}\n"
  "#pos b{font-size:16px}.split{border-top:1px solid var(--line);margin-top:12px;padding-top:10px}.stack{display:grid;gap:12px;min-width:0}\n"
  "@media(min-width:710px){main{padding:26px 20px}.grid{grid-template-columns:1.12fr 1fr}.tabs{max-width:390px}canvas{height:160px}section{padding:20px}.info{margin-top:18px}td{padding:14px 0}}\n"
  "@media(max-width:365px){section{padding:12px}main{padding:12px 9px}h1{letter-spacing:2px;font-size:14px}.info b{font-size:16px}button{font-size:12px;padding:0 3px}}\n"
  ".controls{grid-column:1/-1;padding:4px 16px}\n"
  ".control{display:grid;grid-template-columns:1fr minmax(0,1.3fr) 48px;align-items:center;gap:12px;min-height:70px}\n"
  ".control+.control{border-top:1px solid var(--line)}\n"
  ".control small{display:block;font-size:12px;margin-top:3px}\n"
  ".control select,.swatch{display:flex;align-items:center;justify-content:center;gap:9px;min-height:44px;width:100%;border:1px solid #40565f;background:#0a151d;border-radius:10px;color:#edfaf9;font:500 "
  "16px system-ui}\n"
  ".control select{padding:0 10px;cursor:pointer;text-align:center}\n"
  ".swatch{position:relative;font:600 13px ui-monospace,monospace;overflow:hidden}\n"
  "#patch{background:#002800;border:1px solid #78909a;border-radius:50%;width:21px;height:21px}\n"
  "#rgb{position:absolute;inset:0;width:100%;height:100%;opacity:0;cursor:pointer}\n"
  ".swatch:focus-within,.toggle:focus-visible,select:focus-visible{outline:2px solid var(--a);outline-offset:2px}\n"
  ".switch{display:flex;min-height:44px;align-items:center;cursor:pointer}\n"
  ".toggle{-webkit-appearance:none;appearance:none;margin:0;width:48px;height:28px;border:none;border-radius:16px;background:#48606a;cursor:pointer;transition:background .15s}\n"
  ".toggle:before{display:block;content:\"\";margin:4px;width:20px;height:20px;border-radius:50%;background:#fff;transition:transform .15s}\n"
  ".toggle:checked{background:var(--a)}.toggle:checked:before{transform:translateX(20px);background:#102226}\n"
  ".toggle:disabled,select:disabled{opacity:.45}\n"
  "#feedback{font-size:13px;color:var(--gold);margin-bottom:10px}#feedback:empty{display:none}\n"
  "@media(min-width:710px){.controls{display:grid;grid-template-columns:1fr 1fr;gap:0 36px}.control+.control{border:0}#feedback{grid-column:1/-1}}\n"
  "@media(max-width:365px){.controls{padding:4px 10px}.control{gap:7px}.control h2{font-size:14px}.swatch{font-size:12px;gap:5px}}\n"
  "h1 img{display:block;width:46px;height:46px;object-fit:contain;margin:-6px}\n"
  "#gimbal{grid-column:1/-1}\n"
  ".gTop,.gAxes{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px;margin-top:13px}\n"
  ".gAxes{gap:20px;margin-top:16px}\n"
  "#gimbal label{font-size:13px;color:var(--mut);display:flex;align-items:center;justify-content:space-between}\n"
  "#gimbal output{font-size:15px;font-weight:650;color:var(--a)}\n"
  "#gimbal button{min-height:44px;background:#1a2e37;color:#f0f7fa;border:1px solid #37505c;padding:5px;font-weight:600;touch-action:manipulation}\n"
  "#gimbal button:disabled{opacity:.5;cursor:default}\n"
  "#gimbal button:not(:disabled):active{background:#31505c}\n"
  "#gimbal #enG{background:var(--a);border-color:transparent;color:#0c2228}\n"
  "#gimbal #enG[data-on=\"1\"]{background:#43252a;color:#ffaba6;border-color:#824749}\n"
  ".gTrack{display:grid;grid-template-columns:42px minmax(0,1fr) 42px;align-items:center;gap:12px;margin:6px 0 2px}\n"
  ".gTrack input{width:100%;margin:0;min-width:0;height:40px;accent-color:var(--a);cursor:pointer;touch-action:pan-y}\n"
  ".gTrack input:disabled{cursor:default}\n"
  "#gimbal .gTrack button{font-size:20px}\n"
  "#gTip{font-size:13px;line-height:1.45;color:var(--mut);margin-top:12px}\n"
  "@media(max-width:709px){.gAxes{grid-template-columns:1fr;gap:12px}}\n"
  "\n"
  "#reasonG{font-size:14px;line-height:1.45;margin:12px 0 4px;color:var(--gold)}\n"
  "#reasonG[data-ok=\"1\"]{color:var(--a)}\n"
  "#degG{display:block;line-height:1.6}\n"
  "</style></head>\n"
  "<body><main>\n"
  "<header><h1><img src=\"data:image/webp;base64,UklGRnb+AABXRUJQVlA4WAoAAAAwAAAA/wcA/wcASUNDUMgBAAAAAAHIAAAAAAQwAABtbnRyUkdCIFhZWiAH4AABAAEAAAAAAABhY3NwAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAQAA9tYAAQAAAAD"
  "TLQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAlkZXNjAAAA8AAAACRyWFlaAAABFAAAABRnWFlaAAABKAAAABRiWFlaAAABPAAAABR3dHB0AAABUAAAABRyVFJDAAABZAAAAChnVFJDAAABZAAAAChiVFJDAAABZAAAACh"
  "jcHJ0AAABjAAAADxtbHVjAAAAAAAAAAEAAAAMZW5VUwAAAAgAAAAcAHMAUgBHAEJYWVogAAAAAAAAb6IAADj1AAADkFhZWiAAAAAAAABimQAAt4UAABjaWFlaIAAAAAAAACSgAAAPhAAAts9YWVogAAAAAAAA9tYAAQAAAADTLXBhcmEAAAAAAAQAAAACZmYAAPKnAAA"
  "NWQAAE9AAAApbAAAAAAAAAABtbHVjAAAAAAAAAAEAAAAMZW5VUwAAACAAAAAcAEcAbwBvAGcAbABlACAASQBuAGMALgAgADIAMAAxADZBTFBIjtQAAAH/JyRI8P94a0Sk7kmM27aRpFH/XWfW3vsdEROw/iGnJ4qwqliVqw3PIrBzRtoxI4spQJLvBFD2hYR6FergErt"
  "S9QoFtRADUEYsGIJWgOTydLsFGKLVVo7P2jq44vp13df6w/9PtZX+/55r7Tx9DifgHLq7W1q6LVpFBFFAVGwQxABFULAoJQQVpAWkG6S7Ow+c7ti51jz/kJdvN3tm1tprNtc7ov8TIEcbAALLvp725ta29jpBVzAnuxPYnGxN5mi7ftu27akD/H4j+p/U+P9fJCW/ma3"
  "bveSS7u7uEpASxEIUBQsVLOzAwAZFBMVADBRRQewCEQElBenuOuKO69ya//eBcLf/38zu3f3lQUT/JyDAf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/"
  "+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+/3YwxVSo26J996eefq7/0726dmjTpGbpKNPj8myNX5y+7tjF63cfpGfl5uXn5+Vkpqf"
  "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"
  "Kr22c+16HpEibBI+VjW07atbu+8VelegYRPUUXF09+Zly8NjaiDqdB324+mx6oUfVH7zF6WdWvD2gbSULPPZWkuRSr629XeRWdQOiODMPTCorSxI8Vje05UsfzfzrSq6i7bxZZ/74clzfcvC4XimifN1Wzy+5WEQ0mevG8hefqF06BB7/G1a6VovnPl2+78ytbKeqgZT"
  "itMvH/vp2aJu65SLgccKW0Oi40m3fnLvlzP0Cr2bx5t899de3w+qULBFhk+DxxaWfHDH5h6W7r6QXexSVaAGiel25tw79MfvTEe0T4LHJphLlazZsNmzOnlv5XpUQXiNE9WSdWz2xc+O6lROs8NjmkOZjvl+799jFe9nFXsJJiiMn+eKxfWtmjagvw+OgJZPFFhqe1LD"
  "H0Dcnzfh1/9X0YpVXiDv3zvE/v//snZd7N04MD7VZTBI8hjqqavPuA1/7YOYfe87dTs/JL3K6vSphFlEVt7MoPzv15uldv00bN+yptrVLmeFx2SHx5Ws2atmu87Njv1iw7sC5GymZeYVOt6LSjxDV6yrKz0q5df7Q5l+/fuO5zu2aN6heLs4Gj/+Ob/rUqE9mr9h26My"
  "lK7fup2bmFha7PIqiEuJHP378+P7t6+ePxQW5Wan3blw+f2z3n0u+HT+0XVl4zLkpqmyNRq279H5uyEvDXx015t2y5vbhybml5d39U+cv37z98NHDZy+PvX3//v37d69eHnvy6P6Nm5fPnz3c35ifHelrqSsuysvJSEtNiO7RqXWj6olh8P/+/3///7///9///+////f"
  "///v///3///7nP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85/"
  "//Oc///nPf/7zn//85z//+c9//vOf//znP//5z3/+85///Oc///nPf/7zn//8578EAFZQOCDyJwAAEJYEnQEqAAgACD5tNphJJCKioSJ/eACADYlpbuF3/gD+AfgB+gH6Af9fV13/lAX4B+AF7po3/AP4B/APwA/QD9AP/97/AVnmXi9kGzy8Xsg2eXi9kGzy8Xsg2eX"
  "i9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGz"
  "y8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg"
  "2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9"
  "kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8"
  "Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2e"
  "Xi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kGzy8Xsg2eXi9kG"
  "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\" alt=\"\">SIDEREUS</h1><span class=\"tag\" id=\"link\" role=\"status\">Connecting…</span></hea"
  "der>\n"
  "<p id=\"note\" hidden></p>\n"
  "<div class=\"grid\">\n"
  "<section id=\"gimbal\">\n"
  " <div class=\"row\"><h2>Gimbal</h2><span class=\"tag\" id=\"gState\">Waiting</span></div>\n"
  " <div class=\"gTop\"><button id=\"enG\" type=\"button\" disabled>Enable servos</button><button id=\"followG\" aria-describedby=\"reasonG\" type=\"button\" disabled>Follow tilt</button></div>\n"
  " <p id=\"reasonG\" role=\"status\">Waiting for board data…</p>\n"
  " <small id=\"degG\"></small>\n"
  " <div class=\"gAxes\">\n"
  "  <div><label for=\"trim0\">Servo 1 center <output id=\"out0\">—</output></label>\n"
  "   <div class=\"gTrack\"><button id=\"dec0\" type=\"button\" aria-label=\"Decrease servo 1 center\" disabled>−</button><input id=\"trim0\" type=\"range\" min=\"1350\" max=\"1650\" step=\"1\" value=\"1500\" disabled><butt"
  "on id=\"inc0\" type=\"button\" aria-label=\"Increase servo 1 center\" disabled>+</button></div>\n"
  "   <small id=\"drive0\">PWM off</small></div>\n"
  "  <div><label for=\"trim1\">Servo 2 center <output id=\"out1\">—</output></label>\n"
  "   <div class=\"gTrack\"><button id=\"dec1\" type=\"button\" aria-label=\"Decrease servo 2 center\" disabled>−</button><input id=\"trim1\" type=\"range\" min=\"1350\" max=\"1650\" step=\"1\" value=\"1500\" disabled><butt"
  "on id=\"inc1\" type=\"button\" aria-label=\"Increase servo 2 center\" disabled>+</button></div>\n"
  "   <small id=\"drive1\">PWM off</small></div>\n"
  " </div>\n"
  " <div class=\"gTop\"><button id=\"saveG\" type=\"button\" disabled>Save centers</button><button id=\"calG\" type=\"button\" disabled>Calibrate sensors</button></div>\n"
  " <p id=\"gTip\" role=\"status\">Waiting for board data…</p>\n"
  "</section>\n"
  "<section class=\"controls\" aria-label=\"Board controls\">\n"
  "<div class=\"control\">\n"
  "<div><h2>RGB LED</h2><small>Color</small></div>\n"
  "<label class=\"swatch\"><span id=\"patch\"></span><span id=\"rgbCode\">—</span><input id=\"rgb\" type=\"color\" value=\"#002800\" aria-label=\"Choose LED color\" disabled></label>\n"
  "<label class=\"switch\"><input id=\"lamp\" type=\"checkbox\" class=\"toggle\" role=\"switch\" aria-label=\"Toggle LED\" disabled></label>\n"
  "</div>\n"
  "<div class=\"control\">\n"
  "<div><h2>Buzzer</h2><small id=\"hz\">—</small></div>\n"
  "<select id=\"pitch\" aria-label=\"Buzzer note\" disabled>\n"
  "<option value=\"60\">C4</option>\n"
  "<option value=\"61\">C♯4</option>\n"
  "<option value=\"62\">D4</option>\n"
  "<option value=\"63\">D♯4</option>\n"
  "<option value=\"64\">E4</option>\n"
  "<option value=\"65\">F4</option>\n"
  "<option value=\"66\">F♯4</option>\n"
  "<option value=\"67\">G4</option>\n"
  "<option value=\"68\">G♯4</option>\n"
  "<option value=\"69\">A4</option>\n"
  "<option value=\"70\">A♯4</option>\n"
  "<option value=\"71\">B4</option>\n"
  "<option value=\"72\">C5</option>\n"
  "<option value=\"73\">C♯5</option>\n"
  "<option value=\"74\">D5</option>\n"
  "<option value=\"75\">D♯5</option>\n"
  "<option value=\"76\">E5</option>\n"
  "<option value=\"77\">F5</option>\n"
  "<option value=\"78\">F♯5</option>\n"
  "<option value=\"79\">G5</option>\n"
  "<option value=\"80\">G♯5</option>\n"
  "<option value=\"81\">A5</option>\n"
  "<option value=\"82\">A♯5</option>\n"
  "<option value=\"83\">B5</option>\n"
  "<option value=\"84\" selected>C6</option>\n"
  "<option value=\"85\">C♯6</option>\n"
  "<option value=\"86\">D6</option>\n"
  "<option value=\"87\">D♯6</option>\n"
  "<option value=\"88\">E6</option>\n"
  "<option value=\"89\">F6</option>\n"
  "<option value=\"90\">F♯6</option>\n"
  "<option value=\"91\">G6</option>\n"
  "<option value=\"92\">G♯6</option>\n"
  "<option value=\"93\">A6</option>\n"
  "<option value=\"94\">A♯6</option>\n"
  "<option value=\"95\">B6</option>\n"
  "<option value=\"96\">C7</option>\n"
  "<option value=\"97\">C♯7</option>\n"
  "<option value=\"98\">D7</option>\n"
  "<option value=\"99\">D♯7</option>\n"
  "<option value=\"100\">E7</option>\n"
  "<option value=\"101\">F7</option>\n"
  "<option value=\"102\">F♯7</option>\n"
  "<option value=\"103\">G7</option>\n"
  "<option value=\"104\">G♯7</option>\n"
  "<option value=\"105\">A7</option>\n"
  "<option value=\"106\">A♯7</option>\n"
  "<option value=\"107\">B7</option>\n"
  "<option value=\"108\">C8</option>\n"
  "</select>\n"
  "<label class=\"switch\"><input id=\"buzz\" type=\"checkbox\" class=\"toggle\" role=\"switch\" aria-label=\"Toggle buzzer\" disabled></label>\n"
  "</div>\n"
  "<p id=\"feedback\" role=\"status\"></p>\n"
  "</section>\n"
  "<section class=\"hero\">\n"
  "<div class=\"tabs\" aria-label=\"Chart metric\"><button aria-pressed=\"true\">Relative altitude</button><button aria-pressed=\"false\">Acceleration</button><button aria-pressed=\"false\">Pressure</button></div>"
  "\n"
  "<div class=\"row value\"><div><span id=\"big\">—</span><span id=\"unit\">m</span></div><small>Last 20 s</small></div>\n"
  "<canvas aria-label=\"Readings over time\"></canvas></section>\n"
  "<div class=\"stack\">\n"
  "<section>\n"
  "<div class=\"row\"><h2>Motion</h2><span class=\"tag\" id=\"imu\">Waiting</span></div>\n"
  "<table><thead><tr><th>Axis</th><th>X</th><th>Y</th><th>Z</th></tr></thead>\n"
  "<tbody><tr><td>Tilt (°)</td><td id=\"i0\">—</td><td id=\"i1\">—</td><td id=\"i2\">—</td></tr>\n"
  "<tr><td>Accel. (m/s²)</td><td id=\"a0\">—</td><td id=\"a1\">—</td><td id=\"a2\">—</td></tr>\n"
  "<tr><td>Gyro (°/s)</td><td id=\"w0\">—</td><td id=\"w1\">—</td><td id=\"w2\">—</td></tr></tbody></table>\n"
  "<div class=\"row\"><small id=\"ti\">ICM-42686-P</small></div>\n"
  "</section>\n"
  "<section>\n"
  "<div class=\"row\"><h2>Barometer</h2><span class=\"tag\" id=\"bmp\">Waiting</span></div>\n"
  "<p id=\"bmpInfo\" style=\"color:var(--gold);font:12px/1.6 monospace;overflow-wrap:anywhere;margin-top:8px\" hidden></p>\n"
  "<div class=\"info\"><div><small>Pressure</small><b id=\"p\">—</b></div><div><small>BMP585 temperature</small><b id=\"tb\">—</b></div></div>\n"
  "</section></div>\n"
  "<section id=\"pos\">\n"
  "<div class=\"row\"><h2>GPS</h2><span class=\"tag\" id=\"gps\">Waiting</span></div>\n"
  "<div class=\"info\">\n"
  "<div><small>Latitude</small><b id=\"lat\">—</b></div><div><small>Longitude</small><b id=\"lon\">—</b></div>\n"
  "<div><small>Altitude above sea level</small><b id=\"alt\">—</b></div><div><small>Speed</small><b id=\"kmh\">—</b></div>\n"
  "</div>\n"
  "<div class=\"row split\"><small id=\"sat\">Satellites used —</small><small id=\"baud\">UART</small></div>\n"
  "</section></div>\n"
  "<footer class=\"row\"><span>ESP32-S3 · Local Wi-Fi</span><span id=\"up\">Starting…</span></footer>\n"
  "</main>\n"
  "<script>\n"
  "const el=id=>document.getElementById(id),put=(id,val)=>{el(id).textContent=val};\n"
  "const finite=Number.isFinite,fmt=(v,d=2,u='')=>finite(v)?v.toFixed(d)+u:'—';\n"
  "const state=(id,label,c='')=>{put(id,label);el(id).className='tag '+c};\n"
  "const states={ok:'Active',error:'Error',cal:'Calibrating',moving:'Tilt uncertain',wait:'No readings',\n"
  "  fix:'Position fix',search:'Searching for satellites',lost:'Signal lost',none:'No data',bytes:'Waiting for NMEA'};\n"
  "const modes=[['h','m',2,0.2],['g','g',3,0.05],['p','hPa',2,0.05]];\n"
  "let mode=0,series=[],last=null,seen=0,active=false;\n"
  "const canvas=document.querySelector('canvas'),ctx=canvas.getContext('2d');\n"
  "const buttons=[...document.querySelectorAll('.tabs button')];\n"
  "buttons.forEach((b,j)=>b.onclick=()=>{mode=j;buttons.forEach((a,k)=>a.setAttribute('aria-pressed',String(j===k)));plot()});\n"
  "function plot(){\n"
  " const [key,unit,digits,minSpan]=modes[mode];\n"
  " put('unit',unit);put('big',fmt(active&&last?last[key]:null,digits));\n"
  " const w=canvas.clientWidth,h=canvas.clientHeight,scale=Math.min(3,window.devicePixelRatio||1);\n"
  " canvas.width=w*scale;canvas.height=h*scale;ctx.scale(scale,scale);\n"
  " const values=series.map(s=>s[key]).filter(finite);\n"
  " let lo=Math.min(...values),hi=Math.max(...values);\n"
  " const pad=Math.max(minSpan,(hi-lo)*.15);lo-=pad;hi+=pad;\n"
  " const left=0,right=w-68,top=10,bottom=h-22;\n"
  " ctx.font='11px system-ui';ctx.fillStyle='#a1b6c1';ctx.strokeStyle='#30434d';ctx.lineWidth=1;\n"
  " for(let j=0;j<=2;j++){\n"
  "  const y=top+j*(bottom-top)/2;ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();\n"
  "  if(values.length&&active)ctx.fillText(fmt(hi-(hi-lo)*j/2,2),right+8,y+4);\n"
  " }\n"
  " ctx.fillText('−20 s',0,h-2);ctx.fillText('−10 s',right/2-13,h-2);ctx.fillText('now',right-17,h-2);\n"
  " if(!active||!values.length)return;\n"
  " let prev=null;ctx.beginPath();ctx.strokeStyle='#5ce2d2';ctx.lineWidth=2;ctx.lineJoin='round';\n"
  " for(const s of series){\n"
  "  if(!finite(s[key])){prev=null;continue}\n"
  "  const x=right*(1-(last.ms-s.ms)/20000),y=top+(hi-s[key])*(bottom-top)/(hi-lo);\n"
  "  if(prev===null||s.ms-prev>900)ctx.moveTo(x,y);else ctx.lineTo(x,y);prev=s.ms;\n"
  " }\n"
  " ctx.stroke();\n"
  " if(finite(last[key])){ctx.beginPath();ctx.fillStyle='#5ce2d2';ctx.arc(right,top+(hi-last[key])*(bottom-top)/(hi-lo),3.7,0,Math.PI*2);ctx.fill()}\n"
  "}\n"
  "window.addEventListener('resize',plot);\n"
  "const servoEn=el('enG'),followG=el('followG'),saveG=el('saveG'),calG=el('calG');\n"
  "const trims=[el('trim0'),el('trim1')];\n"
  "let calUntil=0,calMessage='';\n"
  "let ownerG=false,lastG=0,guardG=0,calRequested=false,priorZero=-1;\n"
  "const dragG=[false,false],prevSend=[-100,-100],lockG=[0,0];\n"
  "function sliderValue(j){put('out'+j,trims[j].value+' µs')}\n"
  "function sendTrim(j,final){\n"
  " const slider=trims[j],now=performance.now();\n"
  " if(!active||slider.disabled)return;\n"
  " sliderValue(j);\n"
  " lockG[j]=now+500;\n"
  " if(!final&&now-prevSend[j]<48)return;\n"
  " prevSend[j]=now;\n"
  " command((j===0?'X':'Y')+slider.value);\n"
  "}\n"
  "trims.forEach((s,j)=>{\n"
  " s.onpointerdown=()=>{dragG[j]=true};\n"
  " s.onpointerup=s.onpointercancel=s.onblur=()=>{dragG[j]=false};\n"
  " s.oninput=()=>sendTrim(j,false);\n"
  " s.onchange=()=>{dragG[j]=false;sendTrim(j,true)};\n"
  " for(const btn of ['dec','inc'])el(btn+j).onclick=()=>{\n"
  "  s.value=String(Math.max(+s.min,Math.min(+s.max,+s.value+(btn==='inc'?1:-1))));\n"
  "  sendTrim(j,true);\n"
  " };\n"
  "});\n"
  "function stopG(){\n"
  " ownerG=false;\n"
  " for(const k of ['X','Y','H','M','S','V'])waiting.delete(k);\n"
  " guardG=performance.now()+450;\n"
  " command('V0');\n"
  "}\n"
  "servoEn.onclick=()=>{\n"
  " if(!active||!last)return;\n"
  " if(last.servo||ownerG){stopG();return}\n"
  " guardG=performance.now()+650;ownerG=true;lastG=performance.now();\n"
  " command('V1');\n"
  "};\n"
  "followG.onclick=()=>{\n"
  " if(!active||!last||!last.servo)return;\n"
  " guardG=performance.now()+450;\n"
  " command(last.follow?'M0':'M1');\n"
  "};\n"
  "saveG.onclick=()=>{guardG=performance.now()+450;command('S')};\n"
  "calG.onclick=()=>{\n"
  " if(!active||!last)return;\n"
  " calUntil=0;calRequested=true;priorZero=last.zero;guardG=performance.now()+450;\n"
  " calG.disabled=true;put('gTip','Hold the board upright and still.');\n"
  " command('C');\n"
  "};\n"
  "function formatDegrees(n){\n"
  " return Number.isFinite(n)?String(n)+'°':'—';\n"
  "}\n"
  "function explainTiltStatus(d,valid){\n"
  " let reason='';\n"
  " if(!valid)reason='Waiting for board data. Check your Wi-Fi connection.';\n"
  " else if(d.pwmErr)reason='PWM error. Check the servos and try enabling them again.';\n"
  " else if(d.follow)reason='Following tilt. Nominal travel per axis ±'+formatDegrees(d.limitDeg)+'.';\n"
  " else if(d.imu==='error')reason='ICM not detected. Check the sensor and send R in the Serial Monitor to retry.';\n"
  " else if(d.imu==='wait')reason='Waiting for new ICM readings.';\n"
  " else if(d.imu==='cal')reason='Calibrating the IMU. Hold the board upright and still for 3–4 seconds.';\n"
  " else if(!d.vert)reason='Reference outside tolerance. Hold the board within '+formatDegrees(d.tolDeg)+' of vertical and tap “Calibrate sensors”.';\n"
  " else if(d.imu==='moving')reason='Unstable reading. Hold the board still until the IMU is active again.';\n"
  " else if(!d.ready)reason='Return the board to its calibration position and wait for a valid reading.';\n"
  " else if(!d.servo)reason='IMU ready. Tap “Enable servos” to unlock “Follow tilt”.';\n"
  " else reason='Ready. Tap “Follow tilt” to start.';\n"
  " put('reasonG',reason);\n"
  " el('reasonG').dataset.ok=valid&&d.ready&&d.servo?'1':'0';\n"
  " put('degG',valid?'Deviation from vertical · Now '+formatDegrees(d.nowDeg)+' · At calibration '+formatDegrees(d.refDeg)+' · Travel limit ±'+formatDegrees(d.limitDeg):'');\n"
  "}\n"
  "function syncGimbal(d){\n"
  " const now=performance.now(),valid=active&&Array.isArray(d.trim);\n"
  " if(!valid){ownerG=false;calRequested=false;dragG.fill(false);guardG=0;lockG.fill(0)}\n"
  " if(valid&&!d.servo&&now>guardG&&!waiting.has('V')&&!busy)ownerG=false;\n"
  " const enabled=valid&&!!d.servo,manual=enabled&&!d.follow;\n"
  " const cal=valid&&(d.imu==='cal'||d.bmp==='cal');\n"
  " servoEn.disabled=!valid;\n"
  " servoEn.dataset.on=(enabled||ownerG)?'1':'0';\n"
  " put('enG',enabled||ownerG?'Disable servos':'Enable servos');\n"
  " put('followG',valid&&d.follow?'Back to manual':'Follow tilt');\n"
  " explainTiltStatus(d,valid);\n"
  " followG.disabled=!enabled||(!d.follow&&!d.ready);\n"
  " calG.disabled=!valid||cal||(calRequested&&d.zero===priorZero&&now<guardG);\n"
  " put('calG',cal?'Calibrating…':'Calibrate sensors');\n"
  " saveG.disabled=!manual||(!d.dirty&&!d.saveErr);\n"
  " put('saveG',valid&&d.saveErr?'Retry save':valid&&d.dirty?'Save centers':'Centers saved');\n"
  " state('gState',!valid?'Waiting':d.pwmErr?'PWM error':!enabled?'PWM off':d.follow?'Following tilt':'Manual',d.pwmErr?'err':enabled?'ok':'');\n"
  " trims.forEach((s,j)=>{\n"
  "  s.disabled=el('dec'+j).disabled=el('inc'+j).disabled=!manual;\n"
  "  if(!valid){put('out'+j,'—');put('drive'+j,'PWM off');return}\n"
  "  if(!manual||(!dragG[j]&&now>lockG[j]&&!waiting.has(j?'Y':'X'))){\n"
  "   s.min=d.minUs;s.max=d.maxUs;s.value=String(d.trim[j]);sliderValue(j);\n"
  "  }\n"
  "  put('drive'+j,enabled?'Command '+d.pulse[j]+' µs':'PWM off');\n"
  " });\n"
  " let msg='Waiting for board data…';\n"
  " if(valid){\n"
  "  if(cal)msg='Hold the board upright and still for 3–4 seconds. The servo centers will stay the same.';\n"
  "  else if(d.pwmErr)msg='PWM failed to start. Check the board and try again.';\n"
  "  else if(d.saveErr)msg='Save failed. The new centers apply only to this session.';\n"
  "  else if(!enabled)msg='Bench tests only. Remove the motor and igniters. Enabling the servos moves them to the centers shown.';\n"
  "  else if(d.follow)msg='Switch back to manual mode to adjust the centers.';\n"
  "  else if(d.imu==='wait'||d.imu==='error')msg='Manual control is available. Tilt tracking requires valid IMU readings.';\n"
  "  else if(!d.vert)msg='Keep the ICM facing you. Recalibration preserves the servo centers.';\n"
  "  else if(!d.ready)msg='You can still adjust the servo centers manually.';\n"
  "  else msg='Drag the sliders to set the centers. Tap − or + to adjust by 1 µs.';\n"
  "  if(calRequested&&d.zero!==priorZero&&!cal){\n"
  "   calRequested=false;\n"
  "   calMessage=d.imu==='ok'&&d.bmp==='ok'?'Calibration complete. ':'Check the IMU and barometer status. ';\n"
  "   calUntil=now+3500;\n"
  "  }\n"
  "  if(!cal&&now<calUntil)msg=calMessage+msg;\n"
  " }\n"
  " put('gTip',msg);\n"
  "}\n"
  "\n"
  "const picker=el('rgb'),lamp=el('lamp'),buzz=el('buzz'),pitch=el('pitch');\n"
  "const waiting=new Map();\n"
  "let busy=false,protectUntil=0,maintain=false,lastColor='',lastError='',lastBeat=0;\n"
  "function showColor(hex){\n"
  " put('rgbCode',hex.toUpperCase());el('patch').style.backgroundColor=hex;\n"
  "}\n"
  "function showNote(){\n"
  " const hz=Math.round(440*Math.pow(2,(Number(pitch.value)-69)/12));\n"
  " put('hz',hz+' Hz');\n"
  "}\n"
  "function syncControls(d){\n"
  " const valid=active&&typeof d.rgb==='string';\n"
  " for(const item of [picker,lamp,buzz,pitch])item.disabled=!valid;\n"
  " if(!valid){maintain=false;buzz.checked=lamp.checked=false;put('rgbCode','—');put('hz','—');lastColor='';return}\n"
  " if(busy||waiting.size||performance.now()<protectUntil)return;\n"
  " const hex='#'+d.rgb.toLowerCase();\n"
  " if(lastColor!==hex){picker.value=hex;lastColor=hex;showColor(hex)}\n"
  " lamp.checked=!!d.lamp;buzz.checked=!!d.buzz;\n"
  " if(!d.buzz)maintain=false;\n"
  " if(pitch.value!==String(d.midi))pitch.value=String(d.midi);\n"
  " showNote();\n"
  " put('feedback',d.audioErr?'Buzzer PWM error':lastError);\n"
  "}\n"
  "async function sendNext(){\n"
  " if(busy||!waiting.size||!active)return;\n"
  " const [key,body]=waiting.entries().next().value;waiting.delete(key);\n"
  " busy=true;\n"
  " const ctrl=new AbortController(),timeout=setTimeout(()=>ctrl.abort(),1200);\n"
  " try{\n"
  "  const res=await fetch('/comando',{method:'POST',headers:{'X-Sidereus':'1'},body,signal:ctrl.signal,cache:'no-store'});\n"
  "  if(!res.ok)throw Error();\n"
  "  if(key!=='K'&&key!=='H'){protectUntil=performance.now()+400;lastError='';put('feedback','')}\n"
  " }catch(e){\n"
  "  if(key==='B'||key==='K')maintain=false;\n"
  "  if(key==='V'||key==='H')ownerG=false;\n"
  "  lastColor='';lastError='Command unconfirmed. Check your connection and try again.';put('feedback',lastError);\n"
  " }finally{\n"
  "  clearTimeout(timeout);busy=false;\n"
  "  if(waiting.size)sendNext();\n"
  " }\n"
  "}\n"
  "function command(body){\n"
  " if(!active)return;\n"
  " const key=body[0];\n"
  " if(key==='L'||key==='E'){waiting.delete('L');waiting.delete('E')}\n"
  " if(key==='B')waiting.delete('K');\n"
  " waiting.set(key,body);sendNext();\n"
  "}\n"
  "let colorTimer=0;\n"
  "function chooseColor(final){\n"
  " const hex=picker.value;\n"
  " showColor(hex);lastColor=hex;lamp.checked=hex!=='#000000';\n"
  " clearTimeout(colorTimer);\n"
  " protectUntil=performance.now()+600;\n"
  " const apply=()=>command('L'+hex.slice(1));\n"
  " if(final)apply();else colorTimer=setTimeout(apply,90);\n"
  "}\n"
  "picker.oninput=()=>chooseColor(false);\n"
  "picker.onchange=()=>chooseColor(true);\n"
  "lamp.onchange=()=>{clearTimeout(colorTimer);lastColor='';command('E'+Number(lamp.checked))};\n"
  "pitch.onchange=()=>{showNote();command('N'+pitch.value)};\n"
  "buzz.onchange=()=>{maintain=buzz.checked;lastBeat=performance.now();command('B'+Number(maintain))};\n"
  "setInterval(()=>{\n"
  " if(ownerG&&active&&!document.hidden&&performance.now()-lastG>=800){\n"
  "  lastG=performance.now();command('H')\n"
  " }\n"
  " if(maintain&&active&&!document.hidden&&performance.now()-lastBeat>=850){\n"
  "  lastBeat=performance.now();command('K')\n"
  " }\n"
  "},250);\n"
  "function silence(){\n"
  " if(ownerG)stopG();\n"
  " if(maintain){maintain=false;buzz.checked=false;command('B0')}\n"
  "}\n"
  "document.addEventListener('visibilitychange',()=>{if(document.hidden)silence()});\n"
  "window.addEventListener('pagehide',silence);\n"
  "\n"
  "function render(d){\n"
  " for(const k of ['imu','bmp','gps']){\n"
  "  const s=d[k];state(k,states[s]||'Waiting',s==='fix'||s==='ok'?'ok':s==='error'||s==='lost'?'err':'');\n"
  " }\n"
  " syncGimbal(d);\n"
  " syncControls(d);\n"
  " for(const k of ['i','a','w'])for(let j=0;j<3;j++)put(k+j,fmt(d[k]?.[j],k==='a'?3:2));\n"
  " put('ti','ICM-42686-P · '+fmt(d.ti,1,' °C'));\n"
  " el('bmpInfo').hidden=!d.bmpInfo;put('bmpInfo',d.bmpInfo||'');\n"
  " put('p',fmt(d.p,2,' hPa'));put('tb',fmt(d.tb,2,' °C'));\n"
  " put('lat',fmt(d.lat,6,'°'));put('lon',fmt(d.lon,6,'°'));\n"
  " put('alt',fmt(d.alt,1,' m'));put('kmh',fmt(d.kmh,1,' km/h'));\n"
  " put('sat','Satellites used '+fmt(d.sat,0));put('baud',d.baud?d.baud+' baud':'UART');\n"
  " let s=Math.floor(d.ms/1000);put('up',active?'Uptime '+[Math.floor(s/3600),Math.floor(s/60)%60,s%60].map(v=>String(v).padStart(2,'0')).join(':'):'—');\n"
  " plot();\n"
  "}\n"
  "function note(msg){el('note').hidden=!msg;put('note',msg)}\n"
  "function offline(){\n"
  " if(active||!seen){active=false;waiting.clear();clearTimeout(colorTimer);series=[];last=null;render({});state('link','Disconnected','err');\n"
  " note('Check the board’s Wi-Fi network. Reconnecting automatically…')}\n"
  "}\n"
  "async function load(){\n"
  " const start=performance.now(),ctrl=new AbortController(),timer=setTimeout(()=>ctrl.abort(),1400);\n"
  " try{\n"
  "  const res=await fetch('/dati',{cache:'no-store',signal:ctrl.signal});\n"
  "  if(!res.ok)throw Error();\n"
  "  const d=await res.json();\n"
  "  if(!finite(d.ms))throw Error();\n"
  "  if(!last||last.ms!==d.ms){\n"
  "   if(last&&(d.ms<last.ms||last.zero!==d.zero))series=[];\n"
  "   active=true;last=d;seen=performance.now();series.push(d);\n"
  "   series=series.filter(s=>d.ms-s.ms<=20000).slice(-125);\n"
  "   state('link','Live','ok');note(d.imu==='cal'?'Hold the board still during calibration.':'');\n"
  "   render(d);\n"
  "  }\n"
  " }catch(e){if(!seen||performance.now()-seen>1700)offline()}\n"
  " finally{clearTimeout(timer);setTimeout(load,document.hidden?1000:Math.max(30,200-(performance.now()-start)))}\n"
  "}\n"
  "setInterval(()=>{if(active&&performance.now()-seen>1900)offline()},400);\n"
  "load();\n"
  "</script></body></html>\n";

// Only the main loop reads the sensors. The HTTP server runs in a separate task
// and copies the latest JSON so a slow connection cannot block the loop.
constexpr size_t MAX_JSON = 1408;
QueueHandle_t webQueue = nullptr;
httpd_handle_t webServer = nullptr;
bool dashboardActive = false;


// Send missing values as null, including GPS data when there is no fix.
void formatNumber(char *dest, double value, bool valid, int digits) {
  if (!valid || !isfinite(value) || fabs(value)>1.0e8) strcpy(dest,"null");
  else snprintf(dest,24,"%.*f",digits,value);
}

void publishData(uint32_t nowMs) {
  if (!webQueue) return;
  bool imu = imuOk && tImu && nowMs-tImu<=300;
  bool bar = bmpOk && tBmp && nowMs-tBmp<=500;
  bool tilt = imu && zeroImu && tiltValid;
  bool nmea = tNmea && nowMs-tNmea<=3500;
  bool gga = nmea && tGga && nowMs-tGga<=3500;
  bool rmc = nmea && tRmc && nowMs-tRmc<=3500;
  bool fix = (gga || rmc) && (!gga || ggaValid) && (!rmc || rmcValid);
  const char *gps = fix ? "fix" : nmea ? "search" : tNmea ? "lost" : gpsBytes ? "bytes" : "none";
  const char *stImu = !imuOk ? "error" : !imu ? "wait" : !zeroImu ? "cal" : tilt ? "ok" : "moving";
  const char *stBmp = !bmpOk ? "error" : !bar ? "wait" : zeroBmp ? "ok" : "cal";
  char v[19][24];
  for (int i=0;i<3;i++) {
    formatNumber(v[i],acc[i]*G0,imu,3);
    formatNumber(v[3+i],gyro[i]-bias[i],imu && zeroImu,2);
    formatNumber(v[6+i],inc[i],tilt,2);
  }
  formatNumber(v[9],magnitude(acc),imu,3);
  formatNumber(v[10],tempImu,imu,2);
  formatNumber(v[11],pressure/100.0f,bar,2);
  formatNumber(v[12],tempBmp,bar,2);
  formatNumber(v[13],bar && zeroBmp ? relativeAltitude() : 0,bar && zeroBmp,2);
  formatNumber(v[14],satellites,gga && satellites>=0,0);
  formatNumber(v[15],gga ? latGga : latRmc,fix,6);
  formatNumber(v[16],gga ? lonGga : lonRmc,fix,6);
  formatNumber(v[17],gpsAltitude,fix && gga,1);
  formatNumber(v[18],speedKmh,fix && rmc,1);
  // Local register diagnostics. Strip control and JSON escape characters.
  char details[370]={};
  if (!bar) {
    snprintf(details,sizeof(details),"%s%s%s%s%s",
      bmpError[0] ? bmpError : "Waiting for first reading",
      bmpTrace[0] ? " | STATUS burst/single | " : "",bmpTrace,
      bmpResetAttempted ? (bmpPorSeen ? " | POR OK" : " | POR unconfirmed") : "",
      waitingForNVM ? " | Rechecking" : "");
    for (char *p=details; *p; ++p)
      if ((unsigned char)*p<32 || *p==34 || *p==92) *p=' ';
  }
  char referenceTilt[24], currentTilt[24];
  formatNumber(referenceTilt,deviationFromVertical(reference),zeroImu,2);
  formatNumber(currentTilt,deviationFromVertical(filtered),imu && magnitude(filtered)>0.6f,2);
  float testAngles[2];
  bool readyToFollow=canFollow(nowMs) && readTilt(testAngles);
  bool centersChanged=centerUs[0]!=savedUs[0] || centerUs[1]!=savedUs[1];
  char packet[MAX_JSON]={};
  int len = snprintf(packet,sizeof(packet),
    "{\"ms\":%lu,\"zero\":%lu,\"imu\":\"%s\",\"bmp\":\"%s\",\"gps\":\"%s\",\"rgb\":\"%06lX\",\"lamp\":%u,\"buzz\":%u,\"midi\":%u,\"audioErr\":%u,"
    "\"trim\":[%d,%d],\"pulse\":[%d,%d],\"minUs\":%d,\"maxUs\":%d,"
    "\"limitDeg\":%.2f,\"tolDeg\":%.2f,\"refDeg\":%s,\"nowDeg\":%s,"
    "\"servo\":%d,\"follow\":%d,\"ready\":%d,\"vert\":%d,\"dirty\":%d,\"pwmErr\":%d,\"saveErr\":%d,"
    "\"a\":[%s,%s,%s],\"w\":[%s,%s,%s],\"i\":[%s,%s,%s],"
    "\"g\":%s,\"ti\":%s,\"p\":%s,\"tb\":%s,\"h\":%s,"
    "\"sat\":%s,\"lat\":%s,\"lon\":%s,\"alt\":%s,\"kmh\":%s,\"baud\":%lu,\"bmpInfo\":\"%s\"}",
    (unsigned long)nowMs,(unsigned long)calibrationId,stImu,stBmp,gps,
    (unsigned long)rgbColor,(unsigned)ledOn,(unsigned)toneActive,(unsigned)midiNote,(unsigned)audioError,
    centerUs[0],centerUs[1],requestedUs[0],requestedUs[1],CENTER_MIN_US,CENTER_MAX_US,
    TRAVEL_LIMIT_DEG,ZERO_TOLERANCE_DEG,referenceTilt,currentTilt,
    int(servosOn),int(followingTilt),int(readyToFollow),int(verticalReferenceValid()),int(centersChanged),int(pwmFault),int(saveError),
    v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11],v[12],
    v[13],v[14],v[15],v[16],v[17],v[18],(unsigned long)BAUD_GPS[baudIndex],details);
  if (len>0 && size_t(len)<sizeof(packet)) xQueueOverwrite(webQueue,packet);
}

// Bench commands have fixed types and ranges. Arbitrary GPIO access is disabled.
bool decodeCommand(const char *s, size_t n, uint32_t &out) {
  if (n<1 || n>7) return false;
  uint32_t v=0;
  switch (s[0]) {
    case 'X': case 'Y':
      if (n!=5) return false;
      for (size_t j=1; j<5; ++j) {
        if (s[j]<'0' || s[j]>'9') return false;
        v=v*10+uint32_t(s[j]-'0');
      }
      if (!validCenter(int(v))) return false;
      break;
    case 'K': case 'H': case 'C': case 'S':
      if (n!=1) return false;
      break;
    case 'L':
      if (n!=7) return false;
      for (size_t j=1; j<n; ++j) {
        const int x=hexDigit(s[j]);
        if (x<0) return false;
        v=(v<<4) | uint32_t(x);
      }
      break;
    case 'V': case 'M': case 'B': case 'E':
      if (n!=2 || (s[1]!='0' && s[1]!='1')) return false;
      v=s[1]-'0';
      break;
    case 'N':
      if (n<3 || n>4) return false;
      for (size_t j=1; j<n; ++j) {
        if (s[j]<'0' || s[j]>'9') return false;
        v=v*10+uint32_t(s[j]-'0');
      }
      if (v<60 || v>108) return false;
      break;
    default: return false;
  }
  out=(uint32_t(s[0])<<24) | v;
  return true;
}

esp_err_t handleCommand(httpd_req_t *req) {
  char hdr[8]={};
  if (httpd_req_get_hdr_value_str(req,"X-Sidereus",hdr,sizeof(hdr))!=ESP_OK ||
      strcmp(hdr,"1")!=0 || req->content_len<1 || req->content_len>7) {
    httpd_resp_set_status(req,"400 Bad Request");
    httpd_resp_send(req,"",0);
    return ESP_FAIL;
  }
  char body[8]={};
  size_t n=0;
  while (n<req->content_len) {
    int r=httpd_req_recv(req,body+n,req->content_len-n);
    if (r<=0) return ESP_FAIL;
    n+=size_t(r);
  }
  uint32_t c=0;
  if (!decodeCommand(body,n,c)) httpd_resp_set_status(req,"400 Bad Request");
  else if (xQueueSend(commandQueue,&c,0)!=pdTRUE) httpd_resp_set_status(req,"503 Service Unavailable");
  else httpd_resp_set_status(req,"202 Accepted");
  httpd_resp_set_hdr(req,"Cache-Control","no-store");
  return httpd_resp_send(req,"",0);
}

esp_err_t handlePage(httpd_req_t *req) {
  httpd_resp_set_type(req,"text/html; charset=utf-8");
  httpd_resp_set_hdr(req,"Cache-Control","no-store");
  httpd_resp_set_hdr(req,"X-Frame-Options","DENY");
  return httpd_resp_send(req,DASHBOARD_HTML,sizeof(DASHBOARD_HTML)-1);
}

esp_err_t handleData(httpd_req_t *req) {
  char latest[MAX_JSON];
  httpd_resp_set_type(req,"application/json");
  httpd_resp_set_hdr(req,"Cache-Control","no-store");
  if (xQueuePeek(webQueue,latest,0)!=pdTRUE) {
    httpd_resp_set_status(req,"503 Service Unavailable");
    return httpd_resp_send(req,"{}",2);
  }
  return httpd_resp_send(req,latest,strlen(latest));
}

bool startNetwork() {
  webQueue=xQueueCreate(1,MAX_JSON);
  commandQueue=xQueueCreate(8,sizeof(uint32_t));
  if (!webQueue || !commandQueue) return false;
  WiFi.persistent(false);
  IPAddress ip(192,168,4,1);
  if (!WiFi.mode(WIFI_AP) || !WiFi.softAPConfig(ip,ip,IPAddress(255,255,255,0)) ||
      !WiFi.softAP(NETWORK_NAME,WIFI_PASSWORD,6,0,2)) return false;
  httpd_config_t config=HTTPD_DEFAULT_CONFIG();
  config.stack_size=6144;
  config.lru_purge_enable=true;
  config.server_port=80;
  if (httpd_start(&webServer,&config)!=ESP_OK) return false;
  httpd_uri_t home={};
  home.uri="/"; home.method=HTTP_GET; home.handler=handlePage;
  httpd_uri_t buffer={};
  buffer.uri="/dati"; buffer.method=HTTP_GET; buffer.handler=handleData;
  httpd_uri_t commandRoute={};
  commandRoute.uri="/comando"; commandRoute.method=HTTP_POST; commandRoute.handler=handleCommand;
  if (httpd_register_uri_handler(webServer,&commandRoute)!=ESP_OK ||
      httpd_register_uri_handler(webServer,&home)!=ESP_OK ||
      httpd_register_uri_handler(webServer,&buffer)!=ESP_OK) {
    httpd_stop(webServer);
    return false;
  }
  Serial.printf("Wi-Fi | %s | http://192.168.4.1/\n",NETWORK_NAME);
  return true;
}

void setup() {
  pinMode(BUZZER_PIN,OUTPUT);
  digitalWrite(BUZZER_PIN,LOW);
  Serial.begin(115200);
  if (SERIAL_ONLY) return;
  disableServos();
  loadCenters();
  writeColor();
  for (int i = 0; i < 6; ++i) {
    delay(500);
    Serial.println("SIDEREUS - SERIAL OK");
  }
  pinMode(SD_CS_PIN,OUTPUT);
  digitalWrite(SD_CS_PIN,HIGH);
  pinMode(IMU_CS,OUTPUT);
  digitalWrite(IMU_CS,HIGH);
  Serial.println("[1/5] Starting SPI");
  SPI.begin(IMU_SCK,IMU_MISO,IMU_MOSI,IMU_CS);
  Serial.println("[2/5] Starting I2C");
  Wire.begin(BMP_SDA_PIN,BMP_SCL_PIN,100000);
  Wire.setTimeOut(25);
  delay(500);
  startTest();
  dashboardActive = startNetwork();
  if (dashboardActive) publishData(millis());
  else {
    WiFi.mode(WIFI_OFF);
    Serial.println("Wi-Fi or HTTP startup failed. USB diagnostics active.");
  }
}

void loop() {
  static uint32_t tSPI = 0, tI2C = 0, lastPrintMs = 0;
  if (SERIAL_ONLY) {
    Serial.printf("SIDEREUS - SERIAL OK | %lu ms\n", (unsigned long)millis());
    delay(500);
    return;
  }
  for (int i = 0; i < 32 && Serial.available() > 0; ++i) {
    int c = Serial.read();
    if (c=='c' || c=='C') calibrateSensors();
    if (c=='b' || c=='B') retryBMPOnly();
    if (c=='r' || c=='R') startTest();
  }
  uint32_t nowMs = millis();
  processCommands(nowMs);
  receiveGPS(nowMs);
  if (nowMs-tSPI >= 5) {
    tSPI = nowMs;
    if (imuOk) updateIMU(nowMs);
    updateTilt(nowMs);
  }
  updateServos(nowMs);
  if (!bmpOk && waitingForNVM) pollNVM(nowMs);
  if (bmpOk && nowMs-tI2C >= 20) { tI2C = nowMs; updateBMP(nowMs); }
  static uint32_t tWeb = 0;
  if (dashboardActive && nowMs-tWeb >= WEB_INTERVAL_MS) {
    tWeb = nowMs;
    publishData(nowMs);
  }
  if (nowMs-lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = nowMs;
    if (Serial) printReadings(nowMs);
  }
  delay(1);
}
