// ===== SPACE_RP 16 Sensor =====
// ไลบรารีหุ่นเดินตามเส้น / RoboTracer 16 เซนเซอร์ สำหรับบอร์ด Space-RP (RP2350)
// รูปแบบคำสั่งเหมือน SPACE_S_16_Sensor.h
//
// มอเตอร์ ปุ่ม และไฟ อยู่ใน SPACE_RP_Board.h:
//   Motor1, Motor2, Motor, Move, MotorStop, OK, MODE, LED_ON, LED_OFF, Blink ฯลฯ

#pragma once

#include "SPACE_RP_Board.h"
#include <EEPROM.h>

/* ================== ขาที่ใช้ ================== */
// แผงเซนเซอร์ 16 ช่อง (CD74HC4067) ต่อตามตัวอย่าง 5_ReadSensor16CH ของบอร์ด
#define MUX_S0 D24
#define MUX_S1 D23
#define MUX_S2 D22
#define MUX_S3 D21
#define MUX_SIG A3

#define SWA_PIN OK_PIN   // ปุ่ม A = OK
#define SWB_PIN MODE_PIN // ปุ่ม B = MODE

#define NUM_SENSORS 16
#define EEPROM_SIZE 1024

/* ================== GLOBAL ================== */
uint16_t MinValue[NUM_SENSORS];
uint16_t MaxValue[NUM_SENSORS];
uint16_t F[NUM_SENSORS];

uint16_t MinValueC[2];
uint16_t MaxValueC[2];
uint16_t C[2];

int BUZZER_PIN = -1; // -1 = ไม่มีลำโพง ใช้ไฟบนบอร์ดกะพริบแทน (ดู SetBuzzer)
int Dist = -1;       // -1 = ไม่มีเซนเซอร์ระยะ (ดู SetDistance)

int LastError;
uint16_t Ref = 500; // ค่าแสงที่ถือว่าเจอเส้น (uint16_t ให้ตรงกับ F[])
uint16_t RefC = 900;
int volumesound = 2700;
uint8_t F_PIN[NUM_SENSORS] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
uint8_t C_PIN[2] = {A0, A1}; // เซนเซอร์ข้าง (marker) ดู SetSensorCPin
int LCh, LTurnSpdL, LTurnSpdR, TurnDelayL;
int RCh, RTurnSpdL, RTurnSpdR, TurnDelayR;
int LeftBaseSpeed, RightBaseSpeed, BackLeftBaseSpeed, BackRightBaseSpeed;
int LineColor = 0;
int LineColorC = 0;
int MaxSpeed = 100;
int MinSpeed = -25;
int ModePidStatus = 0;
int sensor_L = 0;
int sensor_R = 15;
unsigned char dottedline = 0; // ตรวจเส้นประ (1 = ใช่)
int FRONT_MIN = 500;
int FRONT_MAX = 900;
int CENTER_MIN = 200;
int CENTER_MAX = 900;
unsigned int MuxDelayUs = 20; // เวลารอ MUX ต่อช่อง (us)

void SetMuxDelay(unsigned int us) {
  MuxDelayUs = us;
}

/* ================== เสียง / ไฟ ================== */
// ไม่มีลำโพง (BUZZER_PIN = -1) -> ไฟ LED ทั้งสองดวงติดแทนเสียง
unsigned long BuzzLedStart = 0, BuzzLedTime = 0; // BuzzLedTime = 0 -> ไม่ต้องดับเอง

// ดับไฟเมื่อครบเวลา (Read() เรียกให้ทุกรอบ จึงไม่ block ตอนวิ่ง)
void BuzzUpdate() {
  if (BuzzLedTime && millis() - BuzzLedStart >= BuzzLedTime) {
    BuzzLedTime = 0;
    LED_OFF();
  }
}

// ส่งเสียงแบบไม่ block, ms = 0 -> ดังค้างจนกว่าจะ BuzzOff()
void BuzzTone(int freq, unsigned long ms = 0) {
  if (BUZZER_PIN >= 0) {
    tone(BUZZER_PIN, freq, ms);
    return;
  }
  LED_ON();
  BuzzLedStart = millis();
  BuzzLedTime = ms;
}

void BuzzOff() {
  if (BUZZER_PIN >= 0) {
    noTone(BUZZER_PIN);
    return;
  }
  BuzzLedTime = 0;
  LED_OFF();
}

// ต่อลำโพงเพิ่ม เช่น SetBuzzer(A2); เรียกก่อน RobotSetup() ได้
void SetBuzzer(int pin) {
  BuzzOff();
  BUZZER_PIN = pin;
  if (pin >= 0)
    pinMode(pin, OUTPUT);
}

#include "SPACE_RP_PID.h" // ModeSpdPID, Dottedline, readPosition, PID, SerialPosition

void BeepBeep() {
  BuzzTone(2000, 80);
  delay(100);
  BuzzUpdate();
  BuzzTone(1000, 80);
  delay(100);
  BuzzUpdate();
  BuzzTone(2000, 150);
  delay(150);
  BuzzOff();
}

void RobotSetup() {
  SpaceRP::begin(); // มอเตอร์ ปุ่ม ไฟ
  Serial.begin(115200);
  Serial.println("Robot Ready");
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  analogReadResolution(10); // 0-1023 เหมือน SPACE_S
  EEPROM.begin(EEPROM_SIZE);
  BeepBeep();
}

// เขียน EEPROM ลง flash จริง (RP2350 ต้อง commit ไม่งั้นปิดเครื่องแล้วหาย) เรียกตอนหุ่นหยุดเท่านั้น
void EEPROMCommit(const char *msg) {
  MotorStop();
  Serial.println(EEPROM.commit() ? msg : "EEPROM save FAILED");
}

void Beep(int delayb) {
  BuzzTone(volumesound, delayb);
  delay(delayb);
  BuzzOff();
}
void BZON() {
  BuzzTone(volumesound);
}
void BZOFF() {
  BuzzOff();
}

void SetValueLine(int x) {
  Ref = x;
}
void SetValueLineC(int x) {
  RefC = x;
}

void clampSensorValueF(int x, int y) {
  FRONT_MIN = x;
  FRONT_MAX = y;
}

void clampSensorValueC(int x, int y) {
  CENTER_MIN = x;
  CENTER_MAX = y;
}

// ขาเซนเซอร์ระยะ (ดิจิทัล เจอวัตถุ = 0) เช่น SetDistance(A2);
void SetDistance(int x) {
  Dist = x;
  if (x >= 0)
    pinMode(x, INPUT);
}

// ขาเซนเซอร์ข้าง C[0], C[1] เลือกได้จาก A0, A1, A2
void SetSensorCPin(int c0, int c1) {
  C_PIN[0] = c0;
  C_PIN[1] = c1;
}

// แผงเซนเซอร์ติดกลับด้าน (F[0] อยู่ขวา) ใส่ 1, ปกติ F[0] = ซ้ายสุด ใส่ 0
void SetSensorReverse(int rev) {
  for (int i = 0; i < NUM_SENSORS; i++)
    F_PIN[i] = rev ? NUM_SENSORS - 1 - i : i;
}

void SetTrackLineCh(int sl, int sr) {
  sensor_L = sl;
  sensor_R = sr;
}

// analog(0-3) = A0-A3 (A3 ใช้กับแผง 16 เซนเซอร์อยู่แล้ว)
int analog(int __ch) {
  if (__ch < 0 || __ch > 3)
    return 0;
  return analogRead(A0 + __ch);
}

int digital(int __ch) {
  return digitalRead(__ch);
}

void SW_A() {
  MotorStop();
  while (1) {
    if (digitalRead(SWA_PIN) == PRESS) {
      break;
    }
  }
  delay(200);
}

void SW_B() {
  MotorStop();
  while (1) {
    if (digitalRead(SWB_PIN) == PRESS) {
      break;
    }
  }
  delay(200);
}

int SW_A_PRESS() {
  if (digitalRead(SWA_PIN) == PRESS)
    return PRESS;
  else {
    return 1;
  }
}

int SW_B_PRESS() {
  if (digitalRead(SWB_PIN) == PRESS)
    return PRESS;
  else {
    return 1;
  }
}

void SensorValue(uint16_t minF0, uint16_t minF1, uint16_t minF2, uint16_t minF3, uint16_t minF4, uint16_t minF5, uint16_t minF6, uint16_t minF7, uint16_t minF8, uint16_t minF9, uint16_t minF10, uint16_t minF11, uint16_t minF12, uint16_t minF13, uint16_t minF14, uint16_t minF15, uint16_t maxF0, uint16_t maxF1, uint16_t maxF2, uint16_t maxF3,
                 uint16_t maxF4, uint16_t maxF5, uint16_t maxF6, uint16_t maxF7, uint16_t maxF8, uint16_t maxF9, uint16_t maxF10, uint16_t maxF11, uint16_t maxF12, uint16_t maxF13, uint16_t maxF14, uint16_t maxF15) {
  MinValue[0] = minF0;
  MinValue[1] = minF1;
  MinValue[2] = minF2;
  MinValue[3] = minF3;
  MinValue[4] = minF4;
  MinValue[5] = minF5;
  MinValue[6] = minF6;
  MinValue[7] = minF7;
  MinValue[8] = minF8;
  MinValue[9] = minF9;
  MinValue[10] = minF10;
  MinValue[11] = minF11;
  MinValue[12] = minF12;
  MinValue[13] = minF13;
  MinValue[14] = minF14;
  MinValue[15] = minF15;

  MaxValue[0] = maxF0;
  MaxValue[1] = maxF1;
  MaxValue[2] = maxF2;
  MaxValue[3] = maxF3;
  MaxValue[4] = maxF4;
  MaxValue[5] = maxF5;
  MaxValue[6] = maxF6;
  MaxValue[7] = maxF7;
  MaxValue[8] = maxF8;
  MaxValue[9] = maxF9;
  MaxValue[10] = maxF10;
  MaxValue[11] = maxF11;
  MaxValue[12] = maxF12;
  MaxValue[13] = maxF13;
  MaxValue[14] = maxF14;
  MaxValue[15] = maxF15;
}

int analog16(int channel) {
  digitalWrite(MUX_S0, channel & 0x01);
  digitalWrite(MUX_S1, channel & 0x02);
  digitalWrite(MUX_S2, channel & 0x04);
  digitalWrite(MUX_S3, channel & 0x08);
  delayMicroseconds(MuxDelayUs); // รอ MUX สลับช่อง (ถ้าค่าเพี้ยน/กระโดด ให้เพิ่มด้วย SetMuxDelay())
  int val = analogRead(MUX_SIG);
  return val;
}

void Read() {
  BuzzUpdate();
  for (int _sensor = 0; _sensor < NUM_SENSORS; _sensor++) {
    F[_sensor] = analog16(F_PIN[_sensor]);
  }
}

void ReadC() {
  for (int _sensor = 0; _sensor < 2; _sensor++) {
    C[_sensor] = analogRead(C_PIN[_sensor]);
  }
}

void ReadCalibrate() {
  Read();
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (MaxValue[i] <= MinValue[i]) { // ยังไม่ได้คาลิเบรต กัน map() หารด้วยศูนย์
      F[i] = 0;
      continue;
    }
    F[i] = constrain(F[i], MinValue[i], MaxValue[i]);
    int x;
    if (LineColor == 0)
      x = map(F[i], MinValue[i], MaxValue[i], 1000, 0);
    else
      x = map(F[i], MinValue[i], MaxValue[i], 0, 1000);
    if (x < FRONT_MIN)
      x = 0;
    if (x > FRONT_MAX)
      x = 1000;

    F[i] = x;
  }
}

void ReadCalibrateC() {
  ReadC();
  for (int i = 0; i < 2; i++) {
    if (MaxValueC[i] <= MinValueC[i]) { // ยังไม่ได้คาลิเบรต กัน map() หารด้วยศูนย์
      C[i] = 0;
      continue;
    }
    C[i] = constrain(C[i], MinValueC[i], MaxValueC[i]);
    int x;
    if (LineColorC == 0)
      x = map(C[i], MinValueC[i], MaxValueC[i], 1000, 0);
    else
      x = map(C[i], MinValueC[i], MaxValueC[i], 0, 1000);
    if (x < CENTER_MIN)
      x = 0;
    if (x > CENTER_MAX)
      x = 1000;
    C[i] = x;
  }
}

int md_sensorC(int ch) {
  return (MinValueC[ch] + MaxValueC[ch]) / 2;
}

void TurnSpeedLeft(int Ch, int l, int r, int de) {
  LCh = Ch;
  LTurnSpdL = l;
  LTurnSpdR = r;
  TurnDelayL = de;
}

void TurnSpeedRight(int Ch, int l, int r, int de) {
  RCh = Ch;
  RTurnSpdL = l;
  RTurnSpdR = r;
  TurnDelayR = de;
}

void TrackLineColor(int Col) {
  LineColor = Col;
}

void TrackLineColorC(int Col) {
  LineColorC = Col;
}

#define EEPROM_FLAG_ADDR 100
#define EEPROM_FLAG_C_ADDR 101                // flag ของเซนเซอร์ C
#define EEPROM_DATA_START 0                   // จุดเริ่มเก็บ Min/Max (F: 0-63)
#define EEPROM_DATA_C_START (NUM_SENSORS * 4) // จุดเริ่มเก็บ Min/Max ของ C (64-71)

void WriteEEPROM() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    // กันค่าผิดพลาด
    if (MinValue[i] > 1023)
      MinValue[i] = 1023;
    if (MaxValue[i] > 1023)
      MaxValue[i] = 1023;

    int addr = EEPROM_DATA_START + (i * 4); // 1 sensor = 4 bytes

    EEPROM.put(addr, (uint16_t)MinValue[i]);     // 2 bytes
    EEPROM.put(addr + 2, (uint16_t)MaxValue[i]); // 2 bytes
  }

  // เก็บค่า C
  for (int i = 0; i < 2; i++) {
    if (MinValueC[i] > 1023)
      MinValueC[i] = 1023;
    if (MaxValueC[i] > 1023)
      MaxValueC[i] = 1023;

    int addr = EEPROM_DATA_C_START + (i * 4);

    EEPROM.put(addr, (uint16_t)MinValueC[i]);
    EEPROM.put(addr + 2, (uint16_t)MaxValueC[i]);
  }

  EEPROM.write(EEPROM_FLAG_ADDR, 0xAA);   // flag ว่าคาลิเบรตแล้ว
  EEPROM.write(EEPROM_FLAG_C_ADDR, 0xAA); // flag ว่าคาลิเบรต C แล้ว
  EEPROMCommit("Calibrate complete (uint16_t saved)");
}
void CalibrateSensor(int pauseTime, int samples) {
  for (int i = 0; i < NUM_SENSORS; i++) {
    MinValue[i] = 1000;
    MaxValue[i] = 0;
  }
  for (int i = 0; i < 2; i++) {
    MinValueC[i] = 1000;
    MaxValueC[i] = 0;
  }
  for (int startSamp = 0; startSamp <= samples; startSamp++) {
    Read();
    ReadC();
    for (int i = 0; i < NUM_SENSORS; i++) {
      MinValue[i] = (F[i] <= MinValue[i] ? F[i] : MinValue[i]);
      MaxValue[i] = (F[i] >= MaxValue[i] ? F[i] : MaxValue[i]);
    }
    for (int i = 0; i < 2; i++) {
      MinValueC[i] = (C[i] <= MinValueC[i] ? C[i] : MinValueC[i]);
      MaxValueC[i] = (C[i] >= MaxValueC[i] ? C[i] : MaxValueC[i]);
    }
    delay(pauseTime);
  }
  for (int i = 0; i < NUM_SENSORS; i++) {
    MinValue[i] += 10;
    MaxValue[i] = (MaxValue[i] > 40) ? MaxValue[i] - 40 : 0; // กัน uint16_t ติดลบ
  }
  for (int i = 0; i < 2; i++) {
    MinValueC[i] += 10;
    MaxValueC[i] = (MaxValueC[i] > 40) ? MaxValueC[i] - 40 : 0; // กัน uint16_t ติดลบ
  }
}

void CalibrateSensorC(int pauseTime, int samples) {
  for (int i = 0; i < 2; i++) {
    MinValueC[i] = 1000;
    MaxValueC[i] = 0;
  }
  for (int startSamp = 0; startSamp <= samples; startSamp++) {
    ReadC();
    for (int i = 0; i < 2; i++) {
      MinValueC[i] = (C[i] <= MinValueC[i] ? C[i] : MinValueC[i]);
      MaxValueC[i] = (C[i] >= MaxValueC[i] ? C[i] : MaxValueC[i]);
    }
    delay(pauseTime);
  }
  for (int i = 0; i < 2; i++) {
    MinValueC[i] += 10;
    MaxValueC[i] = (MaxValueC[i] > 40) ? MaxValueC[i] - 40 : 0; // กัน uint16_t ติดลบ
  }
}

void PrintSensorValueC() {
  Serial.print("SensorValueC (");
  for (int i = 0; i < 2; i++) {
    Serial.print(MinValueC[i]);
    Serial.print(",");
  }
  for (int i = 0; i < 2; i++) {
    Serial.print(MaxValueC[i]);
    if (i < 1)
      Serial.print(",");
    else
      Serial.println(");");
  }
}

void ReadEEPROM() {
  if (EEPROM.read(EEPROM_FLAG_ADDR) != 0xAA) {
    Serial.println(F("EEPROM not calibrated"));
    return;
  }

  for (int i = 0; i < NUM_SENSORS; i++) {
    int addr = EEPROM_DATA_START + (i * 4);

    EEPROM.get(addr, MinValue[i]);
    EEPROM.get(addr + 2, MaxValue[i]);
  }

  // แสดงผลทาง Serial
  Serial.println("Load EEPROM");
  Serial.println("  ");
  Serial.print("SensorValue (");
  // MinValue
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(MinValue[i]);
    if (i < NUM_SENSORS - 1)
      Serial.print(",");
    else
      Serial.print(",");
  }
  // MaxValue
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(MaxValue[i]);
    if (i < NUM_SENSORS - 1)
      Serial.print(",");
    else
      Serial.println(");");
  }

  // โหลดค่า C
  if (EEPROM.read(EEPROM_FLAG_C_ADDR) != 0xAA) {
    Serial.println(F("EEPROM C not calibrated"));
    return;
  }

  for (int i = 0; i < 2; i++) {
    int addr = EEPROM_DATA_C_START + (i * 4);

    EEPROM.get(addr, MinValueC[i]);
    EEPROM.get(addr + 2, MaxValueC[i]);
  }
  PrintSensorValueC();
}

void CaliberateRobotSensor() {
  Serial.println("Press SW_A to start caribrate Front Sensor");
  SW_A();
  Serial.println("Caribrating");
  delay(500);
  CalibrateSensor(20, 200);
  BeepBeep();
  delay(500);
  Serial.println("Press SW_A to start caribrate Center Sensor");
  SW_A();
  Serial.println("Caribrating");
  delay(500);
  CalibrateSensorC(20, 200);
  BeepBeep();
  delay(500);
  Serial.println("Finish");
  Serial.println("  ");
  Serial.print("SensorValue (");
  // MinValue
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(MinValue[i]);
    if (i < NUM_SENSORS - 1)
      Serial.print(",");
    else
      Serial.print(",");
  }
  // MaxValue
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(MaxValue[i]);
    if (i < NUM_SENSORS - 1)
      Serial.print(",");
    else
      Serial.println(");");
  }
  PrintSensorValueC();
  WriteEEPROM();
  //   while (1)
  //     ;
}
void SerialSensor() {
  while (1) {
    Read();
    ReadC();
    Serial.print("F\t");
    for (int _serialF = 0; _serialF < NUM_SENSORS; _serialF++) {
      Serial.print(F[_serialF]);
      Serial.print("\t");
    }
    Serial.print("| C\t");
    for (int _serialC = 0; _serialC < 2; _serialC++) {
      Serial.print(C[_serialC]);
      Serial.print("\t");
    }
    Serial.println("");
    delay(50);
  }
}

void SerialCalibrateSensor() {
  while (1) {
    ReadCalibrate();
    ReadCalibrateC();
    Serial.print("F\t");
    for (int _serialF = 0; _serialF < NUM_SENSORS; _serialF++) {
      Serial.print(F[_serialF]);
      Serial.print("\t");
    }
    Serial.print("| C\t");
    for (int _serialC = 0; _serialC < 2; _serialC++) {
      Serial.print(C[_serialC]);
      Serial.print("\t");
    }
    Serial.println("");
    delay(100);
  }
}

// SW() : กด A = calibrate, กด B กี่ครั้งก็ได้ แล้วรอ SW_TIMEOUT ms -> คืนค่าจำนวนครั้งที่กด B
// เช่น  SW();  แล้วใช้ switch (Mode)  หรือ  int m = SW();
#define SW_TIMEOUT 1000
int Mode = 0; // จำนวนครั้งที่กด B ล่าสุด (SW() ตั้งค่าให้อัตโนมัติ ใช้ใน Mission ได้เลย)
int SW() {
  MotorStop();
  int count = 0;
  unsigned long lastPress = 0;

  while (1) {
    if (SW_B_PRESS() == PRESS) {
      delay(20); // debounce
      while (SW_B_PRESS() == PRESS)
        ; // รอปล่อย
      delay(20);
      count++;
      Beep(50); // บี๊บ 1 ครั้งต่อการกด 1 ครั้ง
      Serial.print("B x");
      Serial.println(count);
      lastPress = millis();
    }

    // กด B แล้วไม่กดเพิ่มภายใน SW_TIMEOUT -> จบ คืนค่าจำนวนครั้ง
    if (count > 0 && millis() - lastPress > SW_TIMEOUT) {
      Mode = count;
      Serial.print("Mode = ");
      Serial.println(count);
      return count;
    }

    if (count == 0 && SW_A_PRESS() == PRESS) {
      delay(20); // debounce
      BeepBeep();
      while (SW_A_PRESS() == PRESS)
        ;                      // รอปล่อย
      CaliberateRobotSensor(); // calibrate ครั้งเดียว
      BeepBeep();
    }
  }
}

void TurnLeft() {
  Motor(-LTurnSpdL, LTurnSpdR);
  delay(TurnDelayL);
  while (1) {
    Motor(-LTurnSpdL, LTurnSpdR);
    ReadCalibrate();
    if (F[LCh] >= Ref) {
      MotorStop();
      break;
    }
  }
}

void TurnRight() {
  Motor(RTurnSpdL, -RTurnSpdR);
  delay(TurnDelayR);
  while (1) {
    Motor(RTurnSpdL, -RTurnSpdR);
    ReadCalibrate();
    if (F[RCh] >= Ref) {
      MotorStop();
      break;
    }
  }
}

void TrackSelect(int spd, char x) {
  if (x == 's') {
    MotorStop();
    Beep(50);
  } else if (x == 'p') {
    BZON();
    Motor(spd, spd);
    delay(5);
    while (1) {
      ReadCalibrate();
      if (F[4] < Ref && F[11] < Ref) {
        BZOFF();
        delay(50);
        break;
      }
      Motor(spd, spd);
    }
  } else if (x == 'l') {
    while (1) {
      BZON();
      Motor(spd / 2, spd / 2);
      ReadCalibrate();
      if (F[4] < Ref && F[11] < Ref) {
        BZOFF();
        break;
      }
    }
    TurnLeft();
  } else if (x == 'r') {
    while (1) {
      BZON();
      Motor(spd / 2, spd / 2);
      ReadCalibrate();
      if (F[4] < Ref && F[11] < Ref) {
        BZOFF();
        break;
      }
    }
    TurnRight();
  } else if (x == 'f') {
    Motor(spd, spd);
    Beep(30);
  }
}

void TrackCrossL(int Speed, float Kp, float Kd, char select) {
  BaseSpeed = Speed;
  InitialSpeed(); // คำนวณ LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  while (1) {
    ReadCalibrate();
    if (F[4] >= Ref && F[7] >= Ref) {
      break;
    }
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);
  }
  TrackSelect(Speed, select);
}

void TrackCrossR(int Speed, float Kp, float Kd, char select) {
  BaseSpeed = Speed;
  InitialSpeed(); // คำนวณ LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  while (1) {
    ReadCalibrate();
    if (F[8] >= Ref && F[11] >= Ref) {
      break;
    }
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);
  }
  TrackSelect(Speed, select);
}

void TrackCrossC(int Speed, float Kp, float Kd, char select) {
  BaseSpeed = Speed;
  InitialSpeed(); // คำนวณ LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  while (1) {
    ReadCalibrate();
    if (F[5] >= Ref && F[10] >= Ref) {
      break;
    }
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);
  }
  TrackSelect(Speed, select);
}

void TrackCross(int Speed, float Kp, float Kd, char select) {
  BaseSpeed = Speed;
  InitialSpeed(); // คำนวณ LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  while (1) {
    ReadCalibrate();
    if ((F[4] >= Ref && F[7] >= Ref) || (F[5] >= Ref && F[10] >= Ref) || (F[8] >= Ref && F[11] >= Ref)) {
      break;
    }
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);
  }
  TrackSelect(Speed, select);
}

void TrackTime(int Speed, float Kp, float Kd, int TotalTime) {
  BaseSpeed = Speed;
  InitialSpeed(); // คำนวณ LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  unsigned long StartTime = millis();
  unsigned long EndTime = StartTime + TotalTime;
  while (millis() <= EndTime) {
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);
  }
}

// ยังไม่ได้ SetDistance() -> ไม่วิ่ง (ไม่งั้นจะวิ่งไม่หยุด)
bool NoDistance() {
  if (Dist >= 0)
    return false;
  MotorStop();
  Serial.println("Please SetDistance(pin) first");
  return true;
}

void TrackDistance(int Speed, float Kp, float Kd) {
  if (NoDistance())
    return;
  BaseSpeed = Speed;
  InitialSpeed(); // คำนวณ LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  while (1) {
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);
    if (digitalRead(Dist) == 0) {
      MotorStop();
      Beep(10);
      break;
    }
  }
}
void TrackDistanceUntilObstacle(int Speed, float Kp, float Kd) {
  if (NoDistance())
    return;
  BaseSpeed = Speed;
  InitialSpeed(); // คำนวณ LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  while (1) {
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);
    if (digitalRead(Dist) == 0) {
      MotorStop();
      Beep(10);

      // รอให้วัตถุหายไป โดยเช็กทุก 100 ms
      while (digitalRead(Dist) == 0) {
        Beep(100);
        delay(50);
      }

      break;
    }
  }
}

#include "SPACE_RP_RoboTracer.h" // RoboTracer, RoboTracerSegment, SerialMarker
#include "SPACE_RP_PathLearn.h"  // PathMapping, PathFastRun, PathPrint
