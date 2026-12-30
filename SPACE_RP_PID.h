// ===== PID / Line Tracking =====
// ใช้ตัวแปรและฟังก์ชันจาก SPACE_RP.h (F, ReadCalibrate, Motor ฯลฯ)
// ถูก include จาก SPACE_RP.h ไม่ต้อง include เองใน sketch

#pragma once

void ReadCalibrate();                                         // ประกาศไว้ล่วงหน้า (ตัวจริงอยู่ใน SPACE_RP.h)
void ReadCalibrateC();                                        // ประกาศไว้ล่วงหน้า (ตัวจริงอยู่ใน SPACE_RP.h)
void ReadC();                                                 // ประกาศไว้ล่วงหน้า (ตัวจริงอยู่ใน SPACE_RP.h)
int md_sensorC(int ch);                                       // ประกาศไว้ล่วงหน้า (ตัวจริงอยู่ใน SPACE_RP.h)
void TrackTime(int Speed, float Kp, float Kd, int TotalTime); // ประกาศไว้ล่วงหน้า (ตัวจริงอยู่ใน SPACE_RP.h)

/* ================== ตารางความเร็ว / KP KD ================== */
#define SPD_10 0
#define SPD_20 1
#define SPD_30 2
#define SPD_40 3
#define SPD_50 4
#define SPD_60 5
#define SPD_70 6
#define SPD_80 7
#define SPD_90 8
#define SPD_100 9

int BaseSpeed;
float PID_KP, PID_KD;
int L[10], R[10];   // ชดเชยความเร็ว เดินหน้า
int BL[10], BR[10]; // ชดเชยความเร็ว ถอยหลัง
float KP[10], KD[10];

void setBalanceSpeed(int ch, int spdL, int spdR) {
  L[ch] = spdL;
  R[ch] = spdR;
}

void setBalanceBackSpeed(int ch, int spdL, int spdR) {
  BL[ch] = spdL;
  BR[ch] = spdR;
}

void setKpKd(int ch, float kp, float kd) {
  KP[ch] = kp;
  KD[ch] = kd;
}

// เลือกแถวของตารางตาม BaseSpeed: 1-10 -> SPD_10, 11-20 -> SPD_20, ... เกิน 90 -> SPD_100
void InitialSpeed() {
  int i = constrain((BaseSpeed + 9) / 10 - 1, SPD_10, SPD_100);
  LeftBaseSpeed = BaseSpeed + L[i];
  RightBaseSpeed = BaseSpeed + R[i];
  BackLeftBaseSpeed = BaseSpeed + BL[i];
  BackRightBaseSpeed = BaseSpeed + BR[i];
  PID_KP = KP[i];
  PID_KD = KD[i];
}

void ModeSpdPID(int moD, int maX, int miN) {
  ModePidStatus = moD;
  MaxSpeed = maX;
  MinSpeed = miN;
}

void Dottedline(int Dot) {
  dottedline = Dot;
}

int readPosition(int Track, int noise) {
  static int last_value = 0;
  bool online = false;
  unsigned long avg = 0; // ผลรวม (ค่า x ตำแหน่ง) — ยังไม่คูณ 1000
  unsigned int sum = 0;
  ReadCalibrate();
  const uint8_t L = sensor_L, R = sensor_R; // อ่าน global ครั้งเดียว
  for (uint8_t i = L; i <= R; i++) {
    int values = F[i]; // F หลังคาลิเบรตอยู่ในช่วง 0-1000
    if (values > Track) {
      online = true;
    }
    if (values > noise) {
      avg += (unsigned int)values * i; // ≤ 1000*15 = 15000 → คูณ 16 บิต ไม่ต้องใช้ long
      sum += values;
    }
  }
  if (!online || sum == 0) { // sum == 0 กันหารด้วยศูนย์ (กรณี Track < noise)
    if (dottedline) {
      return last_value;
    }
    if (last_value < 7500) { // หลุดเส้น: ดูว่าครั้งสุดท้ายอยู่ฝั่งไหนของกึ่งกลาง (0-15000)
      return 0;
    } else {
      return 15000;
    }
  }
  last_value = (avg * 1000UL) / sum; // คูณ 1000 ครั้งเดียวตอนท้าย (สูงสุด ~240M ยังพอใน unsigned long)
  return last_value;
}

/* ---------- คาบเวลาของ PID ---------- */
// Kd คูณกับผลต่าง Error ต่อรอบ -> ค่า Kd ที่จูนไว้ใช้ได้เฉพาะเวลาต่อรอบนั้น
// RP2350 วนเร็วกว่าบอร์ด AVR มาก จึงล็อกให้ทุกรอบห่างเท่ากัน (2000 us เป็นค่าประมาณของ SPACE_S)
// ลดค่านี้ = ตอบสนองไวขึ้น แต่ต้องจูน Kd เพิ่มขึ้นตามสัดส่วน, 0 = วิ่งเต็มความเร็ว
unsigned long PidPeriodUs = 2000;
unsigned long PidLast = 0;

void SetPidPeriod(unsigned long us) {
  PidPeriodUs = us;
}

void WaitPidPeriod() {
  while (micros() - PidLast < PidPeriodUs)
    ;
  PidLast = micros();
}

void PID(int SpeedL, int SpeedR, float Kp, float Kd) {
  WaitPidPeriod();
  int Pos = readPosition(250, 50);
  int Error = Pos - 7500;

  int PID_Value = (Kp * Error) + (Kd * (Error - LastError));
  LastError = Error;
  int LeftPower = SpeedL + PID_Value;
  int RightPower = SpeedR - PID_Value;
  switch (ModePidStatus) {
    case 0:
      if (LeftPower > MaxSpeed)
        LeftPower = MaxSpeed;
      if (LeftPower < 0)
        LeftPower = MinSpeed;
      if (RightPower > MaxSpeed)
        RightPower = MaxSpeed;
      if (RightPower < 0)
        RightPower = MinSpeed;
      break;
    case 1:
      if (LeftPower > MaxSpeed)
        LeftPower = MaxSpeed;
      if (LeftPower < MinSpeed)
        LeftPower = MinSpeed;
      if (RightPower > MaxSpeed)
        RightPower = MaxSpeed;
      if (RightPower < MinSpeed)
        RightPower = MinSpeed;
      break;
    case 2:
      if (LeftPower > LeftBaseSpeed)
        LeftPower = LeftBaseSpeed;
      if (LeftPower < -LeftBaseSpeed)
        LeftPower = -LeftBaseSpeed;
      if (RightPower > RightBaseSpeed)
        RightPower = RightBaseSpeed;
      if (RightPower < -RightBaseSpeed)
        RightPower = -RightBaseSpeed;
      break;
    case 3:
      if (LeftPower > MaxSpeed)
        LeftPower = MaxSpeed;
      if (LeftPower < 0)
        LeftPower = -SpeedL;
      if (RightPower > MaxSpeed)
        RightPower = MaxSpeed;
      if (RightPower < 0)
        RightPower = -SpeedR;
      break;
    default:
      if (LeftPower > MaxSpeed)
        LeftPower = MaxSpeed;
      if (LeftPower < 0)
        LeftPower = 0;
      if (RightPower > MaxSpeed)
        RightPower = MaxSpeed;
      if (RightPower < 0)
        RightPower = 0;
  }
  Motor(LeftPower, RightPower);
}

void SerialPosition() {
  while (1) {
    int Pos = readPosition(250, 50);
    int Error_F = Pos - (NUM_SENSORS - 1) * 1000 / 2;
    Serial.print("Pos = ");
    Serial.print(Pos);
    Serial.print("                  Error = ");
    Serial.println(Error_F);
    delay(50);
  }
}
