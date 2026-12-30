// ===== Time-based Path Learning (เรียนรู้สนามด้วยเวลา) สำหรับ Space-RP =====
// ไม่มี Gyro / Encoder -> ใช้เวลา millis() + ความเร็วที่สั่ง แทนระยะทาง
//
// ถูก include ท้าย SPACE_RP.h ไม่ต้อง include เองใน sketch
//
// ขั้นตอน:
//   1) PathMapping(40, Kp, Kd, 2, 200);   วิ่งช้า ความเร็วคงที่ จำแต่ละเซกเมนต์ แล้วเก็บลง EEPROM ให้เอง
//   2) PathPrint();                       ดูผลที่ Serial Monitor (115200)
//   3) PathFastRun(90, 60, 40, 2, 100);   วางแผนความเร็ว (PathPlan) แล้ววิ่งทำเวลา
//
// กติกา marker (ใช้ CheckMarker() ของ SPACE_RP_RoboTracer.h ซึ่งกรองจุดตัดให้แล้ว):
//   - marker ขวา  = Start / Goal  -> อันแรกเริ่มจับเวลาเซกเมนต์ 0, อันที่ target_Marker ปิดเซกเมนต์สุดท้าย
//   - marker ซ้าย = จุดเปลี่ยนความโค้ง -> ปิดเซกเมนต์ปัจจุบัน เริ่มเซกเมนต์ใหม่
//
// หน่วยที่ใช้ (ให้ตรงกับไลบรารีเดิม):
//   - ความเร็ว = % (0-100) เหมือน Motor() / BaseSpeed  (Motor() แปลงเป็น PWM 0-255 ให้เอง)
//   - Line Error = -100 (ซ้ายสุด) ... 0 (กลาง) ... +100 (ขวาสุด) แปลงจาก LastError (-7500..7500) ของ PID()

#pragma once

/* ================== โครงสร้างข้อมูล (96 bytes) ================== */
// duration ใช้ uint16_t (สูงสุด 65,535 ms = 65 วินาที ต่อเซกเมนต์ เกินพอ)
//   ถ้าใช้ unsigned long จะได้ 6 bytes x 24 = 144 bytes เกินงบ 100 bytes
#define PATH_MAX_SEG 24

struct Segment {
  uint16_t duration; // ระยะเวลาของเซกเมนต์ (ms) ตอนวิ่ง Mapping
  char type;         // 'S' = ทางตรง, 'L' = โค้งซ้าย, 'R' = โค้งขวา
  byte targetSpeed;  // หลัง Mapping = ค่าความโค้งเฉลี่ย |Error| (0-100)
                     // หลัง PathPlan() = ความเร็วเป้าหมาย % (0-100)
};

Segment PathSeg[PATH_MAX_SEG]; // 4 x 24 = 96 bytes
byte PathSegCount = 0;         // จำนวนเซกเมนต์ที่จำได้
byte PathMapSpeed = 0;         // ความเร็วตอน Mapping (ใช้แปลงเวลา -> ระยะทาง)
bool PathPlanned = false;      // true = targetSpeed เป็นความเร็วแล้ว (ไม่ใช่ค่าความโค้ง)
bool PathOverflow = false;     // true = marker เกิน 24 อัน ตอน Mapping
byte PathSafeSpeed = 30;       // ความเร็วปลอดภัย (ใช้ตอนหลงเซกเมนต์) PathPlan() ตั้งให้

/* ================== ค่าที่ปรับจูนได้ ================== */
int8_t PathDirSign = 1;          // 1 หรือ -1 : กลับทิศ Error ถ้าโค้งซ้ายแต่จำเป็น 'R'
byte PathCurveErr = 20;        // |Error| เฉลี่ย (0-100) เกินนี้ = โค้ง, ต่ำกว่า = ตรง
byte PathCurveErrMax = 50;       // |Error| เฉลี่ยเท่านี้ขึ้นไป = โค้งแคบสุด -> ใช้ความเร็วโค้งต่ำสุด
uint16_t PathNoiseMs = 50;       // เซกเมนต์สั้นกว่านี้ (ms) = marker หลอก -> ยุบรวม
uint16_t PathMinStraightMs = 250; // ทางตรงสั้นกว่านี้ (ms) เร่งไม่ทัน -> ใช้ความเร็วโค้ง
uint16_t PathBrakeMarginMs = 100; // เบรกเสร็จก่อนหมดเซกเมนต์อย่างน้อยกี่ ms (ตามโจทย์ ~100 ms)
byte PathDistScale = 100;        // % ปรับระยะที่คาด: เข้าโค้งแรงไป = ลด (เช่น 90), เบรกเร็วไป = เพิ่ม
byte PathGatePct = 50;           // เจอ marker ก่อน % นี้ของระยะที่คาด = marker หลอก ไม่นับ
byte PathLatePct = 160;          // เกิน % นี้ของระยะที่คาด ยังไม่เจอ marker = หลง -> ลดความเร็ว

// SetPathCurve(เกณฑ์โค้ง, เกณฑ์โค้งแคบสุด, กลับทิศ 1/-1);
void SetPathCurve(byte errThreshold, byte errMax, int8_t dirSign) {
  PathCurveErr = errThreshold;
  PathCurveErrMax = max(errMax, (byte)(errThreshold + 1)); // กันหารด้วยศูนย์ใน map()
  PathDirSign = dirSign >= 0 ? 1 : -1;
}

// SetPathFilter(ms marker หลอก, ms ทางตรงขั้นต่ำ);
void SetPathFilter(uint16_t noiseMs, uint16_t minStraightMs) {
  PathNoiseMs = noiseMs;
  PathMinStraightMs = minStraightMs;
}

// SetPathBrake(ms เผื่อก่อนหมดเซกเมนต์, % ปรับระยะ);
void SetPathBrake(uint16_t marginMs, byte distScalePct) {
  PathBrakeMarginMs = marginMs;
  PathDistScale = distScalePct;
}

// SetPathSync(% เร็วสุดที่ยอมรับ marker, % ช้าสุดก่อนถือว่าหลง);
void SetPathSync(byte gatePct, byte latePct) {
  PathGatePct = gatePct;
  PathLatePct = latePct;
}

/* ================== ฟังก์ชันช่วย ================== */
// Line Error -100..100 จาก LastError ของ PID() (-7500..7500)
// ต้องเรียกหลัง PID() เพราะ PID() เป็นตัวอ่านเซนเซอร์และอัปเดต LastError
int PathLineError() {
  int e = LastError / 75;
  return PathDirSign * constrain(e, -100, 100);
}

// ทดสอบทิศ Error: เข็นหุ่นด้วยมือ ให้เส้นอยู่ทางซ้ายของหุ่น ต้องได้ค่าติดลบ
// ถ้าได้ค่าบวก -> SetPathCurve(..., ..., -1);
void SerialPathError() {
  while (1) {
    int pos = readPosition(250, 50); // อ่านเซนเซอร์เหมือน PID() แต่ไม่ขับมอเตอร์
    LastError = pos - 7500;
    Serial.print(F("Line Error = "));
    Serial.println(PathLineError());
    delay(50);
  }
}

// ปิดเซกเมนต์: เก็บเวลา + ชนิด + ค่าความโค้ง (เก็บไว้ใน targetSpeed ชั่วคราวจนกว่าจะ PathPlan)
void PathCloseSegment(unsigned long dur, long sumSigned, unsigned long sumAbs, unsigned long n) {
  byte curv = n ? (byte)min(sumAbs / n, 100UL) : 0; // |Error| เฉลี่ย 0-100
  long avgSigned = n ? sumSigned / (long)n : 0;     // Error เฉลี่ยแบบมีเครื่องหมาย บอกทิศโค้ง
  char type = (curv < PathCurveErr) ? 'S' : (avgSigned < 0 ? 'L' : 'R');
  uint16_t d = (uint16_t)min(dur, 65535UL);

  if (PathSegCount >= PATH_MAX_SEG) {
    // marker เกิน 24 อัน -> รวมเข้าเซกเมนต์สุดท้าย และบังคับให้เป็นโค้งแคบสุด (ปลอดภัย)
    Segment &last = PathSeg[PATH_MAX_SEG - 1];
    last.duration = (uint16_t)min((unsigned long)last.duration + d, 65535UL);
    if (last.type == 'S')
      last.type = (type == 'S') ? 'L' : type;
    last.targetSpeed = 100;
    if (!PathOverflow)
      Serial.println(F("Path: > 24 segments, rest merged into last"));
    PathOverflow = true;
    return;
  }
  Segment &s = PathSeg[PathSegCount++];
  s.duration = d;
  s.type = type;
  s.targetSpeed = curv;
}

/* ================== EEPROM ================== */
// ต่อจากข้อมูลของ SPACE_RP_RoboTracer.h (int = 4 bytes ใช้ถึง address 704) -> เริ่มที่ 800
// ใช้ทั้งหมด 1 + 1 + 1 + 96 = 99 bytes (800-898)
#define PATH_EEPROM_FLAG 800
#define PATH_EEPROM_START 801

void PathSave() {
  int addr = PATH_EEPROM_START;
  EEPROM.write(addr++, PathMapSpeed);
  EEPROM.write(addr++, PathSegCount);
  for (byte i = 0; i < PathSegCount; i++) {
    EEPROM.put(addr, PathSeg[i]);
    addr += sizeof(Segment);
  }
  EEPROM.write(PATH_EEPROM_FLAG, 0xA5);
  EEPROMCommit("Path saved");
}

// คืน true = โหลดได้, false = ยังไม่เคย Mapping
bool PathLoad() {
  if (EEPROM.read(PATH_EEPROM_FLAG) != 0xA5) {
    Serial.println(F("Path: no EEPROM data"));
    return false;
  }
  int addr = PATH_EEPROM_START;
  PathMapSpeed = EEPROM.read(addr++);
  byte cnt = EEPROM.read(addr++); // แยกบรรทัด: min() เป็น macro จะเรียก addr++ ซ้ำ
  PathSegCount = min(cnt, (byte)PATH_MAX_SEG);
  for (byte i = 0; i < PathSegCount; i++) {
    EEPROM.get(addr, PathSeg[i]);
    addr += sizeof(Segment);
  }
  PathPlanned = false; // ข้อมูลใน EEPROM เป็นข้อมูลดิบ (ยังไม่วางแผน)
  Serial.println(F("Path loaded"));
  return true;
}

/* ================== 1) Mapping Mode ================== */
// วิ่งความเร็วคงที่ปลอดภัย จำเวลา + ชนิดของแต่ละเซกเมนต์ (คั่นด้วย marker ซ้าย)
// จบแล้วเก็บลง EEPROM อัตโนมัติ
// PathMapping(ความเร็ว %, Kp, Kd, จำนวน marker ขวาที่จะหยุด (ปกติ 2), เวลาวิ่งต่อหลัง Goal ms);
void PathMapping(int Speed, float Kp, float Kd, int target_Marker, int total_time) {
  BaseSpeed = Speed;
  InitialSpeed(); // LeftBaseSpeed / RightBaseSpeed จากตารางชดเชย
  PathMapSpeed = Speed;
  PathSegCount = 0;
  PathPlanned = false;
  PathOverflow = false;
  ResetMarker();

  int goal = 0;
  unsigned long segStart = 0;
  long sumSigned = 0;         // ผลรวม Error แบบมีเครื่องหมาย (บอกทิศโค้ง)
  unsigned long sumAbs = 0;   // ผลรวม |Error| (บอกความโค้ง)
  unsigned long n = 0;        // จำนวนรอบที่เก็บ

  while (1) {
    PID(LeftBaseSpeed, RightBaseSpeed, Kp, Kd);

    // สะสม Error เฉพาะหลังผ่าน Start
    if (goal >= 1) {
      int e = PathLineError();
      sumSigned += e;
      sumAbs += abs(e);
      n++;
    }

    int mk = CheckMarker();
    bool endSeg = false;
    if (mk == MK_GOAL) {
      goal++;
      BuzzTone(volumesound, 30);
      if (goal == 1) { // Start -> เริ่มจับเวลาเซกเมนต์แรก
        segStart = millis();
        sumSigned = sumAbs = n = 0;
      } else if (goal >= target_Marker) {
        endSeg = true; // Goal -> ปิดเซกเมนต์สุดท้าย
      }
    } else if (mk == MK_CURVE && goal >= 1) {
      endSeg = true;
      BuzzTone(volumesound / 2, 20);
    }

    if (endSeg) {
      unsigned long now = millis();
      PathCloseSegment(now - segStart, sumSigned, sumAbs, n);
      segStart = now; // เริ่มจับเวลาเซกเมนต์ถัดไปทันที
      sumSigned = sumAbs = n = 0;
    }
    if (goal >= target_Marker)
      break;
  }
  RoboTracerStop(Speed, Kp, Kd, total_time);
  PathSave(); // เก็บข้อมูลดิบ (ก่อนวางแผน) ไว้วางแผนใหม่ได้ไม่ต้อง Mapping ซ้ำ
}

/* ================== 2) Velocity Profile Planner ================== */
// แปลงข้อมูลดิบเป็นความเร็วเป้าหมาย % ของแต่ละเซกเมนต์
//   spdStraight  = ความเร็วทางตรงยาว
//   spdCurveFast = ความเร็วโค้งกว้าง (|Error| เฉลี่ย = PathCurveErr)
//   spdCurveSlow = ความเร็วโค้งแคบ (|Error| เฉลี่ย >= PathCurveErrMax)
// ช่วงเร่ง/เบรกไม่ได้เก็บในตาราง แต่คำนวณสดตอน Fast Run จาก RampUp / RampDown (SetSpeedRamp)
// คืน false ถ้าไม่มีข้อมูล
bool PathPlan(byte spdStraight, byte spdCurveFast, byte spdCurveSlow) {
  // วางแผนซ้ำ -> โหลดข้อมูลดิบกลับมาก่อน (targetSpeed ถูกเขียนทับเป็นความเร็วไปแล้ว)
  if (PathPlanned && !PathLoad())
    return false;
  if (PathSegCount == 0 && !PathLoad())
    return false;
  if (PathSegCount == 0)
    return false;

  // --- 2.1 ยุบรวมเซกเมนต์สั้นที่เกิดจาก marker หลอก ---
  // ข้อควรระวัง: ถ้า marker นั้นมีจริงในสนาม ลำดับเซกเมนต์จะเลื่อน 1 ช่อง
  //   -> ตั้ง PathNoiseMs ให้น้อยพอ (40-60 ms) และดู Serial ว่ามีการยุบตรงไหน
  byte i = 0;
  while (i < PathSegCount && PathSegCount > 1) {
    if (PathSeg[i].duration >= PathNoiseMs) {
      i++;
      continue;
    }
    byte keep = (i == 0) ? 1 : i - 1; // รวมเข้าเซกเมนต์ข้างเคียง (ตัวแรกรวมกับตัวถัดไป)
    PathSeg[keep].duration = (uint16_t)min((unsigned long)PathSeg[keep].duration + PathSeg[i].duration, 65535UL);
    Serial.print(F("Path merge #"));
    Serial.print(i);
    Serial.print(F(" ("));
    Serial.print(PathSeg[i].duration);
    Serial.println(F(" ms)"));
    for (byte k = i; k + 1 < PathSegCount; k++) // เลื่อนตัวที่เหลือขึ้นมาแทน
      PathSeg[k] = PathSeg[k + 1];
    PathSegCount--;
    // ไม่ i++ เพราะตัวที่เลื่อนมาอยู่ตำแหน่ง i ยังไม่ได้ตรวจ
  }

  // --- 2.2 กำหนดความเร็วเป้าหมายของแต่ละเซกเมนต์ ---
  for (i = 0; i < PathSegCount; i++) {
    Segment &s = PathSeg[i];
    byte curv = s.targetSpeed; // ค่าความโค้งจาก Mapping
    if (s.type == 'S') {
      // ทางตรงสั้นมาก เร่งไม่ทันอยู่แล้ว -> ใช้ความเร็วโค้งกว้าง ลดการกระชาก
      s.targetSpeed = (s.duration < PathMinStraightMs) ? spdCurveFast : spdStraight;
    } else {
      // โค้ง: ยิ่ง |Error| เฉลี่ยมาก (โค้งแคบ) ยิ่งช้า ไล่เชิงเส้นจาก CurveFast -> CurveSlow
      int c = constrain(curv, PathCurveErr, PathCurveErrMax);
      s.targetSpeed = map(c, PathCurveErr, PathCurveErrMax, spdCurveFast, spdCurveSlow);
    }
  }
  PathSafeSpeed = spdCurveSlow;
  PathPlanned = true;
  return true;
}

/* ================== 3) Fast Run Mode ================== */
// "ระยะทาง" ไม่มี encoder -> ประมาณด้วย ความเร็วที่สั่ง (%) x เวลา (ms)
//   ระยะของเซกเมนต์ = duration x PathMapSpeed (วัดตอน Mapping)
//   ระยะที่วิ่งไปแล้ว = ผลรวม BaseSpeed x dt
// -> วิ่งเร็วขึ้น เวลาของเซกเมนต์ก็สั้นลงตามจริง (ไม่ใช้เวลาดิบตอน Mapping ตรงๆ ซึ่งจะเบรกช้าเกิน)

// ระยะที่คาดของเซกเมนต์ idx (หน่วย %·ms)
long PathExpectDist(byte idx) {
  return (long)PathSeg[idx].duration * PathMapSpeed / 100 * PathDistScale;
}

// ระยะที่ต้องใช้ลดความเร็วจาก v ลงไป vNext (ตาม RampDown) + เผื่อ PathBrakeMarginMs ที่ความเร็ว v
long PathBrakeDist(int v, int vNext) {
  long tBrake = (long)(v - vNext) * 10 / max(RampDown, 1); // ms ที่ใช้ ramp ลง
  return (long)(v + vNext) * tBrake / 2 + (long)v * PathBrakeMarginMs;
}

// แกนกลางของ Fast Run: useTable = true ใช้ Kp/Kd จากตาราง setKpKd() ตามความเร็ว
void PathFastRunCore(float Kp, float Kd, bool useTable, int target_Marker, int total_time) {
  byte idx = 0;          // เซกเมนต์ปัจจุบัน
  int goal = 0;          // marker ขวาที่ผ่านแล้ว
  int curveCount = 0;    // marker ซ้ายที่นับจริง (เทียบกับแผนตอนจบ)
  bool started = false;  // ผ่าน Start แล้วหรือยัง
  bool lost = false;     // หลงเซกเมนต์ (เลยระยะที่คาดไปมาก) -> วิ่งความเร็วปลอดภัยจนเจอ marker
  long segDist = 0;      // ระยะที่วิ่งในเซกเมนต์นี้แล้ว (%·ms)
  long expect = PathExpectDist(0);

  BaseSpeed = min(RampStartSpeed, (int)PathSeg[0].targetSpeed); // ออกตัวนุ่มๆ
  InitialSpeed();
  float kp = useTable ? PID_KP : Kp;
  float kd = useTable ? PID_KD : Kd;
  unsigned long lastT = millis(), lastRamp = lastT;
  ResetMarker();

  while (1) {
    PID(LeftBaseSpeed, RightBaseSpeed, kp, kd);
    int mk = CheckMarker();

    unsigned long now = millis();
    if (started)
      segDist += (long)BaseSpeed * (now - lastT); // สะสมระยะโดยประมาณ
    lastT = now;

    // --- marker ---
    if (mk == MK_GOAL) {
      goal++;
      BuzzTone(volumesound, 30);
      if (goal >= target_Marker)
        break;
      if (goal == 1) { // Start -> เริ่มเซกเมนต์ 0
        started = true;
        idx = 0;
        segDist = 0;
        expect = PathExpectDist(0);
      }
    } else if (mk == MK_CURVE && started) {
      // marker มาเร็วผิดปกติ (ยังไม่ถึง PathGatePct %) = marker หลอก ไม่นับ
      if (!lost && segDist < expect / 100 * PathGatePct) {
        Serial.print(F("Path ignore early marker seg "));
        Serial.println(idx);
      } else {
        // Force Transition: เจอ marker จริง -> ข้ามไปเซกเมนต์ถัดไปทันที + ล้างระยะสะสม
        // ทำให้ความคลาดเคลื่อนจากล้อสลิปไม่สะสมไปเซกเมนต์ต่อไป
        curveCount++;
        if (idx + 1 < PathSegCount)
          idx++;
        else
          Serial.println(F("Path: more markers than plan"));
        segDist = 0;
        expect = PathExpectDist(idx);
        lost = false;
        BuzzTone(volumesound / 2, 20);
      }
    }

    // --- ตรวจหลง: วิ่งเกินระยะที่คาดไปมาก (+ เผื่อ 100 ms) แล้วยังไม่เจอ marker ---
    // (หาร 100 ก่อนคูณ กัน long ล้นในเซกเมนต์ยาวๆ)
    if (started && !lost && segDist > expect / 100 * PathLatePct + 100L * PathSafeSpeed) {
      lost = true;
      BuzzTone(volumesound * 2, 200);
      Serial.print(F("Path LOST seg "));
      Serial.println(idx);
    }

    // --- เลือกความเร็วเป้าหมาย (Time Step Target Speed) ---
    int v = BaseSpeed;
    int cur = PathSeg[idx].targetSpeed;
    int nxt = (idx + 1 < PathSegCount) ? PathSeg[idx + 1].targetSpeed : cur;
    int want = cur;
    // เซกเมนต์ถัดไปช้ากว่า -> เริ่มเบรกเมื่อระยะที่เหลือ <= ระยะเบรก + เผื่อ ~100 ms
    // เทียบกับแผน (nxt < cur) ไม่ใช่ความเร็วปัจจุบัน: ลดถึง nxt แล้วต้องค้างไว้ ไม่เร่งกลับขึ้นไปอีก
    if (started && nxt < cur && expect - segDist <= PathBrakeDist(max(v, nxt), nxt))
      want = nxt;
    if (lost)
      want = min(want, (int)PathSafeSpeed);

    // --- ramp ความเร็วทุก 10 ms (RampUp / RampDown จาก SetSpeedRamp) ---
    if (BaseSpeed != want && now - lastRamp >= 10) {
      lastRamp = now;
      if (BaseSpeed < want)
        BaseSpeed = min(BaseSpeed + RampUp, want);
      else
        BaseSpeed = max(BaseSpeed - RampDown, want);
      InitialSpeed(); // อัปเดต LeftBaseSpeed / RightBaseSpeed (+ PID_KP/KD ตามตาราง)
      if (useTable) {
        kp = PID_KP;
        kd = PID_KD;
      }
    }
  }
  RoboTracerStop(BaseSpeed, kp, kd, total_time);

  // เทียบจำนวน marker ซ้ายกับแผน
  Serial.print(F("Path markers "));
  Serial.print(curveCount);
  Serial.print(F(" / plan "));
  Serial.println(PathSegCount - 1);
  if (curveCount != PathSegCount - 1)
    BuzzTone(volumesound * 2, 600); // เสียงสูงยาว = รอบนี้นับ marker ไม่ตรงแผน
}

// วางแผน + วิ่งทำเวลา ใช้ Kp/Kd จากตาราง setKpKd() (เปลี่ยนตามความเร็วอัตโนมัติ)
// PathFastRun(ความเร็วตรง, ความเร็วโค้งกว้าง, ความเร็วโค้งแคบ, marker ขวาที่จะหยุด, วิ่งต่อหลัง Goal ms);
void PathFastRun(byte spdStraight, byte spdCurveFast, byte spdCurveSlow, int target_Marker, int total_time) {
  if (!PathPlan(spdStraight, spdCurveFast, spdCurveSlow)) {
    BeepBeep(); // ยังไม่เคย Mapping
    return;
  }
  PathFastRunCore(0, 0, true, target_Marker, total_time);
}

// แบบ Kp/Kd ชุดเดียวตลอดทั้งรอบ
// PathFastRun(ความเร็วตรง, ความเร็วโค้งกว้าง, ความเร็วโค้งแคบ, Kp, Kd, marker ขวาที่จะหยุด, วิ่งต่อ ms);
void PathFastRun(byte spdStraight, byte spdCurveFast, byte spdCurveSlow, float Kp, float Kd,
                 int target_Marker, int total_time) {
  if (!PathPlan(spdStraight, spdCurveFast, spdCurveSlow)) {
    BeepBeep();
    return;
  }
  PathFastRunCore(Kp, Kd, false, target_Marker, total_time);
}

/* ================== Debug ================== */
// พิมพ์ตารางเซกเมนต์ ใช้จูน SetPathCurve() / SetPathFilter()
void PathPrint() {
  Serial.print(F("Map speed = "));
  Serial.print(PathMapSpeed);
  Serial.print(F("  Segments = "));
  Serial.print(PathSegCount);
  Serial.println(PathOverflow ? F("  (OVERFLOW)") : F(""));
  for (byte i = 0; i < PathSegCount; i++) {
    Serial.print('#');
    Serial.print(i);
    Serial.print(' ');
    Serial.print(PathSeg[i].type);
    Serial.print(F("  time = "));
    Serial.print(PathSeg[i].duration);
    Serial.print(PathPlanned ? F(" ms  speed = ") : F(" ms  |err| = "));
    Serial.println(PathSeg[i].targetSpeed);
  }
}
