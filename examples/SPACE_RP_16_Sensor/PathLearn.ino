// ===== Time-based Path Learning (SPACE_RP_PathLearn.h) =====
// ลำดับการใช้งาน:
//   Mode 20 = Mapping รอบสำรวจ (ทำก่อน) -> เก็บลง EEPROM อัตโนมัติ
//   Mode 21-23 = Fast Run (ถ้าเพิ่งเปิดเครื่อง จะโหลดผล Mapping จาก EEPROM ให้เอง)
//
// ก่อนใช้ครั้งแรก: เรียก SerialPathError(); แล้วเข็นหุ่นให้เส้นอยู่ทางซ้าย ต้องได้ค่าติดลบ
//   ถ้าได้ค่าบวก ให้ใส่ -1 ในช่องสุดท้ายของ SetPathCurve()

void PathSetting() {
  SetPathCurve(20, 50, 1); // (|Error| เฉลี่ยเกินนี้ = โค้ง, |Error| ที่ถือว่าโค้งแคบสุด, ทิศ 1/-1)
  SetPathFilter(50, 250);  // (ms เซกเมนต์สั้นกว่านี้ = marker หลอก ยุบรวม, ms ทางตรงสั้นกว่านี้ใช้ความเร็วโค้ง)
  SetPathBrake(100, 100);  // (ms เบรกเสร็จก่อนหมดเซกเมนต์, % ระยะ: เข้าโค้งแรงไป = ลดเป็น 90, 80)
  SetPathSync(50, 160);    // (% เร็วสุดที่ยอมรับ marker, % ช้าสุดก่อนถือว่าหลง)
  // อัตราเร่ง/เบรกใช้ RampUp = 1, RampDown = 4 (% ต่อ 10 ms) ของไลบรารี และใช้คำนวณจุดเริ่มเบรกด้วย
  // ถ้าจะเปลี่ยน ให้เรียก SetSpeedRamp(เร่ง, เบรก); ใน Mission() เพราะค่านี้มีผลกับทุกโหมด
}

void PathMap40() {
  PathSetting();
  PathMapping(40, 0.010, 0.10, 2, 200); // (ความเร็วคงที่, Kp, Kd, marker ขวาที่ 2 = Goal, วิ่งต่อ ms)
  PathPrint();                          // ดูผลที่ Serial Monitor 115200
  MotorStop();
}

// PathFastRun(ตรง, โค้งกว้าง, โค้งแคบ, Goal marker, วิ่งต่อ ms); Kp/Kd จาก setspeed.ino ตามความเร็ว
void PathRun70() {
  PathSetting();
  PathFastRun(70, 50, 40, 2, 100);
  PathPrint(); // ดูความเร็วที่วางแผนไว้
  MotorStop();
}

void PathRun85() {
  PathSetting();
  PathFastRun(85, 55, 40, 2, 100);
  MotorStop();
}

// Kp/Kd ชุดเดียวทั้งรอบ (ถ้าแบบตารางแล้วกระตุกตอนเปลี่ยนความเร็ว)
void PathRun85One() {
  PathSetting();
  PathFastRun(85, 55, 40, 0.020, 0.22, 2, 100);
  MotorStop();
}
