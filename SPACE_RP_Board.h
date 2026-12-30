// ===== มอเตอร์ / ปุ่ม / ไฟ ของบอร์ด Space-RP =====
// โค้ดจากไลบรารี SpaceRP 1.0.0 ในแพ็กเกจบอร์ด Unknow Robot
// ถูก include จาก SPACE_RP.h ไม่ต้อง include เองใน sketch

#pragma once
#include <Arduino.h>

#ifndef ARDUINO_UNKNOW_ROBOT_SPACE_RP
#error "Select Tools > Board > Unknow Robot > Space-RP"
#endif

namespace SpaceRP {
// Kept for sketches written with SpaceRP 0.1.0. Startup calls it automatically.
void begin();

inline bool okPressed()   { return digitalRead(SPACE_RP_BUTTON_OK) == LOW; }
inline bool modePressed() { return digitalRead(SPACE_RP_BUTTON_MODE) == LOW; }

inline void leds(bool left, bool right) {
    digitalWrite(SPACE_RP_LED_LEFT, left ? HIGH : LOW);
    digitalWrite(SPACE_RP_LED_RIGHT, right ? HIGH : LOW);
}
}  // namespace SpaceRP

// Arduino GPIO numbers from the Space-RP board variant.
constexpr uint8_t OK_PIN = SPACE_RP_BUTTON_OK;
constexpr uint8_t MODE_PIN = SPACE_RP_BUTTON_MODE;
constexpr auto PRESS = LOW;
constexpr uint8_t LED1 = SPACE_RP_LED_LEFT;
constexpr uint8_t LED2 = SPACE_RP_LED_RIGHT;
constexpr uint8_t AIN1 = SPACE_RP_AIN1, AIN2 = SPACE_RP_AIN2, PWMA = SPACE_RP_PWMA;
constexpr uint8_t BIN1 = SPACE_RP_BIN1, BIN2 = SPACE_RP_BIN2, PWMB = SPACE_RP_PWMB;
constexpr int MOTOR_DUTY_RESOLUTION = 100;
constexpr int MOTOR_PWM_BITS = 8;
constexpr int MOTOR_PWM_MAX = (1 << MOTOR_PWM_BITS) - 1;

// Read the current level immediately or explicitly wait for a debounced press.
inline bool OKPressed()   { return SpaceRP::okPressed(); }
inline bool ModePressed() { return SpaceRP::modePressed(); }
void WaitButton(int pin);
inline void OK()   { WaitButton(OK_PIN); }
inline void MODE() { WaitButton(MODE_PIN); }

inline void LED1_ON()  { digitalWrite(LED1, HIGH); }
inline void LED1_OFF() { digitalWrite(LED1, LOW); }
inline void LED2_ON()  { digitalWrite(LED2, HIGH); }
inline void LED2_OFF() { digitalWrite(LED2, LOW); }
inline void LED_ON()   { SpaceRP::leds(true, true); }
inline void LED_OFF()  { SpaceRP::leds(false, false); }
void Blink(int count, int intervalMs);

// All motor inputs are clamped to -100..100 percent. Zero brakes.
void Motor1(int percent);   // Left motor
void Motor2(int percent);   // Right motor
void Motor(int leftPercent, int rightPercent);
void MotorStop();

// Move holds the last speed after the delay until changed.
void Move(int leftPercent, int rightPercent, int durationMs);

namespace {
void outputLow(uint8_t pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
}

struct MotorChannel {
    uint8_t in1, in2, pwm;
    int direction = 0;

    void drive(int percent) {
        percent = constrain(percent, -MOTOR_DUTY_RESOLUTION, MOTOR_DUTY_RESOLUTION);
        const int next = (percent > 0) - (percent < 0);
        if (direction != next) {
            // Switch away from PWM before changing the direction inputs.
            digitalWrite(pwm, LOW);
        }
        digitalWrite(in1, next <= 0 ? HIGH : LOW);
        digitalWrite(in2, next >= 0 ? HIGH : LOW);
        const int magnitude = percent < 0 ? -percent : percent;
        const int level = next == 0 ? MOTOR_PWM_MAX
                                    : magnitude * MOTOR_PWM_MAX / MOTOR_DUTY_RESOLUTION;
        analogWrite(pwm, level);
        direction = next;
    }
};

MotorChannel left{AIN1, AIN2, PWMA};
MotorChannel right{BIN1, BIN2, PWMB};
}  // namespace

void SpaceRP::begin() {
    static bool initialized = false;
    if (initialized) return;

    // Keep both motors off while setting their direction pins.
    outputLow(PWMA);
    outputLow(PWMB);
    outputLow(AIN1);
    outputLow(AIN2);
    outputLow(BIN1);
    outputLow(BIN2);
    analogWriteResolution(MOTOR_PWM_BITS);
    analogWriteFreq(20000);
    outputLow(LED1);
    outputLow(LED2);
    pinMode(OK_PIN, INPUT_PULLUP);
    pinMode(MODE_PIN, INPUT_PULLUP);
    initialized = true;
}

// Arduino-Pico calls this after clock setup and before USB, Serial and setup().
// This strong definition is linked only into sketches using the library.
extern "C" void initVariant() {
    SpaceRP::begin();
}

void WaitButton(int pin) {
    for (;;) {
        while (digitalRead(pin) != PRESS) delay(1);
        delay(20);
        if (digitalRead(pin) == PRESS) return;
    }
}

void Blink(int count, int intervalMs) {
    if (count <= 0 || intervalMs < 0) return;
    for (int i = 0; i < count; ++i) {
        LED_ON();
        delay(intervalMs);
        LED_OFF();
        delay(intervalMs);
    }
}

void Motor1(int percent) { left.drive(percent); }
void Motor2(int percent) { right.drive(percent); }

void Motor(int leftPercent, int rightPercent) {
    Motor1(leftPercent);
    Motor2(rightPercent);
}

void Move(int leftPercent, int rightPercent, int durationMs) {
    if (durationMs < 0) {
        MotorStop();
        return;
    }
    Motor(leftPercent, rightPercent);
    if (durationMs > 0) delay(durationMs);
}

void MotorStop() {
    Motor(0, 0);
    delay(5);
}
