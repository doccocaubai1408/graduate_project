#include <ESP32Servo.h>

#define ESC_M1_PIN 12
#define ESC_M2_PIN 27
#define ESC_M3_PIN 14
#define ESC_M4_PIN 13

#define PULSE_OFF  1000
#define TEST_PULSE 1200

Servo esc1, esc2, esc3, esc4;

void stopAll()
{
  esc1.writeMicroseconds(PULSE_OFF);
  esc2.writeMicroseconds(PULSE_OFF);
  esc3.writeMicroseconds(PULSE_OFF);
  esc4.writeMicroseconds(PULSE_OFF);
}

void setup()
{
  Serial.begin(115200);

  esc1.setPeriodHertz(400);
  esc2.setPeriodHertz(400);
  esc3.setPeriodHertz(400);
  esc4.setPeriodHertz(400);

  esc1.attach(ESC_M1_PIN, 1000, 2000);
  esc2.attach(ESC_M2_PIN, 1000, 2000);
  esc3.attach(ESC_M3_PIN, 1000, 2000);
  esc4.attach(ESC_M4_PIN, 1000, 2000);

  // Ga thấp cho cả 4 ESC
  stopAll();

  Serial.println("Waiting for ESC...");
  delay(5000);
}

void loop()
{
  // ===== MOTOR 1 =====
  Serial.println("M1 -> 1200us");
  stopAll();
  esc1.writeMicroseconds(TEST_PULSE);
  delay(3000);

  // ===== MOTOR 2 =====
  Serial.println("M2 -> 1200us");
  stopAll();
  esc2.writeMicroseconds(TEST_PULSE);
  delay(3000);

  // ===== MOTOR 3 =====
  Serial.println("M3 -> 1200us");
  stopAll();
  esc3.writeMicroseconds(TEST_PULSE);
  delay(1000);

  // ===== MOTOR 4 =====
  Serial.println("M4 -> 1200us");
  stopAll();
  esc4.writeMicroseconds(TEST_PULSE);
  delay(3000);

  // Dừng 2 giây rồi lặp lại
  stopAll();
  delay(2000);
}