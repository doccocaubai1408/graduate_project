/*
  ICM42607_KSNL - Attitude & PID Estimation Test
  Hieu chuan Gyro, tinh Roll, Pitch (Complementary Filter) va Yaw Rate cho thuat toan PID (xe can bang, drone, robot).
*/

#include <SPI.h>
#include "ICM42607_KSNL.h"

// Chan CS SPI
const uint8_t PIN_CS = 5;

ICM42607_SPI imu(PIN_CS, SPI);

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  Serial.println();
  Serial.println("==========================================");
  Serial.println("  ICM-42607-P Attitude & Angle Test      ");
  Serial.println("==========================================");

  // Khoi dong cam bien
  if (!imu.begin(10000000)) {
    Serial.println("[ERROR] Khong tim thay ICM-42607! Kiem tra ket noi SPI.");
    while (1) {
      delay(500);
    }
  }
  Serial.println("[OK] Khoi tao ICM-42607 thanh cong!");

  // Cau hinh cam bien
  imu.setAccelFS(ICM42607_SPI::ACCEL_FS_4G);
  imu.setGyroFS(ICM42607_SPI::GYRO_FS_500DPS);
  imu.setODR(ICM42607_SPI::ODR_800HZ, ICM42607_SPI::ODR_800HZ);
  imu.setFilter(ICM42607_SPI::BW_180HZ, ICM42607_SPI::BW_180HZ);

  // He so bo loc bu (alpha: 0.0 -> 1.0, mac dinh 0.98)
  imu.setComplementaryAlpha(0.98f);

  // Hieu chuan Gyroscope (de yen cam bien khi chay)
  Serial.println();
  Serial.println("[!] Dang hieu chuan Gyro. Vui long de cam bien DUNG YEN...");
  delay(1000);

  if (imu.calibrateGyro(1000, 2)) {
    float bx, by, bz;
    imu.getGyroBias(bx, by, bz);
    Serial.println("[OK] Hieu chuan hoan tat!");
    Serial.print("Gyro Bias -> X: "); Serial.print(bx, 3);
    Serial.print(" | Y: "); Serial.print(by, 3);
    Serial.print(" | Z: "); Serial.println(bz, 3);
  } else {
    Serial.println("[ERROR] Hieu chuan Gyro that bai!");
  }

  Serial.println();
  Serial.println("Bat dau doc goc tu the (Roll, Pitch, Yaw Rate)...");
  Serial.println("Dinh dang Serial Plotter: Roll, Pitch, YawRate");
  delay(500);
}

void loop() {
  // Cap nhat goc lien tuc theo chu ky nhanh
  ICM42607_SPI::AttitudeData att;
  imu.updateAttitude(att);

  // Doc truc tiep cac gia tri tinh san cho bo dieu khien PID:
  float r  = imu.roll;        // Goc Roll (do)
  float p  = imu.pitch;       // Goc Pitch (do)
  float yr = imu.yaw_rate;    // Toc do quay truc Z / Yaw Rate (deg/s)

  // In ra Serial moi 20ms (50Hz) de ve do thi hoac theo doi
  static uint32_t lastPrintMs = 0;
  if (millis() - lastPrintMs >= 20) {
    lastPrintMs = millis();

    // Dinh dang tuong thich Serial Plotter
    Serial.print("Roll:");
    Serial.print(r, 2);
    Serial.print(",");
    Serial.print("Pitch:");
    Serial.print(p, 2);
    Serial.print(",");
    Serial.print("YawRate:");
    Serial.print(yr, 2);
    Serial.println();
  }
}
