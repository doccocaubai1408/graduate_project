/*
  ICM42607_KSNL - Basic Read Test
  Doc du lieu tho va du lieu chuyen doi (g, dps, deg C) tu cam bien ICM-42607-P qua SPI.
*/

#include <SPI.h>
#include "ICM42607_KSNL.h"

// Chon chan CS tuy theo bo mach cua ban (ESP32: 5, Arduino Uno/Nano: 10, ...)
const uint8_t PIN_CS = 5;

// Khoi tao cam bien voi SPI mac dinh
ICM42607_SPI imu(PIN_CS, SPI);

// Neu dung ESP32 voi cac chan SPI tuy bien (Custom SPI Pins), co the khoi dong:
// const int8_t PIN_SCK  = 18;
// const int8_t PIN_MISO = 19;
// const int8_t PIN_MOSI = 23;
// imu.begin(10000000, PIN_SCK, PIN_MISO, PIN_MOSI);

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  Serial.println();
  Serial.println("======================================");
  Serial.println("  ICM-42607-P Basic Test Starting...  ");
  Serial.println("======================================");

  // Khoi dong cam bien voi tan so SPI 10MHz
  if (!imu.begin(10000000)) {
    Serial.println("[ERROR] Khong tim thay cam bien ICM-42607!");
    Serial.print("WHO_AM_I doc duoc: 0x");
    Serial.println(imu.whoAmI(), HEX);
    Serial.println("Vui long kiem tra lai day noi SPI (CS, SCK, MISO, MOSI, 3.3V, GND).");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("[OK] Ket noi ICM-42607 thanh cong!");
  Serial.print("WHO_AM_I: 0x");
  Serial.println(imu.whoAmI(), HEX); // Gia tri tieu chuan la 0x60

  // Cau hinh dai do (Full Scale)
  imu.setAccelFS(ICM42607_SPI::ACCEL_FS_4G);     // +/- 4g
  imu.setGyroFS(ICM42607_SPI::GYRO_FS_500DPS);   // +/- 500 dps

  // Cau hinh toc do lay mau (ODR)
  imu.setODR(ICM42607_SPI::ODR_200HZ, ICM42607_SPI::ODR_200HZ);

  // Cau hinh bo loc thong thap (DLPF)
  imu.setFilter(ICM42607_SPI::BW_53HZ, ICM42607_SPI::BW_53HZ);

  Serial.println();
  Serial.println("In du lieu: Accel (g) [X, Y, Z] | Gyro (dps) [X, Y, Z] | Temp (C)");
  delay(1000);
}

void loop() {
  static uint32_t lastPrintMs = 0;

  // Doc va in du lieu moi 50ms (20Hz)
  if (millis() - lastPrintMs >= 50) {
    lastPrintMs = millis();

    ICM42607_SPI::Data data;
    imu.read(data);

    Serial.print("ACC[g]: ");
    Serial.print(data.ax, 2); Serial.print("	");
    Serial.print(data.ay, 2); Serial.print("	");
    Serial.print(data.az, 2); Serial.print("	| ");

    Serial.print("GYRO[dps]: ");
    Serial.print(data.gx, 2); Serial.print("	");
    Serial.print(data.gy, 2); Serial.print("	");
    Serial.print(data.gz, 2); Serial.print("	| ");

    Serial.print("TEMP: ");
    Serial.print(data.temperature, 1);
    Serial.println(" C");
  }
}
