/*
  KET HOP THU VIEN ICM42607_KSNL VA PID_KSNL (TEST TINH TOAN XUNG ESC QUA SERIAL)
  
  Mục đích:
  - Đọc cảm biến ICM-42607-P (Roll, Pitch, Yaw Rate).
  - Đưa vào bộ điều khiển PID_KSNL cùng mức ga (Throttle).
  - Tính toán và IN RA SERIAL giá trị xung ESC (M1, M2, M3, M4 từ 1000us - 2000us).
  - KHÔNG cần thư viện Servo, KHÔNG xuất xung thật xuống motor -> An toàn tuyệt đối khi test thuật toán, không lo lỗi thư viện Servo trên ESP32/Arduino.
*/

#include <SPI.h>
#include "ICM42607_KSNL.h"
#include "PID_KSNL.h"

// ==========================================
// 1. DINH NGHIA CHAN CS CHO ICM-42607
// ==========================================
// Chân CS nối với cảm biến IMU (thay đổi tùy board của bạn: ESP32 thường dùng chân 5)
const uint8_t PIN_IMU_CS = 5;

// ==========================================
// 2. KHOI TAO DOI TUONG
// ==========================================
ICM42607_SPI imu(PIN_IMU_CS, SPI);
PID_KSNL pid;

// ==========================================
// 3. BIEN TRANG THAI HE THONG
// ==========================================
int throttle_cmd = 1000;  // Mức ga (1000us: dừng, 1100 - 1800us: bay)
bool armed = false;       // Trạng thái ARM (kích hoạt)

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  Serial.println();
  Serial.println("==================================================");
  Serial.println("  TEST TINH TOAN PID -> XUNG ESC (KHONG DUNG SERVO)");
  Serial.println("==================================================");

  // ----------------------------------------
  // A. KHOI TAO CAM BIEN ICM-42607-P
  // ----------------------------------------
  if (!imu.begin(10000000)) {
    Serial.println("[ERROR] Khong tim thay ICM-42607 qua SPI!");
    Serial.print("WHO_AM_I doc duoc: 0x");
    Serial.println(imu.whoAmI(), HEX);
    Serial.println("Kiem tra lai ket noi SPI (CS, SCK, MISO, MOSI, 3.3V, GND).");
    while (1) {
      delay(500);
    }
  }
  Serial.println("[OK] ICM-42607 khoi tao thanh cong!");

  imu.setAccelFS(ICM42607_SPI::ACCEL_FS_4G);
  imu.setGyroFS(ICM42607_SPI::GYRO_FS_500DPS);
  imu.setODR(ICM42607_SPI::ODR_800HZ, ICM42607_SPI::ODR_800HZ);
  imu.setFilter(ICM42607_SPI::BW_180HZ, ICM42607_SPI::BW_180HZ);
  imu.setComplementaryAlpha(0.98f);

  // ----------------------------------------
  // B. HIEU CHUAN GYROSCOPE (DE YEN CAM BIEN)
  // ----------------------------------------
  Serial.println();
  Serial.println("[!] Dang hieu chuan Gyro. Vui long DE YEN CAM BIEN...");
  delay(1000);
  if (imu.calibrateGyro(1000, 2)) {
    float bx, by, bz;
    imu.getGyroBias(bx, by, bz);
    Serial.println("[OK] Hieu chuan Gyro hoan tat!");
    Serial.print("Bias -> X: "); Serial.print(bx, 2);
    Serial.print(" | Y: "); Serial.print(by, 2);
    Serial.print(" | Z: "); Serial.println(bz, 2);
  } else {
    Serial.println("[ERROR] Hieu chuan Gyro that bai!");
  }

  // ----------------------------------------
  // C. CAU HINH THAM SO PID (Kp, Ki, Kd)
  // ----------------------------------------
  // Cấu hình Kp, Ki, Kd cho từng trục
  pid.PID_parameters(ROLL,  1.5f, 0.02f, 8.0f);
  pid.PID_parameters(PITCH, 1.5f, 0.02f, 8.0f);
  pid.PID_parameters(YAW,   2.5f, 0.01f, 0.0f);

  // Đặt góc mục tiêu mong muốn (0 độ là cân bằng nằm ngang)
  pid.PID_setpoint(0.0f, 0.0f, 0.0f);

  Serial.println();
  Serial.println("==================================================");
  Serial.println("Dieu khien qua Serial Monitor (nhap ky tu va Enter):");
  Serial.println("  'a' : ARM (Bat che do bay o muc ga 1200us)");
  Serial.println("  'd' : DISARM (Ngat ga ve 1000us)");
  Serial.println("  '+' : Tang ga them 20us");
  Serial.println("  '-' : Giam ga di 20us");
  Serial.println("==================================================");
  Serial.println("Dinh dang Serial: [Goc] R, P, YawRate | [Xung ESC] M1, M2, M3, M4 (us)");
  delay(500);
}

void loop() {
  // ==========================================
  // 1. NHAN LENH DIEU KHIEN TEST QUA SERIAL
  // ==========================================
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'a') {
      armed = true;
      throttle_cmd = 1200; // Mức ga cơ sở khi ARM
      Serial.println("[STATUS] >>> DA ARM! Bat dau tinh PID.");
    } else if (c == 'd') {
      armed = false;
      throttle_cmd = 1000;
      Serial.println("[STATUS] >>> DA DISARM! Xung ve 1000us.");
    } else if (c == '+' && armed) {
      throttle_cmd = constrain(throttle_cmd + 20, 1100, 1850);
      Serial.print("[THROTTLE] Tang: "); Serial.print(throttle_cmd); Serial.println(" us");
    } else if (c == '-' && armed) {
      throttle_cmd = constrain(throttle_cmd - 20, 1100, 1850);
      Serial.print("[THROTTLE] Giam: "); Serial.print(throttle_cmd); Serial.println(" us");
    }
  }

  // ==========================================
  // 2. CAP NHAT GOC TU THE TU ICM-42607
  // ==========================================
  ICM42607_SPI::AttitudeData att;
  imu.updateAttitude(att);

  float current_roll  = imu.roll;        // Góc Roll (độ)
  float current_pitch = imu.pitch;       // Góc Pitch (độ)
  float current_yaw   = imu.yaw_rate;    // Vận tốc góc Z / Yaw Rate (độ/giây)

  // ==========================================
  // 3. TINH TOAN THUAT TOAN PID & MOTOR MIXER
  // ==========================================
  PID_mixer_motor esc_pulses;

  if (armed && throttle_cmd >= 1100) {
    // Truyền dữ liệu cảm biến và tay ga vào bộ PID
    pid.PID_sensor_input(throttle_cmd, current_roll, current_pitch, current_yaw);

    // Tính toán xung ra cho 4 motor
    esc_pulses = pid.PID_caculator();
  } else {
    // Nếu Disarm hoặc ga thấp, xung ESC ở mức dừng (1000us)
    esc_pulses.M1 = 1000;
    esc_pulses.M2 = 1000;
    esc_pulses.M3 = 1000;
    esc_pulses.M4 = 1000;
  }

  // ==========================================
  // 4. IN RA SERIAL MONITOR / SERIAL PLOTTER
  // ==========================================
  static uint32_t lastPrintMs = 0;
  if (millis() - lastPrintMs >= 50) { // Cập nhật hiển thị mỗi 50ms (20Hz)
    lastPrintMs = millis();

    // In góc cảm biến
    Serial.print("Roll:"); Serial.print(current_roll, 1);
    Serial.print(" Pitch:"); Serial.print(current_pitch, 1);
    Serial.print(" YawRate:"); Serial.print(current_yaw, 1);

    // In độ rộng xung được PID điều chỉnh cho 4 ESC (đơn vị microsecond - us)
    Serial.print(" | M1:"); Serial.print((int)esc_pulses.M1);
    Serial.print(" M2:"); Serial.print((int)esc_pulses.M2);
    Serial.print(" M3:"); Serial.print((int)esc_pulses.M3);
    Serial.print(" M4:"); Serial.print((int)esc_pulses.M4);

    Serial.println();
  }
}
