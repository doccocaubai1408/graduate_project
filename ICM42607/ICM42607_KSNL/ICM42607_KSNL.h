#ifndef ICM42607_KSNL_H
#define ICM42607_KSNL_H

#include <Arduino.h>
#include <SPI.h>

class ICM42607_SPI {
public:

  enum AccelFS {
    ACCEL_FS_16G = 0,
    ACCEL_FS_8G  = 1,
    ACCEL_FS_4G  = 2,
    ACCEL_FS_2G  = 3
  };

  enum GyroFS {
    GYRO_FS_2000DPS = 0,
    GYRO_FS_1000DPS = 1,
    GYRO_FS_500DPS  = 2,
    GYRO_FS_250DPS  = 3
  };

  enum ODR {
    ODR_1600HZ = 0x05,
    ODR_800HZ  = 0x06,
    ODR_400HZ  = 0x07,
    ODR_200HZ  = 0x08,
    ODR_100HZ  = 0x09,
    ODR_50HZ   = 0x0A,
    ODR_25HZ   = 0x0B,
    ODR_12_5HZ = 0x0C
  };

  enum FilterBW {
    BW_BYPASS = 0,
    BW_180HZ  = 1,
    BW_121HZ  = 2,
    BW_73HZ   = 3,
    BW_53HZ   = 4,
    BW_34HZ   = 5,
    BW_25HZ   = 6,
    BW_16HZ   = 7
  };

  struct RawData {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int16_t temp;
  };

  struct Data {
    float ax, ay, az;       // g
    float gx, gy, gz;       // deg/s
    float temperature;      // Celsius
  };

  struct AttitudeData {
    float roll;             // deg
    float pitch;            // deg
    float yaw;              // deg

    float ax, ay, az;       // g
    float gx, gy, gz;       // deg/s
    float temperature;      // Celsius

    float dt;               // seconds
  };


  // =====================================================
  // CAC GIA TRI USER CO THE GOI TRUC TIEP
  // =====================================================

  float roll;               // Roll angle (deg)
  float pitch;              // Pitch angle (deg)
  float yaw_rate;           // Yaw angular rate (deg/s)


  // =====================================================
  // CONSTRUCTOR
  // =====================================================

  ICM42607_SPI(uint8_t csPin, SPIClass &spi = SPI);


  // =====================================================
  // INITIALIZATION
  // =====================================================

  bool begin(uint32_t spiClock = 10000000);

  bool begin(
    uint32_t spiClock,
    int8_t sck,
    int8_t miso,
    int8_t mosi
  );


  uint8_t whoAmI();


  // =====================================================
  // SENSOR CONFIG
  // =====================================================

  bool setAccelFS(AccelFS fs);

  bool setGyroFS(GyroFS fs);

  bool setODR(
    ODR accelODR,
    ODR gyroODR
  );

  bool setFilter(
    FilterBW accelBW,
    FilterBW gyroBW
  );


  // =====================================================
  // READ SENSOR
  // =====================================================

  void readRaw(RawData &raw);

  void read(Data &data);


  // =====================================================
  // GYRO CALIBRATION
  // =====================================================

  bool calibrateGyro(
    uint16_t samples = 1000,
    uint16_t sampleDelayMs = 2
  );

  void setGyroBias(
    float biasX,
    float biasY,
    float biasZ
  );

  void getGyroBias(
    float &biasX,
    float &biasY,
    float &biasZ
  ) const;

  void clearGyroBias();


  // =====================================================
  // ATTITUDE
  // =====================================================

  void setComplementaryAlpha(float alpha);

  void resetAttitude();

  void setAttitude(
    float roll,
    float pitch,
    float yaw = 0.0f
  );

  void updateAttitude(AttitudeData &att);

  void getAngles(
    float &roll,
    float &pitch,
    float &yaw
  ) const;


  // =====================================================
  // SCALE
  // =====================================================

  float getAccelScale() const;

  float getGyroScale() const;


  // =====================================================
  // REGISTER ACCESS
  // =====================================================

  uint8_t readRegister(uint8_t reg);

  void readRegisters(
    uint8_t reg,
    uint8_t *buf,
    uint8_t len
  );

  void writeRegister(
    uint8_t reg,
    uint8_t value
  );


private:

  SPIClass *_spi;

  uint8_t _csPin;

  uint32_t _spiClock;


  AccelFS _accelFS;

  GyroFS _gyroFS;


  float _gyroBiasX;

  float _gyroBiasY;

  float _gyroBiasZ;

  bool _gyroCalibrated;


  float _roll;

  float _pitch;

  float _yaw;

  float _alpha;

  bool _attitudeInitialized;

  uint32_t _lastUpdateUs;


  bool beginCommon(uint32_t spiClock);


  uint8_t readModifyWrite(
    uint8_t reg,
    uint8_t mask,
    uint8_t value
  );


  int16_t makeInt16(
    uint8_t msb,
    uint8_t lsb
  );
};

#endif