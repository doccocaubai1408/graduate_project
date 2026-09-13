#include "ICM42607_KSNL.h"
#include <math.h>


// ================= Register map Bank 0 =================

#define REG_MCLK_RDY           0x00
#define REG_DEVICE_CONFIG      0x01
#define REG_SIGNAL_PATH_RESET  0x02
#define REG_TEMP_DATA1         0x09
#define REG_ACCEL_DATA_X1      0x0B
#define REG_PWR_MGMT0          0x1F
#define REG_GYRO_CONFIG0       0x20
#define REG_ACCEL_CONFIG0      0x21
#define REG_GYRO_CONFIG1       0x23
#define REG_ACCEL_CONFIG1      0x24
#define REG_INTF_CONFIG0       0x35
#define REG_WHO_AM_I           0x75

#define ICM_WHO_AM_I_VALUE     0x60


#ifndef DEG_PER_RAD
#define DEG_PER_RAD 57.2957795131f
#endif



// =====================================================
// CONSTRUCTOR
// =====================================================

ICM42607_SPI::ICM42607_SPI(uint8_t csPin, SPIClass &spi) {

  _csPin = csPin;

  _spi = &spi;

  _spiClock = 10000000;


  _accelFS = ACCEL_FS_4G;

  _gyroFS = GYRO_FS_500DPS;


  _gyroBiasX = 0.0f;

  _gyroBiasY = 0.0f;

  _gyroBiasZ = 0.0f;

  _gyroCalibrated = false;


  _roll = 0.0f;

  _pitch = 0.0f;

  _yaw = 0.0f;


  _alpha = 0.98f;

  _attitudeInitialized = false;

  _lastUpdateUs = 0;


  // ===================================================
  // PUBLIC OUTPUT
  // ===================================================

  roll = 0.0f;

  pitch = 0.0f;

  yaw_rate = 0.0f;
}



// =====================================================
// BEGIN
// =====================================================

bool ICM42607_SPI::begin(uint32_t spiClock) {

  pinMode(_csPin, OUTPUT);

  digitalWrite(_csPin, HIGH);


  _spi->begin();


  return beginCommon(spiClock);
}



bool ICM42607_SPI::begin(
  uint32_t spiClock,
  int8_t sck,
  int8_t miso,
  int8_t mosi
) {

  pinMode(_csPin, OUTPUT);

  digitalWrite(_csPin, HIGH);


#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

  _spi->begin(
    sck,
    miso,
    mosi,
    _csPin
  );

#else

  (void)sck;

  (void)miso;

  (void)mosi;

  _spi->begin();

#endif


  return beginCommon(spiClock);
}



// =====================================================
// COMMON BEGIN
// =====================================================

bool ICM42607_SPI::beginCommon(uint32_t spiClock) {

  _spiClock = spiClock;


  delay(10);


  writeRegister(
    REG_DEVICE_CONFIG,
    0x04
  );


  delay(2);


  writeRegister(
    REG_SIGNAL_PATH_RESET,
    0x10
  );


  delay(50);


  writeRegister(
    REG_DEVICE_CONFIG,
    0x04
  );


  delay(2);


  uint8_t id = whoAmI();


  if (id != ICM_WHO_AM_I_VALUE) {

    return false;

  }


  writeRegister(
    REG_INTF_CONFIG0,
    0x30
  );


  setAccelFS(
    ACCEL_FS_4G
  );


  setGyroFS(
    GYRO_FS_500DPS
  );


  setODR(
    ODR_800HZ,
    ODR_800HZ
  );


  setFilter(
    BW_180HZ,
    BW_180HZ
  );


  writeRegister(
    REG_PWR_MGMT0,
    0x0F
  );


  delay(50);


  resetAttitude();


  return true;
}



// =====================================================
// WHO AM I
// =====================================================

uint8_t ICM42607_SPI::whoAmI() {

  return readRegister(
    REG_WHO_AM_I
  );

}



// =====================================================
// ACCEL FULL SCALE
// =====================================================

bool ICM42607_SPI::setAccelFS(AccelFS fs) {

  _accelFS = fs;


  uint8_t odr =
    readRegister(REG_ACCEL_CONFIG0) & 0x0F;


  uint8_t value =
    ((uint8_t)fs << 5) | odr;


  writeRegister(
    REG_ACCEL_CONFIG0,
    value
  );


  return true;
}



// =====================================================
// GYRO FULL SCALE
// =====================================================

bool ICM42607_SPI::setGyroFS(GyroFS fs) {

  _gyroFS = fs;


  uint8_t odr =
    readRegister(REG_GYRO_CONFIG0) & 0x0F;


  uint8_t value =
    ((uint8_t)fs << 5) | odr;


  writeRegister(
    REG_GYRO_CONFIG0,
    value
  );


  return true;
}



// =====================================================
// ODR
// =====================================================

bool ICM42607_SPI::setODR(
  ODR accelODR,
  ODR gyroODR
) {

  uint8_t accelFSBits =
    ((uint8_t)_accelFS << 5);


  uint8_t gyroFSBits =
    ((uint8_t)_gyroFS << 5);


  writeRegister(
    REG_ACCEL_CONFIG0,
    accelFSBits |
    ((uint8_t)accelODR & 0x0F)
  );


  writeRegister(
    REG_GYRO_CONFIG0,
    gyroFSBits |
    ((uint8_t)gyroODR & 0x0F)
  );


  return true;
}



// =====================================================
// FILTER
// =====================================================

bool ICM42607_SPI::setFilter(
  FilterBW accelBW,
  FilterBW gyroBW
) {

  uint8_t accelValue =
    readRegister(REG_ACCEL_CONFIG1);


  accelValue &= 0xF8;

  accelValue |=
    ((uint8_t)accelBW & 0x07);


  writeRegister(
    REG_ACCEL_CONFIG1,
    accelValue
  );


  uint8_t gyroValue =
    readRegister(REG_GYRO_CONFIG1);


  gyroValue &= 0xF8;

  gyroValue |=
    ((uint8_t)gyroBW & 0x07);


  writeRegister(
    REG_GYRO_CONFIG1,
    gyroValue
  );


  return true;
}



// =====================================================
// READ RAW
// =====================================================

void ICM42607_SPI::readRaw(RawData &raw) {

  uint8_t buf[12];


  readRegisters(
    REG_ACCEL_DATA_X1,
    buf,
    12
  );


  raw.ax =
    makeInt16(buf[0], buf[1]);


  raw.ay =
    makeInt16(buf[2], buf[3]);


  raw.az =
    makeInt16(buf[4], buf[5]);


  raw.gx =
    makeInt16(buf[6], buf[7]);


  raw.gy =
    makeInt16(buf[8], buf[9]);


  raw.gz =
    makeInt16(buf[10], buf[11]);


  uint8_t tbuf[2];


  readRegisters(
    REG_TEMP_DATA1,
    tbuf,
    2
  );


  raw.temp =
    makeInt16(
      tbuf[0],
      tbuf[1]
    );
}



// =====================================================
// READ CONVERTED DATA
// =====================================================

void ICM42607_SPI::read(Data &data) {

  RawData raw;


  readRaw(raw);


  float accelScale =
    getAccelScale();


  float gyroScale =
    getGyroScale();


  data.ax =
    raw.ax / accelScale;


  data.ay =
    raw.ay / accelScale;


  data.az =
    raw.az / accelScale;


  data.gx =
    (raw.gx / gyroScale)
    - _gyroBiasX;


  data.gy =
    (raw.gy / gyroScale)
    - _gyroBiasY;


  data.gz =
    (raw.gz / gyroScale)
    - _gyroBiasZ;


  data.temperature =
    ((float)raw.temp / 128.0f)
    + 25.0f;
}



// =====================================================
// CALIBRATE GYRO
// =====================================================

bool ICM42607_SPI::calibrateGyro(
  uint16_t samples,
  uint16_t sampleDelayMs
) {

  if (samples == 0) {

    return false;

  }


  float sumX = 0.0f;

  float sumY = 0.0f;

  float sumZ = 0.0f;


  float gyroScale =
    getGyroScale();


  _gyroBiasX = 0.0f;

  _gyroBiasY = 0.0f;

  _gyroBiasZ = 0.0f;


  RawData raw;


  for (uint8_t i = 0; i < 20; i++) {

    readRaw(raw);

    delay(sampleDelayMs);

  }


  for (uint16_t i = 0; i < samples; i++) {

    readRaw(raw);


    sumX +=
      raw.gx / gyroScale;


    sumY +=
      raw.gy / gyroScale;


    sumZ +=
      raw.gz / gyroScale;


    delay(sampleDelayMs);

  }


  _gyroBiasX =
    sumX / samples;


  _gyroBiasY =
    sumY / samples;


  _gyroBiasZ =
    sumZ / samples;


  _gyroCalibrated = true;


  resetAttitude();


  return true;
}



// =====================================================
// SET GYRO BIAS
// =====================================================

void ICM42607_SPI::setGyroBias(
  float biasX,
  float biasY,
  float biasZ
) {

  _gyroBiasX = biasX;

  _gyroBiasY = biasY;

  _gyroBiasZ = biasZ;


  _gyroCalibrated = true;
}



// =====================================================
// GET GYRO BIAS
// =====================================================

void ICM42607_SPI::getGyroBias(
  float &biasX,
  float &biasY,
  float &biasZ
) const {

  biasX = _gyroBiasX;

  biasY = _gyroBiasY;

  biasZ = _gyroBiasZ;
}



// =====================================================
// CLEAR GYRO BIAS
// =====================================================

void ICM42607_SPI::clearGyroBias() {

  _gyroBiasX = 0.0f;

  _gyroBiasY = 0.0f;

  _gyroBiasZ = 0.0f;


  _gyroCalibrated = false;
}



// =====================================================
// COMPLEMENTARY FILTER
// =====================================================

void ICM42607_SPI::setComplementaryAlpha(
  float alpha
) {

  if (alpha < 0.0f)
    alpha = 0.0f;


  if (alpha > 1.0f)
    alpha = 1.0f;


  _alpha = alpha;
}



// =====================================================
// RESET ATTITUDE
// =====================================================

void ICM42607_SPI::resetAttitude() {

  _roll = 0.0f;

  _pitch = 0.0f;

  _yaw = 0.0f;


  roll = 0.0f;

  pitch = 0.0f;

  yaw_rate = 0.0f;


  _lastUpdateUs = 0;

  _attitudeInitialized = false;
}



// =====================================================
// SET ATTITUDE
// =====================================================

void ICM42607_SPI::setAttitude(
  float newRoll,
  float newPitch,
  float newYaw
) {

  _roll = newRoll;

  _pitch = newPitch;

  _yaw = newYaw;


  roll = newRoll;

  pitch = newPitch;


  _lastUpdateUs =
    micros();


  _attitudeInitialized = true;
}



// =====================================================
// UPDATE ATTITUDE
// =====================================================

void ICM42607_SPI::updateAttitude(
  AttitudeData &att
) {

  Data data;


  // Mot lan doc SPI
  read(data);


  uint32_t nowUs =
    micros();


  float dt;


  if (_lastUpdateUs == 0) {

    dt = 0.001f;

  }

  else {

    dt =
      (nowUs - _lastUpdateUs)
      * 0.000001f;

  }


  _lastUpdateUs =
    nowUs;


  if (
    dt <= 0.0f ||
    dt > 0.1f
  ) {

    dt = 0.001f;

  }


  // ===================================================
  // ACCEL ANGLE
  // ===================================================

  float accelRoll =
    atan2f(
      data.ay,
      data.az
    ) * DEG_PER_RAD;


  float accelPitch =
    atan2f(
      -data.ax,
      sqrtf(
        data.ay * data.ay +
        data.az * data.az
      )
    ) * DEG_PER_RAD;



  // ===================================================
  // ATTITUDE CALCULATION
  // ===================================================

  if (!_attitudeInitialized) {

    _roll =
      accelRoll;


    _pitch =
      accelPitch;


    _yaw =
      0.0f;


    _attitudeInitialized =
      true;

  }

  else {

    float gyroRoll =
      _roll +
      data.gx * dt;


    float gyroPitch =
      _pitch +
      data.gy * dt;


    _roll =
      _alpha * gyroRoll +
      (1.0f - _alpha) * accelRoll;


    _pitch =
      _alpha * gyroPitch +
      (1.0f - _alpha) * accelPitch;


    _yaw +=
      data.gz * dt;

  }



  // ===================================================
  // PUBLIC VALUES
  //
  // USER CO THE DOC:
  //
  // icm.roll
  // icm.pitch
  // icm.yaw_rate
  // ===================================================

  roll =
    _roll;


  pitch =
    _pitch;


  // Gyro Z da duoc:
  // - convert sang deg/s
  // - tru gyro bias
  //
  // KHONG tich phan
  // => day chinh la yaw rate
  yaw_rate =
    data.gz;



  // ===================================================
  // ATTITUDE STRUCT OUTPUT
  // ===================================================

  att.roll =
    _roll;


  att.pitch =
    _pitch;


  att.yaw =
    _yaw;


  att.ax =
    data.ax;


  att.ay =
    data.ay;


  att.az =
    data.az;


  att.gx =
    data.gx;


  att.gy =
    data.gy;


  att.gz =
    data.gz;


  att.temperature =
    data.temperature;


  att.dt =
    dt;
}



// =====================================================
// GET ANGLES
// =====================================================

void ICM42607_SPI::getAngles(
  float &rollOut,
  float &pitchOut,
  float &yawOut
) const {

  rollOut =
    _roll;


  pitchOut =
    _pitch;


  yawOut =
    _yaw;
}



// =====================================================
// ACCEL SCALE
// =====================================================

float ICM42607_SPI::getAccelScale() const {

  switch (_accelFS) {

    case ACCEL_FS_16G:
      return 2048.0f;


    case ACCEL_FS_8G:
      return 4096.0f;


    case ACCEL_FS_4G:
      return 8192.0f;


    case ACCEL_FS_2G:
      return 16384.0f;


    default:
      return 8192.0f;

  }
}



// =====================================================
// GYRO SCALE
// =====================================================

float ICM42607_SPI::getGyroScale() const {

  switch (_gyroFS) {

    case GYRO_FS_2000DPS:
      return 16.4f;


    case GYRO_FS_1000DPS:
      return 32.8f;


    case GYRO_FS_500DPS:
      return 65.5f;


    case GYRO_FS_250DPS:
      return 131.0f;


    default:
      return 65.5f;

  }
}



// =====================================================
// READ REGISTER
// =====================================================

uint8_t ICM42607_SPI::readRegister(
  uint8_t reg
) {

  uint8_t value;


  SPISettings settings(
    _spiClock,
    MSBFIRST,
    SPI_MODE0
  );


  _spi->beginTransaction(
    settings
  );


  digitalWrite(
    _csPin,
    LOW
  );


  _spi->transfer(
    reg | 0x80
  );


  value =
    _spi->transfer(0x00);


  digitalWrite(
    _csPin,
    HIGH
  );


  _spi->endTransaction();


  return value;
}



// =====================================================
// READ REGISTERS
// =====================================================

void ICM42607_SPI::readRegisters(
  uint8_t reg,
  uint8_t *buf,
  uint8_t len
) {

  SPISettings settings(
    _spiClock,
    MSBFIRST,
    SPI_MODE0
  );


  _spi->beginTransaction(
    settings
  );


  digitalWrite(
    _csPin,
    LOW
  );


  _spi->transfer(
    reg | 0x80
  );


  for (
    uint8_t i = 0;
    i < len;
    i++
  ) {

    buf[i] =
      _spi->transfer(0x00);

  }


  digitalWrite(
    _csPin,
    HIGH
  );


  _spi->endTransaction();
}



// =====================================================
// WRITE REGISTER
// =====================================================

void ICM42607_SPI::writeRegister(
  uint8_t reg,
  uint8_t value
) {

  SPISettings settings(
    _spiClock,
    MSBFIRST,
    SPI_MODE0
  );


  _spi->beginTransaction(
    settings
  );


  digitalWrite(
    _csPin,
    LOW
  );


  _spi->transfer(
    reg & 0x7F
  );


  _spi->transfer(
    value
  );


  digitalWrite(
    _csPin,
    HIGH
  );


  _spi->endTransaction();


  delayMicroseconds(10);
}



// =====================================================
// READ MODIFY WRITE
// =====================================================

uint8_t ICM42607_SPI::readModifyWrite(
  uint8_t reg,
  uint8_t mask,
  uint8_t value
) {

  uint8_t oldValue =
    readRegister(reg);


  uint8_t newValue =
    (oldValue & ~mask) |
    (value & mask);


  writeRegister(
    reg,
    newValue
  );


  return newValue;
}



// =====================================================
// MAKE INT16
// =====================================================

int16_t ICM42607_SPI::makeInt16(
  uint8_t msb,
  uint8_t lsb
) {

  return (int16_t)(
    (uint16_t)msb << 8 |
    lsb
  );
}