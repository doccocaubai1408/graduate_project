#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>

#include <Adafruit_DPS310.h>
#include <Adafruit_INA219.h>
#include <TinyGPS++.h>

#include "ICM42607_SPI.h"


// =====================================================
// I2C
// =====================================================
#define I2C_SDA 21
#define I2C_SCL 22


// =====================================================
// DPS310
// =====================================================
Adafruit_DPS310 dps;

bool dpsAvailable = false;


// =====================================================
// INA219
// =====================================================
Adafruit_INA219 ina219;


// =====================================================
// ICM42607 - SPI
// ESP32 DOIT DevKit V1
// =====================================================
#define IMU_CS    5
#define IMU_SCK   18
#define IMU_MISO  19
#define IMU_MOSI  23

ICM42607_SPI imu(IMU_CS);

ICM42607_SPI::AttitudeData attitude;


// =====================================================
// GPS - UART2
// RX = GPIO16
// TX = GPIO17
// =====================================================
TinyGPSPlus gps;

#define GPS_RX 16
#define GPS_TX 17


// =====================================================
// Battery 5S
// =====================================================
// 5S LiPo:
// Full  = 21.0V
// Empty = 16.0V
// =====================================================
const float fullVoltage  = 21.0f;
const float emptyVoltage = 16.0f;


// =====================================================
// SETUP
// =====================================================
void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("==============================================");
    Serial.println("       ESP32 DOIT DEVKIT V1");
    Serial.println("       ICM42607 + DPS310 + GPS + INA219");
    Serial.println("==============================================");


    // =================================================
    // I2C
    // =================================================
    Wire.begin(I2C_SDA, I2C_SCL);

    Serial.println();
    Serial.println("Khoi dong I2C...");


    // =================================================
    // DPS310
    // Thu trong 5 giay
    // =================================================
    Serial.println("Dang tim DPS310 trong 5 giay...");

    unsigned long dpsStartTime = millis();

    while (millis() - dpsStartTime < 5000)
    {
        if (dps.begin_I2C(0x77))
        {
            dpsAvailable = true;
            break;
        }

        delay(100);
    }


    if (dpsAvailable)
    {
        Serial.println("DPS310 OK");

        dps.configurePressure(
            DPS310_8HZ,
            DPS310_128SAMPLES
        );

        dps.configureTemperature(
            DPS310_8HZ,
            DPS310_8SAMPLES
        );
    }
    else
    {
        Serial.println("DPS310 NOT FOUND - BO QUA");
    }


    // =================================================
    // INA219
    // =================================================
    Serial.println("Dang tim INA219...");

    if (!ina219.begin())
    {
        Serial.println("Khong tim thay INA219!");

        // INA219 van dang duoc xem la sensor bat buoc
        while (1)
        {
            delay(1000);
        }
    }

    Serial.println("INA219 OK");


    // =================================================
    // ICM42607
    // =================================================
    Serial.println("Dang tim ICM42607...");

    if (!imu.begin(
            10000000,
            IMU_SCK,
            IMU_MISO,
            IMU_MOSI))
    {
        Serial.println("Khong tim thay ICM42607!");

        while (1)
        {
            delay(1000);
        }
    }

    Serial.println("ICM42607 OK");

    Serial.print("WHO_AM_I = 0x");
    Serial.println(imu.whoAmI(), HEX);


    // =================================================
    // Complementary Filter
    // =================================================
    imu.setComplementaryAlpha(0.98f);


    // =================================================
    // Calibrate Gyro
    // =================================================
    Serial.println();
    Serial.println("----------------------------------------------");
    Serial.println("GIU ICM42607 NAM YEN");
    Serial.println("Dang calibrate gyro...");
    Serial.println("----------------------------------------------");

    delay(2000);

    if (imu.calibrateGyro(1000, 2))
    {
        Serial.println("Gyro calibration OK!");
    }
    else
    {
        Serial.println("Gyro calibration FAILED!");
    }

    imu.resetAttitude();


    // =================================================
    // GPS
    // =================================================
    Serial2.begin(
        38400,
        SERIAL_8N1,
        GPS_RX,
        GPS_TX
    );

    Serial.println("GPS UART2 OK");


    // =================================================
    // DONE
    // =================================================
    Serial.println();
    Serial.println("==============================================");

    if (dpsAvailable)
    {
        Serial.println("DPS310 : OK");
    }
    else
    {
        Serial.println("DPS310 : BO QUA");
    }

    Serial.println("ICM42607 : OK");
    Serial.println("INA219   : OK");
    Serial.println("GPS      : OK");

    Serial.println("==============================================");
    Serial.println("BAT DAU DOC SENSOR");
    Serial.println("==============================================");
}


// =====================================================
// LOOP
// =====================================================
void loop()
{
    // =================================================
    // GPS
    // Phai doc lien tuc
    // =================================================
    while (Serial2.available())
    {
        gps.encode(Serial2.read());
    }


    // =================================================
    // ICM42607
    // Update lien tuc
    // =================================================
    imu.updateAttitude(attitude);


    // =================================================
    // INA219
    // =================================================
    float busVoltage =
        ina219.getBusVoltage_V();

    float shuntVoltage =
        ina219.getShuntVoltage_mV();

    float current_mA =
        ina219.getCurrent_mA();

    float power_mW =
        ina219.getPower_mW();


    // =================================================
    // Battery percentage - 5S
    // =================================================
    float batteryPercent =
        (busVoltage - emptyVoltage) /
        (fullVoltage - emptyVoltage) *
        100.0f;


    if (batteryPercent > 100.0f)
        batteryPercent = 100.0f;

    if (batteryPercent < 0.0f)
        batteryPercent = 0.0f;


    // =================================================
    // DPS310
    // =================================================
    bool newDPSData = false;

    float temperature = 0.0f;
    float pressure_hPa = 0.0f;
    float altitude_cm = 0.0f;


    if (dpsAvailable)
    {
        if (dps.pressureAvailable())
        {
            sensors_event_t temp;
            sensors_event_t pressure;

            dps.getEvents(
                &temp,
                &pressure
            );


            temperature =
                temp.temperature;

            pressure_hPa =
                pressure.pressure;


            // -----------------------------------------
            // Tinh altitude
            // -----------------------------------------
            float altitude_m =
                44330.0f *
                (
                    1.0f -
                    pow(
                        pressure_hPa / 1013.25f,
                        0.190295f
                    )
                );


            altitude_cm =
                altitude_m * 100.0f;


            newDPSData = true;
        }
    }


    // =================================================
    // SERIAL OUTPUT
    // =================================================

    Serial.println();
    Serial.println("----------------------------------------------");


    // =================================================
    // IMU
    // =================================================
    Serial.print("ROLL: ");
    Serial.print(attitude.roll, 2);

    Serial.print(" deg | PITCH: ");
    Serial.print(attitude.pitch, 2);

    Serial.print(" deg | YAW: ");
    Serial.print(attitude.yaw, 2);

    Serial.println(" deg");


    // =================================================
    // INA219
    // =================================================
    Serial.print("VBUS: ");
    Serial.print(busVoltage, 3);

    Serial.print(" V | CURRENT: ");
    Serial.print(current_mA, 1);

    Serial.print(" mA | POWER: ");
    Serial.print(power_mW, 1);

    Serial.print(" mW | BAT: ");
    Serial.print(batteryPercent, 1);

    Serial.println(" %");


    // =================================================
    // DPS310
    // =================================================
    if (dpsAvailable)
    {
        if (newDPSData)
        {
            Serial.print("TEMP: ");
            Serial.print(temperature, 2);

            Serial.print(" C | PRESS: ");
            Serial.print(pressure_hPa, 3);

            Serial.print(" hPa | ALT: ");
            Serial.print(altitude_cm, 2);

            Serial.println(" cm");
        }
    }
    else
    {
        Serial.println("DPS310: BO QUA");
    }


    // =================================================
    // GPS
    // =================================================
    if (gps.location.isValid())
    {
        Serial.print("GPS: ");

        Serial.print(
            gps.location.lat(),
            6
        );

        Serial.print(", ");

        Serial.println(
            gps.location.lng(),
            6
        );
    }
    else
    {
        Serial.println("GPS: NO FIX");
    }


    delay(1000);
}