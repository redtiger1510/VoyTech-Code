#include <Wire.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>
#include <Adafruit_LSM9DS1.h>
#include <LoRa.h>
#include <Adafruit_GPS.h>
#include <SD.h>

#define GPSSerial Serial1
#define motor_pwm 2
#define motor_ain1 3
#define motor_ain2 A0
#define SD_CS 4

#define SEALEVELPRESSURE_HPA (1002)

#define BUFFER_SIZE 50
#define STRING_BUFFER_SIZE 1000
#define CALIBRATION_SAMPLES 200

// ===== SPIN CONTROL SETTINGS =====
#define SPIN_THRESHOLD 20.0
#define SPIN_SUSTAIN_MS 500
#define MAX_MOTOR_SPEED 255

// Height window for motor activation (meters)
#define MIN_ALTITUDE 500.0
#define MAX_ALTITUDE 1000.0


#define PID_KP 5.0
#define PID_KI 0.1
#define PID_KD 0.5
// =================================

Adafruit_BME680 bme;
Adafruit_GPS GPS(&GPSSerial);
Adafruit_LSM9DS1 lsm = Adafruit_LSM9DS1();

// Gyro calibration offsets
float gyroOffsetX = 0.0;
float gyroOffsetY = 0.0;
float gyroOffsetZ = 0.0;

// PID state
float pidIntegral = 0.0;
float pidLastError = 0.0;
unsigned long pidLastTime = 0;

// Spin detection
float spinRate = 0.0;
bool isSpinning = false;
bool spinAboveThreshold = false;
unsigned long spinStartTime = 0;

// Altitude tracking for descent detection
float lastAltitude = 0.0;
bool isDescending = false;
unsigned long altitudeTimer = 0;

// Timers
unsigned long loraTimer = 0;
unsigned long sdFlushTimer = 0;

// Manual motor control


struct IMUSample {
  unsigned long timestamp;
  float accelX, accelY, accelZ;
  float gyroX, gyroY, gyroZ;
};

IMUSample imuBuffer[BUFFER_SIZE];
int bufferIndex = 0;
String dataString;
File dataFile;
bool fileOpen = false;

void motorCW(int speed);
void motorCCW(int speed);
void motorStop();
void readIMUAndBuffer();
void writeBufferToSD();
void updateSpinControl(float altitude);
void calibrateGyro();
float toDecimalDegrees(float nmeaCoord, char direction);
String getGPSTimeString();

void setup() {
  Serial.begin(9600);
  while (!Serial && millis() < 3000);

  Wire.begin();
  Wire.setClock(400000);

  
  if (!LoRa.begin(868E6)) {
    while(1);
  }
  LoRa.setTxPower(20);
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(250E3);
  LoRa.setCodingRate4(5);

  
  if (bme.begin()) {
    bme.setTemperatureOversampling(BME680_OS_2X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_2X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(0, 0);
  }

 
  if (lsm.begin()) {
    lsm.setupAccel(lsm.LSM9DS1_ACCELRANGE_2G, lsm.LSM9DS1_ACCELDATARATE_952HZ);
    lsm.setupGyro(lsm.LSM9DS1_GYROSCALE_245DPS);
    lsm.setupMag(lsm.LSM9DS1_MAGGAIN_4GAUSS);
    calibrateGyro();
  }

  
  pinMode(motor_pwm, OUTPUT);
  pinMode(motor_ain1, OUTPUT);
  pinMode(motor_ain2, OUTPUT);
  

  
  pinMode(7, OUTPUT);
  digitalWrite(7, HIGH);
  delay(100);

  if (SD.begin(SD_CS)) {
    dataFile = SD.open("imu_data.csv", O_CREAT | O_WRITE | O_APPEND);
    if (dataFile) {
      fileOpen = true;
      if (dataFile.size() == 0) {
        dataFile.println("elapsed_ms,accelX,accelY,accelZ,gyroX,gyroY,gyroZ");
      }
      dataFile.flush();
    }
  }

  // Initialize GPS
  GPS.begin(9600);
  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);
  GPS.sendCommand(PGCMD_ANTENNA);

  dataString.reserve(STRING_BUFFER_SIZE);

 
  if (bme.performReading()) {
    lastAltitude = bme.readAltitude(SEALEVELPRESSURE_HPA);
  }
  altitudeTimer = millis();

  delay(1000);
}

void calibrateGyro() {
  float sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    lsm.read();
    sensors_event_t accel, gyro, mag, temp;
    lsm.getEvent(&accel, &gyro, &temp, &mag);
    sumX += gyro.gyro.x;
    sumY += gyro.gyro.y;
    sumZ += gyro.gyro.z;
    delay(5);
  }
  gyroOffsetX = sumX / CALIBRATION_SAMPLES;
  gyroOffsetY = sumY / CALIBRATION_SAMPLES;
  gyroOffsetZ = sumZ / CALIBRATION_SAMPLES;
}

void loop() {


  
  GPS.read();
  if (GPS.newNMEAreceived()) {
    GPS.parse(GPS.lastNMEA());
  }

  
  readIMUAndBuffer();

  
  if (millis() - altitudeTimer > 500) {
    altitudeTimer = millis();
    if (bme.performReading()) {
      float currentAltitude = bme.readAltitude(SEALEVELPRESSURE_HPA);
      isDescending = (currentAltitude < lastAltitude);
      lastAltitude = currentAltitude;
    }
  }

  
  
  updateSpinControl(lastAltitude);
  

  // SD write
  if (bufferIndex >= BUFFER_SIZE) {
    writeBufferToSD();
  }
  if (millis() - sdFlushTimer > 2000) {
    sdFlushTimer = millis();
    if (bufferIndex > 0) writeBufferToSD();
    if (fileOpen) dataFile.flush();
  }

  // LoRa packet every second
  if (millis() - loraTimer > 1000) {
    loraTimer = millis();
    if (bme.performReading()) {
      float altitude = bme.readAltitude(SEALEVELPRESSURE_HPA);
      String gpsTime = getGPSTimeString();

      LoRa.beginPacket();
      LoRa.print("Time:"); LoRa.println(gpsTime);
      LoRa.print("Temp:"); LoRa.print(bme.temperature); LoRa.println("C");
      LoRa.print("Pres:"); LoRa.print(bme.pressure / 100.0); LoRa.println("hPa");
      LoRa.print("Humi:"); LoRa.print(bme.humidity); LoRa.println("%");
      LoRa.print("Alt:"); LoRa.print(altitude); LoRa.println("m");
      

      if (GPS.fix) {
        float lat = toDecimalDegrees(GPS.latitude, GPS.lat);
        float lon = toDecimalDegrees(GPS.longitude, GPS.lon);
        LoRa.print("Lat:"); LoRa.println(lat, 6);
        LoRa.print("Lon:"); LoRa.println(lon, 6);
        LoRa.print("Spd:"); LoRa.print(GPS.speed); LoRa.println("kn");
      }

      LoRa.endPacket();
    }
  }
}

void updateSpinControl(float altitude) {
  if (bufferIndex == 0) return;

  int idx = bufferIndex - 1;
  float gx = imuBuffer[idx].gyroX;
  float gy = imuBuffer[idx].gyroY;
  float gz = imuBuffer[idx].gyroZ;

  spinRate = sqrt(gx * gx + gy * gy + gz * gz);

  
  
  if (!motorAllowed) {
    motorStop();
    isSpinning = false;
    spinAboveThreshold = false;
    pidIntegral = 0.0;
    pidLastError = 0.0;
    return;
  }

  if (spinRate > SPIN_THRESHOLD) {
    if (!spinAboveThreshold) {
      spinAboveThreshold = true;
      spinStartTime = millis();
    }

    if (!isSpinning && (millis() - spinStartTime >= SPIN_SUSTAIN_MS)) {
      isSpinning = true;
    }

    if (isSpinning) {
      
      float error = spinRate; 
      unsigned long now = millis();
      float dt = (now - pidLastTime) / 1000.0;
      if (dt <= 0 || dt > 1.0) dt = 0.01;
      pidLastTime = now;

      pidIntegral += error * dt;
      float derivative = (error - pidLastError) / dt;
      pidLastError = error;

      pidIntegral = constrain(pidIntegral, -100.0, 100.0);

      float pidOutput = (PID_KP * error) + (PID_KI * pidIntegral) + (PID_KD * derivative);
      int motorSpeed = constrain((int)abs(pidOutput), 0, MAX_MOTOR_SPEED);

      
      if (gz > 0) {
        motorCW(motorSpeed);
      } else {
        motorCCW(motorSpeed);
      }
    }
  } else {
    if (isSpinning) {
      isSpinning = false;
      motorStop();
      pidIntegral = 0.0;
      pidLastError = 0.0;
    } else if (spinAboveThreshold) {
      
    }
    spinAboveThreshold = false;
    motorStop();
  }
}

void readIMUAndBuffer() {
  if (bufferIndex >= BUFFER_SIZE) {
    bufferIndex = 0;
  }

  lsm.read();
  sensors_event_t accel, gyro, mag, temp;
  lsm.getEvent(&accel, &gyro, &temp, &mag);

  imuBuffer[bufferIndex].timestamp = millis();
  imuBuffer[bufferIndex].accelX = accel.acceleration.x;
  imuBuffer[bufferIndex].accelY = accel.acceleration.y;
  imuBuffer[bufferIndex].accelZ = accel.acceleration.z;
  imuBuffer[bufferIndex].gyroX = gyro.gyro.x - gyroOffsetX;
  imuBuffer[bufferIndex].gyroY = gyro.gyro.y - gyroOffsetY;
  imuBuffer[bufferIndex].gyroZ = gyro.gyro.z - gyroOffsetZ;

  bufferIndex++;
}

void writeBufferToSD() {
  if (!fileOpen || bufferIndex == 0) return;

  String gpsTime = getGPSTimeString();
  dataString = "";

  for (int i = 0; i < bufferIndex; i++) {
    dataString += gpsTime;
    dataString += ",";
    dataString += String(imuBuffer[i].timestamp);
    dataString += ",";
    dataString += String(imuBuffer[i].accelX, 3);
    dataString += ",";
    dataString += String(imuBuffer[i].accelY, 3);
    dataString += ",";
    dataString += String(imuBuffer[i].accelZ, 3);
    dataString += ",";
    dataString += String(imuBuffer[i].gyroX, 3);
    dataString += ",";
    dataString += String(imuBuffer[i].gyroY, 3);
    dataString += ",";
    dataString += String(imuBuffer[i].gyroZ, 3);
    dataString += "\n";
  }

  dataFile.print(dataString);
  bufferIndex = 0;
}

String getGPSTimeString() {
  if (GPS.fix) {
    String t = "";
    if (GPS.hour < 10) t += "0";
    t += String(GPS.hour); t += ":";
    if (GPS.minute < 10) t += "0";
    t += String(GPS.minute); t += ":";
    if (GPS.seconds < 10) t += "0";
    t += String(GPS.seconds);
    return t;
  } else {
    return "ms:" + String(millis());
  }
}

float toDecimalDegrees(float nmeaCoord, char direction) {
  int degrees = (int)(nmeaCoord / 100);
  float minutes = nmeaCoord - (degrees * 100);
  float decimal = degrees + (minutes / 60.0);
  if (direction == 'S' || direction == 'W') decimal = -decimal;
  return decimal;
}

void motorCW(int speed) {
  digitalWrite(motor_ain1, HIGH);
  digitalWrite(motor_ain2, LOW);
  analogWrite(motor_pwm, speed);
}

void motorCCW(int speed) {
  digitalWrite(motor_ain1, LOW);
  digitalWrite(motor_ain2, HIGH);
  analogWrite(motor_pwm, speed);
}

void motorStop() {
  digitalWrite(motor_ain1, LOW);
  digitalWrite(motor_ain2, LOW);
  analogWrite(motor_pwm, 0);
}
