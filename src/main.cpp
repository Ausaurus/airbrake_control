#include "Arduino.h"
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_HMC5883_U.h>
#include "ITG3200.h"
#include <MS5611.h>
#include "MadgwickAHRS.h"
#include <RadioLib.h>
#include <PWMServo.h>

#define SERIAL_BAUD 500000
#define IMU_RATE_HZ 500
#define BARO_RATE_HZ 50
#define PRINT_RATE_HZ 200
#define LORA_RATE_HZ 10

#define ADXL345_ADDR 0x53
#define ITG3200_ADDR 0x69
#define HMC5883L_ADDR 0x1E
#define BARO_ADDR_GND 0x77
#define BARO_ADDR_VCC 0x76

#define KF_Q_ALT 0.02f
#define KF_Q_VEL 0.05f
#define KF_Q_BIAS 0.0001f
#define KF_R_BARO 0.3f
#define BARO_LPF_ALPHA 0.3f


//  SERVO (AIRBRAKE)

#define SERVO_PIN 3
#define SERVO_OPEN 30
#define SERVO_CLOSED 80
#define SERVO_STEP_MS 150

//  LORA PINS

#define LORA_NSS 10
#define LORA_DIO1 2
#define LORA_RST 9
#define LORA_BUSY 8
#define LORA_RXEN 6
#define LORA_TXEN 7

// IMU

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(23456);
ITG3200 gyro;
MS5611 baro1(BARO_ADDR_GND);
MS5611 baro2(BARO_ADDR_VCC);
Madgwick ahrs;
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY); // used for radio transmit
PWMServo airbrake;


//  LORA TX — non-blocking

volatile bool loraTxDone = true;

void onTxDone() {
  digitalWrite(LORA_TXEN, LOW);
  loraTxDone = true;
}

// ─────────────────────────────────────────────
//  COMPACT TELEMETRY PACKET  — 26 bytes
//  scaled int16_t instead of float to halve size
//  allows SF8 (~60ms airtime vs 330ms at SF9)
//
//  Scaling:
//    roll/pitch/yaw : ×100  → 0.01°  res,  ±327.67°
//    ax/ay/az       : ×1000 → 0.001g res,  ±32.767g
//    alt/baroRaw    : ×10   → 0.1m   res,  ±3276.7m
//    vel            : ×100  → 0.01   res,  ±327.67 m/s
//    accelVert      : ×100  → 0.01   res,  ±327.67 m/s²
// ─────────────────────────────────────────────
struct __attribute__((packed)) TelemetryPacket {
  uint32_t time_ms;     // 4 bytes
  int16_t roll_cd;      // 2  centidegrees
  int16_t pitch_cd;     // 2
  int16_t yaw_cd;       // 2
  int16_t ax_mg;        // 2  milli-g
  int16_t ay_mg;        // 2
  int16_t az_mg;        // 2
  int16_t alt_dm;       // 2  decimetres (0.1m)
  int16_t vel_cms;      // 2  cm/s
  int16_t accelV_cds2;  // 2  cm/s²
  int16_t baro_dm;      // 2  decimetres
  uint8_t servoPos;     // 1
  uint8_t servoStatus;  // 1
};                      // total = 26 bytes

TelemetryPacket txPkt;
bool loraOk = false;


//  SERVO STATE (30 = open. 80 = close)

enum ServoStatus { OPEN = 0,
                   OPENING = 1,
                   CLOSED = 2,
                   CLOSING = 3 };

int servoPos = SERVO_OPEN;
ServoStatus servoStatus = OPEN;
bool servoDir = true;
uint32_t lastServoMillis = 0;

const char* servoStatusStr() {
  switch (servoStatus) {
    case OPEN: return "OPEN";
    case OPENING: return "OPENING";
    case CLOSED: return "CLOSED";
    case CLOSING: return "CLOSING";
  }
  return "UNKNOWN";
}


//  KALMAN FILTER

struct {
  float x[3];
  float P[3][3];
} kf;

void kf_init() {
  kf.x[0] = kf.x[1] = kf.x[2] = 0.0f;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      kf.P[i][j] = 0.0f;
  kf.P[0][0] = 10.0f;
  kf.P[1][1] = 10.0f;
  kf.P[2][2] = 1.0f;
}

void kf_predict(float az_world, float dt) {
  float dt2 = dt * dt;
  float a = az_world - kf.x[2];
  kf.x[0] += kf.x[1] * dt + 0.5f * a * dt2;
  kf.x[1] += a * dt;

  float p00 = kf.P[0][0], p01 = kf.P[0][1], p02 = kf.P[0][2];
  float p10 = kf.P[1][0], p11 = kf.P[1][1], p12 = kf.P[1][2];
  float p20 = kf.P[2][0], p21 = kf.P[2][1], p22 = kf.P[2][2];

  float fp00 = p00 + dt * p10 - 0.5f * dt2 * p20;
  float fp01 = p01 + dt * p11 - 0.5f * dt2 * p21;
  float fp02 = p02 + dt * p12 - 0.5f * dt2 * p22;
  float fp10 = p10 - dt * p20;
  float fp11 = p11 - dt * p21;
  float fp12 = p12 - dt * p22;

  kf.P[0][0] = fp00 + dt * fp01 - 0.5f * dt2 * fp02 + KF_Q_ALT;
  kf.P[0][1] = fp01 - dt * fp02;
  kf.P[0][2] = fp02;
  kf.P[1][0] = fp10 + dt * fp11 - 0.5f * dt2 * fp12;
  kf.P[1][1] = fp11 - dt * fp12 + KF_Q_VEL;
  kf.P[1][2] = fp12;
  kf.P[2][0] = p20 + dt * p21 - 0.5f * dt2 * p22;
  kf.P[2][1] = p21 - dt * p22;
  kf.P[2][2] = p22 + KF_Q_BIAS;
  kf.P[1][0] = kf.P[0][1];
  kf.P[2][0] = kf.P[0][2];
  kf.P[2][1] = kf.P[1][2];
}

void kf_update(float baro_alt) {
  float innov = baro_alt - kf.x[0];
  float S = kf.P[0][0] + KF_R_BARO;
  if (S < 1e-9f) return;

  float K0 = kf.P[0][0] / S;
  float K1 = kf.P[1][0] / S;
  float K2 = kf.P[2][0] / S;

  kf.x[0] += K0 * innov;
  kf.x[1] += K1 * innov;
  kf.x[2] += K2 * innov;

  float IKH[3][3] = {
    { 1.0f - K0, 0.0f, 0.0f },
    { -K1, 1.0f, 0.0f },
    { -K2, 0.0f, 1.0f }
  };
  float tmp[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      tmp[i][j] = 0.0f;
      for (int k = 0; k < 3; k++) tmp[i][j] += IKH[i][k] * kf.P[k][j];
    }
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      kf.P[i][j] = 0.0f;
      for (int k = 0; k < 3; k++) kf.P[i][j] += tmp[i][k] * IKH[j][k];
    }
  kf.P[0][0] += K0 * K0 * KF_R_BARO;
  kf.P[0][1] += K0 * K1 * KF_R_BARO;
  kf.P[0][2] += K0 * K2 * KF_R_BARO;
  kf.P[1][0] += K1 * K0 * KF_R_BARO;
  kf.P[1][1] += K1 * K1 * KF_R_BARO;
  kf.P[1][2] += K1 * K2 * KF_R_BARO;
  kf.P[2][0] += K2 * K0 * KF_R_BARO;
  kf.P[2][1] += K2 * K1 * KF_R_BARO;
  kf.P[2][2] += K2 * K2 * KF_R_BARO;
}


//  VERTICAL ACCELERATION

float computeVerticalAccel(float roll_deg, float pitch_deg,
                           float ax_g, float ay_g, float az_g) {
  const float G = 9.80665f;
  float r = radians(roll_deg), p = radians(pitch_deg);
  float cp = cosf(p), sp = sinf(p), cr = cosf(r), sr = sinf(r);
  return (-sp) * (ax_g * G) + (cp * sr) * (ay_g * G) + (cp * cr) * (az_g * G) - G;
}


//  BAROMETER

float baroLpfAlt = 0.0f;
bool baro1Ok = false, baro2Ok = false;

float readFilteredBaroAltitude() {
  float sumAlt = 0.0f;
  int count = 0;
  if (baro1Ok && baro1.read() == MS5611_READ_OK) {
    float a = baro1.getAltitude(1013.25);
    if (fabsf(a) < 12000.0f) {
      sumAlt += a;
      count++;
    }
  }
  if (baro2Ok && baro2.read() == MS5611_READ_OK) {
    float a = baro2.getAltitude(1013.25);
    if (fabsf(a) < 12000.0f) {
      sumAlt += a;
      count++;
    }
  }
  if (count == 0) return baroLpfAlt;
  float rawAlt = sumAlt / count;
  if (fabsf(rawAlt - baroLpfAlt) > 500.0f && millis() > 5000) return baroLpfAlt;
  baroLpfAlt = BARO_LPF_ALPHA * rawAlt + (1.0f - BARO_LPF_ALPHA) * baroLpfAlt;
  return baroLpfAlt;
}

void warmupBarometer() {
  Serial.println("# Baro warmup -- hold still...");
  uint32_t end = millis() + 3000;
  while (millis() < end) {
    if (baro1Ok) baro1.read();
    if (baro2Ok) baro2.read();
    delay(10);
  }
  float sum = 0.0f;
  int n = 0;
  for (int i = 0; i < 100; i++) {
    if (baro1Ok && baro1.read() == MS5611_READ_OK) {
      sum += baro1.getAltitude(1013.25);
      n++;
    }
    if (baro2Ok && baro2.read() == MS5611_READ_OK) {
      sum += baro2.getAltitude(1013.25);
      n++;
    }
    delay(10);
  }
  if (n > 0) {
    baroLpfAlt = sum / n;
    Serial.printf("# Sea-level alt estimate: %.2f m\n", baroLpfAlt);
  }
}

//  GYRO CALIBRATION

float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;

void calibrateGyro(int samples = 500) {
  Serial.println("# Gyro cal -- hold still...");
  double sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < samples; i++) {
    sx += gyro.getRotationX();
    sy += gyro.getRotationY();
    sz += gyro.getRotationZ();
    delayMicroseconds(2000);
  }
  gyroBiasX = (float)(sx / samples);
  gyroBiasY = (float)(sy / samples);
  gyroBiasZ = (float)(sz / samples);
  Serial.printf("# Gyro bias (raw): X=%.1f  Y=%.1f  Z=%.1f\n",
                gyroBiasX, gyroBiasY, gyroBiasZ);
}


//  TIMING

elapsedMicros imuTimer;
elapsedMillis baroTimer;
elapsedMillis printTimer;
elapsedMillis loraTimer;

const uint32_t IMU_PERIOD_US = 1000000UL / IMU_RATE_HZ;
const uint32_t BARO_PERIOD_MS = 1000UL / BARO_RATE_HZ;
const uint32_t PRINT_PERIOD_MS = 1000UL / PRINT_RATE_HZ;
const uint32_t LORA_PERIOD_MS = 1000UL / LORA_RATE_HZ;


//  STATE

float roll = 0, pitch = 0, yaw = 0;
float ax_g = 0, ay_g = 0, az_g = 0;
float accelVertical = 0;
float lastBaroAlt = 0;


//  SETUP

void setup() {
  Serial.begin(SERIAL_BAUD);
  while (!Serial && millis() < 3000)
    ;

  Wire.begin();
  Wire.setClock(400000);

  if (!accel.begin()) {
    Serial.println("# FATAL: ADXL345 not found");
    while (1)
      ;
  }
  accel.setRange(ADXL345_RANGE_16_G);
  accel.setDataRate(ADXL345_DATARATE_800_HZ);
  Serial.println("# ADXL345 OK");

  gyro.initialize();
  Serial.println("# ITG3200 OK");

  if (!mag.begin()) {
    Serial.println("# FATAL: HMC5883L not found");
    while (1)
      ;
  }
  Serial.println("# HMC5883L OK");

  baro1Ok = baro1.begin();
  baro2Ok = baro2.begin();
  if (!baro1Ok) Serial.println("# WARNING: MS5611 #1 (0x77) not found");
  else Serial.println("# MS5611 #1 (0x77) OK");
  if (!baro2Ok) Serial.println("# WARNING: MS5611 #2 (0x76) not found");
  else Serial.println("# MS5611 #2 (0x76) OK");
  if (!baro1Ok && !baro2Ok) {
    Serial.println("# FATAL: no barometers");
    while (1)
      ;
  }
  if (baro1Ok) baro1.setOversampling(OSR_HIGH);
  if (baro2Ok) baro2.setOversampling(OSR_HIGH);

  // Servo 
  airbrake.attach(SERVO_PIN);
  airbrake.write(SERVO_OPEN);
  servoPos = SERVO_OPEN;
  servoStatus = OPEN;
  lastServoMillis = millis();
  Serial.println("# Airbrake servo OK  (pin 3, OPEN)");

  // LORA
  pinMode(LORA_RXEN, OUTPUT);
  pinMode(LORA_TXEN, OUTPUT);
  digitalWrite(LORA_RXEN, LOW);
  digitalWrite(LORA_TXEN, LOW);

  SPI.begin();

  int loraState = radio.begin(868.0, 125.0, 8);  // SF8 — ~60ms airtime at 26 bytes
  if (loraState != RADIOLIB_ERR_NONE) {
    Serial.printf("# WARNING: LoRa init failed (code %d) — no telemetry\n", loraState);
    loraOk = false;
  } else {
    radio.explicitHeader();
    radio.setCRC(true);
    radio.setCodingRate(8);
    radio.setOutputPower(22);
    radio.setDio1Action(onTxDone);
    loraOk = true;
    Serial.println("# LoRa OK  (868 MHz, SF8, BW125, CR4/8, 22 dBm)");
    Serial.printf("# Packet size: %d bytes\n", (int)sizeof(TelemetryPacket));
  }

  calibrateGyro(500);
  ahrs.begin(IMU_RATE_HZ);
  warmupBarometer();

  kf_init();
  kf.x[0] = baroLpfAlt;

  // Full precision on serial — nothing dropped
  Serial.println("# timestamp_ms,roll,pitch,yaw,"
                 "ax_g,ay_g,az_g,"
                 "altitude_msl,velocity_ms,accel_vertical_ms2,"
                 "kf_bias,baro_raw_msl,P00,P11,"
                 "servo_pos,servo_status");

  imuTimer = baroTimer = printTimer = loraTimer = 0;
}


void loop() {

  // IMU + Kalman predict  (500 Hz)
  if (imuTimer >= IMU_PERIOD_US) {
    float dt = (float)imuTimer * 1e-6f;
    imuTimer = 0;
    if (dt <= 0.0f || dt > 0.05f) dt = 1.0f / IMU_RATE_HZ;

    sensors_event_t aEvent;
    accel.getEvent(&aEvent);
    ax_g = aEvent.acceleration.x / 9.80665f;
    ay_g = aEvent.acceleration.y / 9.80665f;
    az_g = aEvent.acceleration.z / 9.80665f;

    float gx = ((gyro.getRotationX() - gyroBiasX) / 14.375f) * DEG_TO_RAD;
    float gy = ((gyro.getRotationY() - gyroBiasY) / 14.375f) * DEG_TO_RAD;
    float gz = ((gyro.getRotationZ() - gyroBiasZ) / 14.375f) * DEG_TO_RAD;

    sensors_event_t mEvent;
    mag.getEvent(&mEvent);
    float mx = mEvent.magnetic.x;
    float my = mEvent.magnetic.y;
    float mz = mEvent.magnetic.z;

    ahrs.update(gx, gy, gz, ax_g, ay_g, az_g, mx, my, mz);
    roll = ahrs.getRoll();
    pitch = ahrs.getPitch();
    yaw = ahrs.getYaw();

    accelVertical = computeVerticalAccel(roll, pitch, ax_g, ay_g, az_g);
    kf_predict(accelVertical, dt);
  }

  //  Baro + Kalman update  (50 Hz)
  if (baroTimer >= BARO_PERIOD_MS) {
    baroTimer = 0;
    lastBaroAlt = readFilteredBaroAltitude();
    kf_update(lastBaroAlt);
  }

  // Airbrake servo
  uint32_t now = millis();
  if (now - lastServoMillis >= SERVO_STEP_MS) {
    lastServoMillis = now;
    if (servoDir) {
      if (servoPos < SERVO_CLOSED) {
        servoPos++;
        airbrake.write(servoPos);
        servoStatus = CLOSING;
      } else {
        servoStatus = CLOSED;
        servoDir = false;
        Serial.println("# Airbrake -- CLOSED");
      }
    } else {
      if (servoPos > SERVO_OPEN) {
        servoPos--;
        airbrake.write(servoPos);
        servoStatus = OPENING;
      } else {
        servoStatus = OPEN;
        servoDir = true;
        Serial.println("# Airbrake -- OPEN");
      }
    }
  }

  // CSV serial output  (200 Hz)
  if (printTimer >= PRINT_PERIOD_MS) {
    printTimer = 0;
    Serial.printf("%lu,%.2f,%.2f,%.2f,"
                  "%.4f,%.4f,%.4f,"
                  "%.3f,%.3f,%.4f,"
                  "%.5f,%.3f,%.5f,%.5f,"
                  "%d,%s\n",
                  millis(),
                  roll, pitch, yaw,
                  ax_g, ay_g, az_g,
                  kf.x[0], kf.x[1], accelVertical,
                  kf.x[2], lastBaroAlt,
                  kf.P[0][0], kf.P[1][1],
                  servoPos, servoStatusStr());
  }

  // LoRa telemetry  (10 Hz, NON-BLOCKING, 26 bytes)
  if (loraOk && loraTimer >= LORA_PERIOD_MS) {
    loraTimer = 0;

    if (loraTxDone) {
      radio.finishTransmit();
      loraTxDone = false;

      // Pack floats → scaled int16_t to shrink packet
      txPkt.time_ms = millis();
      txPkt.roll_cd = (int16_t)constrain(roll * 100.0f, -32767, 32767);
      txPkt.pitch_cd = (int16_t)constrain(pitch * 100.0f, -32767, 32767);
      txPkt.yaw_cd = (int16_t)constrain(yaw * 100.0f, -32767, 32767);
      txPkt.ax_mg = (int16_t)constrain(ax_g * 1000.0f, -32767, 32767);
      txPkt.ay_mg = (int16_t)constrain(ay_g * 1000.0f, -32767, 32767);
      txPkt.az_mg = (int16_t)constrain(az_g * 1000.0f, -32767, 32767);
      txPkt.alt_dm = (int16_t)constrain(kf.x[0] * 10.0f, -32767, 32767);
      txPkt.vel_cms = (int16_t)constrain(kf.x[1] * 100.0f, -32767, 32767);
      txPkt.accelV_cds2 = (int16_t)constrain(accelVertical * 100.0f, -32767, 32767);
      txPkt.baro_dm = (int16_t)constrain(lastBaroAlt * 10.0f, -32767, 32767);
      txPkt.servoPos = (uint8_t)servoPos;
      txPkt.servoStatus = (uint8_t)servoStatus;

      digitalWrite(LORA_TXEN, HIGH);
      digitalWrite(LORA_RXEN, LOW);

      int state = radio.startTransmit((uint8_t*)&txPkt, sizeof(txPkt));

      if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("# LoRa TX error: %d\n", state);
        loraTxDone = true;
        digitalWrite(LORA_TXEN, LOW);
      }
    }
  }
}
