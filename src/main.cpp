#include <Arduino.h>
#include <SD.h>
#include <Servo.h>
#include <ICM42688.h>
#include <MS5611.h>
#include <KalmanFilter.h>
#include <madgwickFilter.h>

typedef struct
{
    double Kp;   // Altitude Gain
    double Kv;   // Velocity Gain (0.01 in diagram)
    double bias; // Constant (0.5 in diagram)

    double setpoint_alt; // From CSV
    double setpoint_vel; // From CSV

    double control_output; // Resulting Cd
    double min_output;     // Saturation Min
    double max_output;     // Saturation Max
} PDController;

PDController brake_controller;
Servo myServo;
ICM42688 IMU(Wire, 0x68);
MS5611 baro1(0x77);
MS5611 baro2(0x76);
KalmanFilter kalman;

#define Z_VARIANCE 1000.0f
#define ZACCEL_VARIANCE 100.0f
#define ZACCELBIAS_VARIANCE 1.0f
#define MEDIAN_SIZE 5

const double dt = 0.01; // 10 ms sampling time
unsigned long last_compute = 0;
const float servo_speed = 500;
const float servo_pin = 9;

// CSV storage
const int MAX_ROWS = 5000;
float timeArr[MAX_ROWS];
float altitudeArr[MAX_ROWS];
float velocityArr[MAX_ROWS];
int dataCount = 0;

// sensor variables and arrays
float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
float beta = 0.6f;
float accelBias = 0.0f;
float smoothedAlt = 0.0f; // NEW: For pre-filtering barometer
float baroBuffer[MEDIAN_SIZE];
int bufferIndex = 0;

void PD_Init(PDController *pd, double Kp, double Kd,
             double min_out, double max_out, double bias);

double PD_Compute(PDController *pd, double actual_value, double actual_vel);
float imu_GravityCompensatedAccel(float ax, float ay, float az, float *q);
float getMedian(float *array, int size);

// -------------------------------------------
// Read CSV from SD card
// -------------------------------------------
void loadCSV()
{
    File file = SD.open("flight.csv");
    if (!file)
    {
        Serial.println("Failed to open CSV!");
        return;
    }

    Serial.println("Loading CSV...");

    String line;
    bool skipHeader = true;

    while (file.available() && dataCount < MAX_ROWS)
    {
        line = file.readStringUntil('\n');

        if (skipHeader)
        {
            skipHeader = false; // skip first line
            continue;
        }

        // Parse CSV line: time, altitude, velocity
        int comma1 = line.indexOf(',');
        int comma2 = line.indexOf(',', comma1 + 1);

        if (comma1 < 0 || comma2 < 0)
            continue;

        timeArr[dataCount] = line.substring(0, comma1).toFloat();
        altitudeArr[dataCount] = line.substring(comma1 + 1, comma2).toFloat();
        velocityArr[dataCount] = line.substring(comma2 + 1).toFloat();

        dataCount++;
    }

    file.close();

    Serial.print("CSV loaded. Rows: ");
    Serial.println(dataCount);
}

// -------------------------------------------
// Setup
// -------------------------------------------
void setup()
{
    Serial.begin(115200);
    delay(1000);

    if (!SD.begin(BUILTIN_SDCARD))
    {
        Serial.println("SD Card init failed!");
        return;
    }

    loadCSV();

    PD_Init(&brake_controller,
            0.005, // Kp
            0.01,  // Kv
            0.374, // min output
            0.8,   // max output
            0.5);  // bias
    myServo.attach(servo_pin);

    if (IMU.begin() < 0)
    {
        Serial.println("IMU Fail");
        while (1)
            ;
    }

    Wire.begin();
    Wire.setClock(100000); // Good idea for stability
    baro1.begin();
    baro2.begin();
    pinMode(LED_BUILTIN, OUTPUT);

    // --- Calibration ---
    Serial.println("Calibrating... DO NOT MOVE");
    digitalWrite(LED_BUILTIN, HIGH);

    float accelSum = 0;
    float baroSum = 0;
    int samples = 200;

    // FIX 2: Prime the buffer so it doesn't start at 0
    baro1.read();
    baro2.read();
    float startAlt = (baro1.getAltitude() + baro2.getAltitude()) / 2.0f;
    for (int i = 0; i < MEDIAN_SIZE; i++)
    {
        baroBuffer[i] = startAlt;
    }

    for (int i = 0; i < samples; i++)
    {
        // ... (Your existing calibration loop is fine) ...
        IMU.getAGT();
        baro1.read();
        baro2.read();

        // Madgwick Logic ...
        float fax = IMU.accX();
        float fay = IMU.accY();
        float faz = IMU.accZ();
        float fgx = IMU.gyrX() * (PI / 180.0f);
        float fgy = IMU.gyrY() * (PI / 180.0f);
        float fgz = IMU.gyrZ() * (PI / 180.0f);
        if (abs(fgz) < 0.02f)
            fgz = 0;
        imu_filter(fax, fay, faz, fgx, fgy, fgz);

        float q[4] = {q_est.q1, q_est.q2, q_est.q3, q_est.q4};
        accelSum += imu_GravityCompensatedAccel(fax, fay, faz, q);

        // Keep priming buffer during calibration to be safe
        float avgRaw = (baro1.getAltitude() + baro2.getAltitude()) / 2.0f;
        baroBuffer[bufferIndex] = avgRaw;
        bufferIndex = (bufferIndex + 1) % MEDIAN_SIZE;

        baroSum += avgRaw; // Accumulate for initial Kalman setting
        delay(10);
    }

    accelBias = accelSum / samples;
    float initialAltCm = (baroSum / samples) * 100.0f; // Ensure this is CM

    kalman.Configure(Z_VARIANCE, ZACCEL_VARIANCE, ZACCELBIAS_VARIANCE, initialAltCm, 0.0f, 0.0f);

    digitalWrite(LED_BUILTIN, LOW);
    Serial.print("Bias: ");
    Serial.println(accelBias, 4);
}

// -------------------------------------------
// Main Loop
// -------------------------------------------
void loop()
{
    static float zTrack = 0, vTrack = 0;
    static unsigned long lastMicros = 0;

    if (micros() - lastMicros > 10000)
    {
        float dt = (micros() - lastMicros) / 1000000.0f;
        lastMicros = micros();

        // 1. Read Sensors
        baro1.read();
        baro2.read();
        IMU.getAGT();

        // ... (Your existing IMU read / Madgwick logic is correct) ...
        float fax = IMU.accX();
        float fay = IMU.accY();
        float faz = IMU.accZ();
        float fgx = IMU.gyrX() * (PI / 180.0f);
        float fgy = IMU.gyrY() * (PI / 180.0f);
        float fgz = IMU.gyrZ() * (PI / 180.0f);
        if (abs(fgz) < 0.02f)
            fgz = 0.0f;
        imu_filter(fax, fay, faz, fgx, fgy, fgz);

        // Accel Processing
        float quaternion[4] = {q_est.q1, q_est.q2, q_est.q3, q_est.q4};
        float raw_vertical_g = imu_GravityCompensatedAccel(fax, fay, faz, quaternion);
        float corrected_vertical_g = raw_vertical_g - accelBias;
        if (abs(corrected_vertical_g) < 0.05f)
            corrected_vertical_g = 0.0f;
        float linear_accel_cm_s2 = corrected_vertical_g * 980.665f;

        // 2. Baro Median Filter
        float rawAlt = (baro1.getAltitude() + baro2.getAltitude()) / 2.0f; // Meters

        baroBuffer[bufferIndex] = rawAlt;
        bufferIndex = (bufferIndex + 1) % MEDIAN_SIZE;

        float cleanAltMeters = getMedian(baroBuffer, MEDIAN_SIZE); // Still Meters!

        // 3. Update Kalman (FIX 1: CONVERT TO CM)
        kalman.Update(cleanAltMeters * 100.0f, linear_accel_cm_s2, dt, &zTrack, &vTrack);
    }
    unsigned long currentMillis = millis();
    // Only start reading setpoints AFTER 4 seconds
    if (currentMillis < 4000)
        return;

    // Stop using setpoints after 25 seconds
    if (currentMillis > 25000)
        return;

    // Run PD every 10ms
    if (currentMillis - last_compute >= dt * 1000)
    {

        float t = (currentMillis - 4000) / 1000.0; // relative time after 4s

        // Find closest row in CSV
        int idx = (int)(t / dt);
        if (idx >= dataCount)
            idx = dataCount - 1;

        // Set CSV altitude as setpoint
        brake_controller.setpoint_alt = altitudeArr[idx];
        brake_controller.setpoint_vel = velocityArr[idx];

        // Compute PD
        double output = PD_Compute(&brake_controller, zTrack, vTrack);

        myServo.write(output);

        last_compute = currentMillis;
    }
}

// -------------------------------------------
// PD Controller functions
// -------------------------------------------
void PD_Init(PDController *pd, double Kp, double Kd,
             double min_out, double max_out, double bias)
{

    pd->Kp = Kp;
    pd->Kv = Kd;
    pd->bias = bias;
    pd->min_output = min_out;
    pd->max_output = max_out;

    pd->control_output = 0;
    pd->setpoint_alt = 0;
    pd->setpoint_vel = 0;
}

double PD_Compute(PDController *pd, double actual_alt, double actual_vel)
{
    static int State_0 = 0,
               State_50 = 50,
               State_75 = 75,
               State_100 = 100;
    static double T1 = (State_0 + State_50) / 2;   // Cutoff 0% vs 50%
    static double T2 = (State_50 + State_75) / 2;  // Cutoff 50% vs 75%
    static double T3 = (State_75 + State_100) / 2; // Cutoff 75% vs 100%
    // 1. Calculate Altitude Error (Simulink: Ref + / Actual -)
    double error_alt = pd->setpoint_alt - actual_alt;

    // 2. Calculate Velocity Error (Simulink: Ref - / Actual +)
    // Note: The diagram shows Reference going to (-) and Actual to (+)
    double error_vel = actual_vel - pd->setpoint_vel;

    // 3. Summation Block: (AltErr * Kp) + (VelErr * Kv) + Constant
    double output = (error_alt * pd->Kp) + (error_vel * pd->Kv) + pd->bias;
    double Cd_out = 0;

    // 4. Saturation Block
    if (output > pd->max_output)
        output = pd->max_output;
    if (output < pd->min_output)
        output = pd->min_output;

    // Map the 0.0-1.0 (Cd) output to Servo Angle (0-180)
    // Adjust this scaling factor based on your mechanical linkage
    if (output < T1)
    {
        Cd_out = State_0;
    }
    // Stay Closed
    else if (output < T2)
    {
        Cd_out = State_50;
    }
    // Snap to 50%
    else if (output < T3)
    {
        Cd_out = State_75;
    } // Snap to 75%
    else
    {
        Cd_out = State_100;
    } // Snap to 100%

    pd->control_output = Cd_out / pd->max_output;

    double angle = pd->control_output * 180.0;

    return angle;
}

float imu_GravityCompensatedAccel(float ax, float ay, float az, float *q)
{
    return 2.0f * (q[1] * q[3] - q[0] * q[2]) * ax +
           2.0f * (q[0] * q[1] + q[2] * q[3]) * ay +
           (q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3]) * az - 1.0f;
}

float getMedian(float *array, int size)
{
    float sorted[size];
    for (int i = 0; i < size; i++)
        sorted[i] = array[i];

    // Simple Bubble Sort
    for (int i = 0; i < size - 1; i++)
    {
        for (int j = 0; j < size - i - 1; j++)
        {
            if (sorted[j] > sorted[j + 1])
            {
                float temp = sorted[j];
                sorted[j] = sorted[j + 1];
                sorted[j + 1] = temp;
            }
        }
    }
    return sorted[size / 2];
}
