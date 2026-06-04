// ==== Fusion Timing ====
unsigned long now = 0;
unsigned long unow = 0;
#include "SensorFusion.h" //SF by aster94
SF fusion;
unsigned long lastFusionMicros = 0;
const float FUSION_HZ = 250.0f;
static unsigned long lastFusionUs = 0;

// Strength of the calibration operation;
// 0: disables calibration.
// 1 is weakest and 255 is strongest.
static constexpr const uint8_t calib_value = 64;

// ==== IMU State ====
float gyroX = 0.;
float gyroY = 0.;
float gyroZ = 0.;

// ==== Gyro Bias ====
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

#define GYRO_CALIB_THRESH   0.8f   // °/s
#define GYRO_CALIB_SAMPLES 250    // ~1 Sekunde bei 250 Hz
#define GYRO_IDLE_THRESH 0.15f   // °/s
#define GYRO_BIAS_ALPHA   0.001f // sehr langsam

// ==== Quaternions ====
float gx, gy, gz, ax, ay, az, mx, my, mz;
float qx, qy, qz, qw;

static unsigned long lastBadAccelMs = 0;
float axHold = 0, ayHold = 0, azHold = 1;
   
float euler[3];



static uint8_t calib_countdown = 0;
static int prev_xpos[18];

void updateCalibration(uint32_t c, bool clear = false)
{
  calib_countdown = c;
  if (c == 0) {
    clear = true;
  }

  if (clear)
  {
    memset(prev_xpos, 0, sizeof(prev_xpos));

    if (c)
    { 
      M5.Imu.setCalibration(calib_value, calib_value, calib_value);
    }
    else
    { 
      M5.Imu.setCalibration(0, 0, calib_value);
      M5.Imu.saveOffsetToNVS();
    }
  }
}

void startCalibration(void)
{
  updateCalibration(10, true);
}


void quatToEuler(float qw, float qx, float qy, float qz, float euler[3]) {
    float test = qx*qy + qz*qw;
    if (test > 0.499f) { 
        euler[0] = 0;
        euler[1] = 2 * atan2(qx, qw) * 180.0 / M_PI;
        euler[2] = 90.0f;
    }
    else if (test < -0.499f) { 
        euler[0] = 0;
        euler[1] = -2 * atan2(qx, qw) * 180.0 / M_PI;
        euler[2] = -90.0f;
    }
    else {
        float sqx = qx*qx;
        float sqy = qy*qy;
        float sqz = qz*qz;
        euler[0] = atan2(2*qx*qw - 2*qy*qz, 1 - 2*sqx - 2*sqz) * 180.0 / M_PI ; 
        euler[1] = atan2(2*qy*qw - 2*qx*qz, 1 - 2*sqy - 2*sqz) * 180.0 / M_PI ; 
        euler[2] = asin(2*test) * 180.0 / M_PI;                                   
    }
}

void updateIMU() {
    unow = micros();

    if (unow - lastFusionMicros < (1000000.0f / FUSION_HZ)) {
        return;
    }
    lastFusionMicros += (1000000.0f / FUSION_HZ);
    auto d = M5.Imu.getImuData();

    ax = d.accel.x;
    ay = d.accel.y;
    az = d.accel.z;

    gx = (d.gyro.x - gyroBiasX) * DEG_TO_RAD;
    gy = (d.gyro.y - gyroBiasY) * DEG_TO_RAD;
    gz = (d.gyro.z - gyroBiasZ) * DEG_TO_RAD;

    gyroX = d.gyro.x;
    gyroY = d.gyro.y;
    gyroZ = d.gyro.z;

    static unsigned long driftStart = 0;

    float gyroAbs =
        fabs(d.gyro.x) +
        fabs(d.gyro.y) +
        fabs(d.gyro.z);

    if (gyroAbs < 1.5f) {
        if (driftStart == 0)
            driftStart = millis();

        if (millis() - driftStart > 1500) {
            gyroBiasX = 0.999f * gyroBiasX + 0.001f * d.gyro.x;
            gyroBiasY = 0.999f * gyroBiasY + 0.001f * d.gyro.y;
            gyroBiasZ = 0.999f * gyroBiasZ + 0.001f * d.gyro.z;
        }
    } else {
        driftStart = 0;
    }

    float accNorm = sqrt(ax*ax + ay*ay + az*az);
    bool accelOK = (accNorm > 0.9f && accNorm < 1.1f);

    static bool accelBad = false;

    if (accelOK) {
        axHold = ax;
        ayHold = ay;
        azHold = az;
        accelBad = false;
    } else {
        if (!accelBad) {
            accelBad = true;
            lastBadAccelMs = millis();
        }
    }

    bool useAccel = !accelBad || (millis() - lastBadAccelMs > 80);

    static float accBlend = 1.0f;
    if (!useAccel) {
        accBlend = 0.0f;
    } else {
        accBlend = min(1.0f, accBlend + 0.05f);
    }

    unsigned long nowUs = micros();
    float dt = (nowUs - lastFusionUs) * 1e-6f;
    lastFusionUs = nowUs;

    if (dt <= 0.0f || dt > 0.02f)
        dt = 1.0f / FUSION_HZ;

    fusion.MahonyUpdate(
        gx, gy, gz,
        axHold * accBlend,
        ayHold * accBlend,
        azHold * accBlend,
        dt
    );

    float* q = fusion.getQuat();  

    qw = -q[3];
    qx = -q[1];
    qy =  q[0];
    qz =  q[2];

    quatToEuler(qw, qx, qy, qz, euler);
}


void IMUSetup(){
  if (!M5.Imu.loadOffsetFromNVS())
  {
    startCalibration();
  }
}

void IMULoop(void (*updateCallback)()){
  static uint32_t frame_count = 0;
  static uint32_t prev_sec = 0;
  auto imu_update = M5.Imu.update();
  if (imu_update)
  {
    updateIMU();
    updateCallback();
  }
  else
  {
    if (M5.Touch.getDetail().wasClicked())
    {
      startCalibration();
    }
  }
  int32_t sec = millis() / 1000;
  if (prev_sec != sec)
  {
    prev_sec = sec;
    M5_LOGI("sec:%d  frame:%d", sec, frame_count);
    frame_count = 0;

    if (calib_countdown)
    {
      updateCalibration(calib_countdown - 1);
    }

    if ((sec & 7) == 0)
    { 
      vTaskDelay(1);
    }
  }
}
