// SynapSense: wrist-worn convulsive seizure detector
// Board: Seeed XIAO nRF52840 Sense (Adafruit Bluefruit core)

#include <Arduino.h>
#include <bluefruit.h>
#include <Wire.h>
#include "LSM6DS3.h"

// settings, tune with test data
static const uint16_t SAMPLE_HZ = 50;
static const uint16_t WIN = 128;  // 2.56 s window
static const uint16_t HOP = 25;   // run detector every 0.5 s

static const float ACC_STD_TH = 0.60f;     // g
static const float GYRO_MEAN_TH = 120.0f;  // deg/s
static const float RHYTHM_TH = 0.45f;      // 0 to 1
static const float FREQ_MIN_HZ = 2.5f;     // clonic band
static const float FREQ_MAX_HZ = 8.0f;

static const int PRELIM_SCORE = 10;
static const int CONFIRM_SCORE = 20;
static const int SCORE_MAX = 30;
static const uint32_t COOLDOWN_MS = 60000;

static const bool STREAM_RAW = false;  // true prints raw CSV samples for recording

// LEDs, the XIAO RGB LED is active low
#ifndef LED_RED
#define LED_RED LED_BUILTIN
#endif
#ifndef LED_GREEN
#define LED_GREEN LED_BUILTIN
#endif
#ifndef LED_BLUE
#define LED_BLUE LED_BUILTIN
#endif

enum LedMode { LM_CALIB, LM_IDLE, LM_PRELIM, LM_ALERT, LM_FAULT };
LedMode ledMode = LM_CALIB;

static void ledWrite(uint8_t pin, bool on) { digitalWrite(pin, on?LOW:HIGH); }
static void ledsAllOff() { ledWrite(LED_RED, false); ledWrite(LED_GREEN, false); ledWrite(LED_BLUE, false); }

// calib: solid blue
// idle: green blip every 2 s, blue when a phone is connected
// prelim: fast red blink
// alert: solid red
// fault: slow red blink, IMU not responding
static void updateLeds(uint32_t now) {
  bool r = false, g = false, b = false;
  switch(ledMode) {
    case LM_CALIB: b = true; break;
    case LM_IDLE: {
      bool pulse = (now%2000)<60;
      if(Bluefruit.connected()) b = pulse; else g = pulse;
      break;
    }
    case LM_PRELIM: r = (now%200)<100; break;
    case LM_ALERT: r = true; break;
    case LM_FAULT: r = (now%1000)<500; break;
  }
  ledWrite(LED_RED, r); ledWrite(LED_GREEN, g); ledWrite(LED_BLUE, b);
}

// sample timer, TIMER4 compare at SAMPLE_HZ (TIMER0 is used by the SoftDevice)
volatile bool sampleDue = false;
volatile uint32_t missedTicks = 0;  // ticks that came before loop() took the last one

extern "C" void TIMER4_IRQHandler(void) {
  if(NRF_TIMER4->EVENTS_COMPARE[0]) {
    NRF_TIMER4->EVENTS_COMPARE[0] = 0;
    (void)NRF_TIMER4->EVENTS_COMPARE[0];  // read back so the clear lands before exit
    if(sampleDue) missedTicks++;
    sampleDue = true;  // I2C read happens in loop()
  }
}

static void setupSampleTimer() {
  NRF_TIMER4->TASKS_STOP = 1;
  NRF_TIMER4->TASKS_CLEAR = 1;
  NRF_TIMER4->MODE = TIMER_MODE_MODE_Timer;
  NRF_TIMER4->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
  NRF_TIMER4->PRESCALER = 4;                // 1 MHz
  NRF_TIMER4->CC[0] = 1000000UL/SAMPLE_HZ;  // 20 ms
  NRF_TIMER4->SHORTS = TIMER_SHORTS_COMPARE0_CLEAR_Msk;
  NRF_TIMER4->INTENSET = TIMER_INTENSET_COMPARE0_Msk;
  NVIC_SetPriority(TIMER4_IRQn, 7);  // lowest, stays out of the way of BLE
  NVIC_ClearPendingIRQ(TIMER4_IRQn);
  NVIC_EnableIRQ(TIMER4_IRQn);
  NRF_TIMER4->TASKS_START = 1;
}

// IMU and ring buffer
LSM6DS3 imu(I2C_MODE, 0x6A);
bool imuOk = false;

struct Sample { float ax, ay, az, gx, gy, gz; };  // g and deg/s, bias removed

Sample ring[WIN];
uint16_t ringHead = 0;  // next write slot, also the oldest sample once full
uint32_t sampleCount = 0;
Sample eventWindow[WIN];  // window copied when an alert fires

float gyroBias[3] = {0, 0, 0};

// i = 0 is the oldest sample, WIN-1 the newest
static inline const Sample& windowAt(uint16_t i) {
  return ring[(ringHead+i)%WIN];
}

static Sample readImuRaw() {
  Sample s;
  s.ax = imu.readFloatAccelX();
  s.ay = imu.readFloatAccelY();
  s.az = imu.readFloatAccelZ();
  s.gx = imu.readFloatGyroX();
  s.gy = imu.readFloatGyroY();
  s.gz = imu.readFloatGyroZ();
  return s;
}

static void pushSample(const Sample& s) {
  ring[ringHead] = s;
  ringHead = (ringHead+1)%WIN;
  sampleCount++;
}

static bool setupImu() {
#ifdef PIN_LSM6DS3TR_C_POWER
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(10);
#endif
  imu.settings.accelRange = 16;        // g, convulsions can be large
  imu.settings.gyroRange = 2000;       // deg/s
  imu.settings.accelSampleRate = 104;  // Hz, over 2x our rate
  imu.settings.gyroSampleRate = 104;
  imu.settings.accelBandWidth = 50;    // anti-alias
  imu.settings.accelFifoEnabled = 0;
  imu.settings.gyroFifoEnabled = 0;
  return imu.begin()==0;
}

// average 2 s of gyro while still, up to 3 tries if it moves
static void calibrateGyro() {
  const int N = 100;
  for(int attempt = 0; attempt<3; attempt++) {
    float sum[3] = {0, 0, 0};
    float maxAbs = 0;
    for(int i = 0; i<N; i++) {
      Sample s = readImuRaw();
      sum[0] += s.gx; sum[1] += s.gy; sum[2] += s.gz;
      maxAbs = max(maxAbs, max(fabsf(s.gx), max(fabsf(s.gy), fabsf(s.gz))));
      delay(20);  // ok here, setup only
    }
    for(int k = 0; k<3; k++) gyroBias[k] = sum[k]/N;
    if(maxAbs<20.0f) break;
    Serial.println("Calibration: device moved, retrying...");
  }
  Serial.print("Gyro bias (deg/s): ");
  Serial.print(gyroBias[0], 2); Serial.print(", ");
  Serial.print(gyroBias[1], 2); Serial.print(", ");
  Serial.println(gyroBias[2], 2);
}

static Sample readImu() {
  Sample s = readImuRaw();
  s.gx -= gyroBias[0]; s.gy -= gyroBias[1]; s.gz -= gyroBias[2];
  return s;
}

// features over the current window
struct Features {
  float accStd;    // g
  float gyroMean;  // deg/s
  float rhythm;    // 0 to 1
  float freq;      // Hz, 0 if no peak
  bool clipped;    // a sample hit the sensor limit
};

static Features computeFeatures() {
  static float mag[WIN];
  static float dom[WIN];
  Features f = {0, 0, 0, 0, false};

  // means
  float sumMag = 0, sumGyro = 0, mean[3] = {0, 0, 0};
  for(uint16_t i = 0; i<WIN; i++) {
    const Sample& s = windowAt(i);
    mag[i] = sqrtf(s.ax*s.ax+s.ay*s.ay+s.az*s.az);
    sumMag += mag[i];
    sumGyro += sqrtf(s.gx*s.gx+s.gy*s.gy+s.gz*s.gz);
    mean[0] += s.ax; mean[1] += s.ay; mean[2] += s.az;
    if(fabsf(s.ax)>15.5f || fabsf(s.ay)>15.5f || fabsf(s.az)>15.5f ||
       fabsf(s.gx)>1980.f || fabsf(s.gy)>1980.f || fabsf(s.gz)>1980.f)
      f.clipped = true;
  }
  float meanMag = sumMag/WIN;
  f.gyroMean = sumGyro/WIN;
  for(int k = 0; k<3; k++) mean[k] /= WIN;

  // magnitude variance, and per-axis variance to find the dominant axis
  float varMag = 0, var[3] = {0, 0, 0};
  for(uint16_t i = 0; i<WIN; i++) {
    const Sample& s = windowAt(i);
    float d = mag[i]-meanMag;
    varMag += d*d;
    float dx = s.ax-mean[0], dy = s.ay-mean[1], dz = s.az-mean[2];
    var[0] += dx*dx; var[1] += dy*dy; var[2] += dz*dz;
  }
  f.accStd = sqrtf(varMag/WIN);
  int axis = 0;
  if(var[1]>var[axis]) axis = 1;
  if(var[2]>var[axis]) axis = 2;

  // dominant axis with mean removed; signed so the frequency doesn't double
  float energy = 0;
  for(uint16_t i = 0; i<WIN; i++) {
    const Sample& s = windowAt(i);
    float v = (axis==0?s.ax:axis==1?s.ay:s.az)-mean[axis];
    dom[i] = v;
    energy += v*v;
  }
  if(energy<1e-4f) return f;  // basically still

  // normalized autocorrelation, strongest local peak in the band.
  // requiring a local peak keeps slow motion like walking from scoring
  // high at short lags.
  const int lagMin = (int)(SAMPLE_HZ/FREQ_MAX_HZ);  // 6, 8.3 Hz
  const int lagMax = (int)(SAMPLE_HZ/FREQ_MIN_HZ);  // 20, 2.5 Hz
  float r[24];
  for(int lag = lagMin-1; lag<=lagMax+1; lag++) {
    float acc = 0;
    for(int i = 0; i+lag<WIN; i++) acc += dom[i]*dom[i+lag];
    r[lag] = (acc/(WIN-lag))/(energy/WIN);
  }
  float best = 0; int bestLag = 0;
  for(int lag = lagMin; lag<=lagMax; lag++) {
    if(r[lag]>r[lag-1] && r[lag]>=r[lag+1] && r[lag]>best) {
      best = r[lag]; bestLag = lag;
    }
  }
  if(bestLag>0) {
    f.rhythm = best;
    f.freq = (float)SAMPLE_HZ/bestLag;
  }
  return f;
}

// BLE
BLEService ssService(0xFFF0);
BLECharacteristic alertChr(0xFFF1);   // events
BLECharacteristic statusChr(0xFFF2);  // status, 1 Hz

static void connectCb(uint16_t) { Serial.println("BLE: phone connected"); }
static void disconnectCb(uint16_t, uint8_t reason) {
  Serial.print("BLE: disconnected, reason 0x"); Serial.println(reason, HEX);
}

static void setupBle() {
  Bluefruit.begin();
  Bluefruit.setTxPower(0);  // 0 dBm is plenty for a nearby phone
  Bluefruit.setName("SynapSense");
  Bluefruit.Periph.setConnectCallback(connectCb);
  Bluefruit.Periph.setDisconnectCallback(disconnectCb);

  ssService.begin();

  alertChr.setProperties(CHR_PROPS_READ|CHR_PROPS_NOTIFY);
  alertChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  alertChr.setMaxLen(20);
  alertChr.begin();
  alertChr.write("NO EVENT");

  statusChr.setProperties(CHR_PROPS_READ|CHR_PROPS_NOTIFY);
  statusChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  statusChr.setMaxLen(20);
  statusChr.begin();
  statusChr.write("STARTING");

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(ssService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 1600);  // fast for 30 s, then 1 s
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

// update the readable value, and notify if the phone subscribed
static void bleSend(BLECharacteristic& chr, const char* text) {
  chr.write(text);
  if(Bluefruit.connected() && chr.notifyEnabled()) chr.notify(text);
}

// detector state machine
enum DetState { DS_MONITORING, DS_PRELIMINARY, DS_ALERTED };
DetState detState = DS_MONITORING;
int score = 0;  // leaky counter
uint32_t eventStartMs = 0;
uint32_t lastAlertMs = 0;
bool everAlerted = false;
Features lastF = {0, 0, 0, 0, false};

static const char* stateName(DetState s) {
  return s==DS_MONITORING?"MON":s==DS_PRELIMINARY?"PRE":"ALERT";
}

static int confidenceOf(const Features& f) {
  float a = min(f.accStd/(2*ACC_STD_TH), 1.0f);
  float g = min(f.gyroMean/(2*GYRO_MEAN_TH), 1.0f);
  float c = 100.0f*(0.35f*a+0.25f*g+0.40f*f.rhythm);
  return constrain((int)c, 0, 100);
}

static void dumpEventWindow() {
  Serial.println("# EVENT WINDOW (ax,ay,az [g], gx,gy,gz [deg/s]) oldest->newest");
  for(uint16_t i = 0; i<WIN; i++) {
    const Sample& s = eventWindow[i];
    Serial.print(s.ax, 3); Serial.print(','); Serial.print(s.ay, 3); Serial.print(',');
    Serial.print(s.az, 3); Serial.print(','); Serial.print(s.gx, 1); Serial.print(',');
    Serial.print(s.gy, 1); Serial.print(','); Serial.println(s.gz, 1);
  }
  Serial.println("# END EVENT WINDOW");
}

static void runDetector(uint32_t now) {
  Features f = computeFeatures();
  lastF = f;

  bool candidate = f.accStd>ACC_STD_TH &&
                   f.gyroMean>GYRO_MEAN_TH &&
                   f.rhythm>RHYTHM_TH &&
                   f.freq>=FREQ_MIN_HZ && f.freq<=FREQ_MAX_HZ;

  // short pauses in jerking don't reset the score, normal movement lets it decay
  if(candidate) score = min(score+1, SCORE_MAX);
  else score = max(score-1, 0);

  switch(detState) {
    case DS_MONITORING:
      if(score>=PRELIM_SCORE) {
        detState = DS_PRELIMINARY;
        eventStartMs = now-(uint32_t)score*(1000UL*HOP/SAMPLE_HZ);
        ledMode = LM_PRELIM;
        Serial.println(">>> PRELIMINARY: sustained rhythmic movement");
      }
      break;

    case DS_PRELIMINARY:
      if(score>=CONFIRM_SCORE &&
         (!everAlerted || now-lastAlertMs>COOLDOWN_MS)) {
        detState = DS_ALERTED;
        lastAlertMs = now; everAlerted = true;
        ledMode = LM_ALERT;
        for(uint16_t i = 0; i<WIN; i++) eventWindow[i] = windowAt(i);
        char msg[21];
        snprintf(msg, sizeof(msg), "ALERT c=%d t=%lu", confidenceOf(f), (unsigned long)(now/1000));
        bleSend(alertChr, msg);
        Serial.print(">>> SUSPECTED SEIZURE EVENT: "); Serial.println(msg);
        dumpEventWindow();
      } else if(score==0) {
        detState = DS_MONITORING;  // false start
        ledMode = LM_IDLE;
        Serial.println(">>> preliminary cleared");
      }
      break;

    case DS_ALERTED:
      if(score==0) {  // only reset once fully calm
        detState = DS_MONITORING;
        ledMode = LM_IDLE;
        char msg[21];
        snprintf(msg, sizeof(msg), "CLEAR dur=%lus", (unsigned long)((now-eventStartMs)/1000));
        bleSend(alertChr, msg);
        Serial.print(">>> event ended: "); Serial.println(msg);
      }
      break;
  }

  if(!STREAM_RAW) {
    // time_s,accStd,gyroMean,rhythm,freq,candidate,score,state
    Serial.print(now/1000.0f, 1); Serial.print(',');
    Serial.print(f.accStd, 3); Serial.print(',');
    Serial.print(f.gyroMean, 1); Serial.print(',');
    Serial.print(f.rhythm, 2); Serial.print(',');
    Serial.print(f.freq, 1); Serial.print(',');
    Serial.print(candidate?1:0); Serial.print(',');
    Serial.print(score); Serial.print(',');
    Serial.print(stateName(detState));
    if(f.clipped) Serial.print(",CLIP");
    Serial.println();
  }
}

static void sendStatus() {
  char msg[21];
  if(!imuOk) {
    snprintf(msg, sizeof(msg), "IMU FAULT");
  } else {
    snprintf(msg, sizeof(msg), "A%d G%d R%d S%d",
             (int)(lastF.accStd*100), (int)lastF.gyroMean,
             (int)(lastF.rhythm*100), score);
  }
  bleSend(statusChr, msg);
}

// setup and loop
uint16_t hopCounter = 0;
uint32_t lastStatusMs = 0;

void setup() {
  pinMode(LED_RED, OUTPUT); pinMode(LED_GREEN, OUTPUT); pinMode(LED_BLUE, OUTPUT);
  ledsAllOff();

  Serial.begin(115200);
  uint32_t t0 = millis();
  while(!Serial && millis()-t0<2000) {}  // 2 s max so it still boots on battery
  Serial.println("\n=== SynapSense ===");

  setupBle();

  imuOk = setupImu();
  if(!imuOk) {
    Serial.println("IMU: FAILED to start");
    ledMode = LM_FAULT;
  } else {
    Serial.println("IMU: OK - keep the device still for calibration...");
    ledMode = LM_CALIB;
    updateLeds(millis());
    calibrateGyro();
    ledMode = LM_IDLE;
    setupSampleTimer();
    if(STREAM_RAW) Serial.println("t_ms,ax,ay,az,gx,gy,gz");
    else Serial.println("time_s,accStd,gyroMean,rhythm,freq,cand,score,state");
  }
}

void loop() {
  uint32_t now = millis();

  if(sampleDue) {
    sampleDue = false;
    Sample s = readImu();
    pushSample(s);

    if(STREAM_RAW) {
      Serial.print(now); Serial.print(',');
      Serial.print(s.ax, 3); Serial.print(','); Serial.print(s.ay, 3); Serial.print(',');
      Serial.print(s.az, 3); Serial.print(','); Serial.print(s.gx, 1); Serial.print(',');
      Serial.print(s.gy, 1); Serial.print(','); Serial.println(s.gz, 1);
    }

    if(sampleCount>=WIN && ++hopCounter>=HOP) {  // window full, every 0.5 s
      hopCounter = 0;
      runDetector(now);
    }
  }

  if(now-lastStatusMs>=1000) {
    lastStatusMs = now;
    sendStatus();
    if(missedTicks) {
      Serial.print("WARN: missed samples = "); Serial.println(missedTicks);
      missedTicks = 0;
    }
  }

  updateLeds(now);

  // in this FreeRTOS core delay(1) blocks the task, so the CPU sleeps until the next tick
  delay(1);
}
// TIMER4 fires at 50 Hz and sets a flag. loop() reads the IMU, removes gyro
// bias and keeps the last 128 samples (2.56 s). Every 0.5 s it computes:
//   accStd   std dev of accel magnitude (g)
//   gyroMean mean angular rate magnitude (deg/s)
//   rhythm   autocorrelation peak on the dominant axis
//   freq     frequency of that peak (Hz), must be 2.5 to 8 Hz
// A leaky score rises while all four pass. Score 10 (about 5 s) gives a
// fast red blink, score 20 (about 10 s) gives solid red, a BLE alert and a
// saved copy of the window. 60 s cooldown between alerts.
//
// BLE service 0xFFF0
//   0xFFF1 alert (read/notify), e.g. "ALERT c=85 t=1234"
//   0xFFF2 status (read/notify), e.g. "A62 G140 R71 S12", once a second
// In nRF Connect, subscribe and show values as UTF-8.