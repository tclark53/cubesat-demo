// PAYLOAD (Heltec #1): reads Board 1's INA226 + the IMU, sends a telemetry packet every 2 s.
// Works without Board 1 too (USB power): missing sensors are flagged, not fatal.
//
// The radio runs in loop() and NEVER touches I2C. Each sensor has its own lower-priority task,
// because a stuck I2C wire can block a call for a second or more, and the BNO08x library can
// retry forever. A sensor fault then costs that sensor's data, not the whole telemetry link.
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <RadioLib.h>
#include "telemetry.h"
#include "ina226.h"
#include "imu.h"

// ---- Wiring (see README) ----
// Bus 1 (Wire): Board 1 J3 -> INA226
#define PIN_I2C_SDA   41   // J3 pin 25 (SDA)
#define PIN_I2C_SCL   42   // J3 pin 26 (SCL)
// Bus 2 (Wire1): BNO085 on its own bus, so every jumper is point-to-point
#define PIN_IMU_SDA   40
#define PIN_IMU_SCL   39
#define IMU_I2C_HZ    400000  // drop to 100000 if the BNO085 is flaky
// Board 1 status lines
#define PIN_CHG       5    // J3 pin 29 (CHG, low = charging)
#define PIN_PGOOD     6    // J3 pin 30 (PGOOD, low = USB power good)
#define PIN_ALERT     7    // J3 pin 28 (ALERT, optional)

#define TX_INTERVAL_MS   2000
#define IMU_PERIOD_MS    20      // 50 Hz sampling
#define POWER_PERIOD_MS  250
#define POWER_STALE_MS   1500    // older INA226 readings are not sent
#define SENSOR_RETRY_MS  2000    // wait between attempts to find a missing sensor
#define IMU_SILENT_MS    3000    // restart the IMU after this long without new data
#define SCAN_LIMIT_MS    3000    // give up an I2C scan on a stuck bus
#define GUST_ON_G        0.35f   // |accel| this far from 1 g starts a gust
#define GUST_OFF_G       0.15f   // ...and back inside this ends it

SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY);
INA226 ina;
Imu imu;

volatile bool txDone = true;
#if defined(ESP8266) || defined(ESP32)
ICACHE_RAM_ATTR
#endif
void onTxDone() { txDone = true; }

// ---- Shared between the sensor tasks and loop(); only touch while holding `mux` ----
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

struct Power {
  bool valid = false;
  uint32_t ms = 0;
  float cell_mV = 0, cur_mA = 0;
} power;

// IMU window accumulators (reset every packet)
struct Window {
  uint32_t n = 0;
  double sumMag = 0, sumMag2 = 0;
  double sumA[3] = {0, 0, 0};
  float peakMag = 0, peakRot = 0;
  uint8_t imuType = IMU_NONE;
  bool haveOrient = false;  // fused orientation (BNO085)
  float pitch = 0, roll = 0;
  void reset() { *this = Window(); }
} win;
uint16_t gusts = 0;
// ---- End shared ----

bool inGust = false;  // IMU task only
uint16_t seq = 0;
uint32_t lastTx = 0;

void scanI2C(TwoWire &w, const char *name) {
  String line = String("[I2C ") + name + "] found:";
  int found = 0;
  uint32_t start = millis();
  bool stuck = false;
  for (uint8_t a = 1; a < 127; a++) {
    if (millis() - start > SCAN_LIMIT_MS) { stuck = true; break; }
    w.beginTransmission(a);
    if (w.endTransmission() == 0) {
      char hex[8];
      snprintf(hex, sizeof(hex), " 0x%02X", a);
      line += hex;
      found++;
    }
  }
  if (stuck) line += " (gave up: bus stuck, check SDA/SCL wiring and that the sensor has power)";
  else if (!found) line += " nothing (check SDA/SCL wiring and 3V3/GND)";
  Serial.println(line);
}

void sampleImu(const float a[3], const float g[3]) {
  float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  float rot = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
  float pitch = 0, roll = 0;
  bool orient = imu.orientation(pitch, roll);
  bool newGust = false;
  float dev = fabsf(mag - 1.0f);
  if (!inGust && dev > GUST_ON_G) { inGust = true; newGust = true; }
  else if (inGust && dev < GUST_OFF_G) { inGust = false; }

  portENTER_CRITICAL(&mux);
  win.n++;
  win.sumMag += mag;
  win.sumMag2 += (double)mag * mag;
  for (int i = 0; i < 3; i++) win.sumA[i] += a[i];
  if (mag > win.peakMag) win.peakMag = mag;
  if (rot > win.peakRot) win.peakRot = rot;
  win.imuType = imu.type();
  win.haveOrient = orient;
  win.pitch = pitch;
  win.roll = roll;
  if (newGust) gusts++;
  portEXIT_CRITICAL(&mux);
}

void powerTask(void *) {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
  Wire.setTimeOut(50);
  scanI2C(Wire, "Board 1 (expect 0x40)");
  bool reported = false;
  for (;;) {
    if (!ina.ok()) {
      if (ina.begin(Wire, 0x40)) {
        Serial.println("[INA226] OK at 0x40");
        reported = false;
      } else {
        if (!reported) Serial.println("[INA226] not found (fine if Board 1 isn't connected), will keep trying");
        reported = true;
        delay(SENSOR_RETRY_MS);
        continue;
      }
    }
    float bus_mV, shunt_uV, cur_mA;
    if (ina.read(bus_mV, shunt_uV, cur_mA)) {
      portENTER_CRITICAL(&mux);
      power.valid = true;
      power.ms = millis();
      power.cell_mV = bus_mV + shunt_uV / 1000.0f;  // cell side of the shunt
      power.cur_mA = cur_mA;
      portEXIT_CRITICAL(&mux);
    }
    delay(POWER_PERIOD_MS);
  }
}

void imuTask(void *) {
  Wire1.begin(PIN_IMU_SDA, PIN_IMU_SCL, IMU_I2C_HZ);
  Wire1.setTimeOut(200);
  scanI2C(Wire1, "IMU (expect 0x4A or 0x4B)");
  bool reported = false;
  for (;;) {
    if (!imu.begin(Wire1)) {
      if (!reported) Serial.println("[IMU] not found: check its wiring to GPIO40/39 and the I2C scan above, will keep trying");
      reported = true;
      delay(SENSOR_RETRY_MS);
      continue;
    }
    reported = false;
    Serial.printf("[IMU] %s at 0x%02X\n", IMU_NAMES[imu.type()], imu.address());
    uint32_t lastData = millis();
    while (millis() - lastData < IMU_SILENT_MS) {
      float a[3], g[3];
      if (imu.read(a, g)) {
        lastData = millis();
        sampleImu(a, g);
      }
      delay(IMU_PERIOD_MS);
    }
    Serial.println("[IMU] stopped sending data, restarting it");
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== CubeSat payload ===");

  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, HIGH);  // OLED + Vext off: saves power on the payload

  pinMode(PIN_CHG, INPUT_PULLUP);    // Board 1 already has 10k pull-ups; these are backup
  pinMode(PIN_PGOOD, INPUT_PULLUP);
  pinMode(PIN_ALERT, INPUT_PULLUP);

  // Radio first, so telemetry starts whatever state the sensors are in.
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  int st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                       LORA_TX_DBM, LORA_PREAMBLE, LORA_TCXO_V, false);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("[LoRa] init FAILED, code %d. Halting.\n", st);
    while (true) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(100); }  // fast blink = radio error
  }
  radio.setDio2AsRfSwitch(true);
  radio.setCRC(true);
  radio.setPacketSentAction(onTxDone);
  Serial.printf("[LoRa] OK: %.1f MHz, SF%d, BW %.0f kHz, %d dBm\n",
                LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_TX_DBM);

  // Same core as loop(), but lower priority: the radio always gets the CPU first.
  vTaskPrioritySet(NULL, 2);
  if (xTaskCreatePinnedToCore(powerTask, "power", 6144, NULL, 1, NULL, ARDUINO_RUNNING_CORE) != pdPASS)
    Serial.println("[INA226] task failed to start");
  if (xTaskCreatePinnedToCore(imuTask, "imu", 8192, NULL, 1, NULL, ARDUINO_RUNNING_CORE) != pdPASS)
    Serial.println("[IMU] task failed to start");
}

static int16_t clamp16(float v) { return (int16_t)constrain(lroundf(v), -32768L, 32767L); }
static uint16_t clampU16(float v) { return (uint16_t)constrain(lroundf(v), 0L, 65535L); }

void sendPacket() {
  TelemetryPacket p = {};
  p.magic = TELEM_MAGIC;
  p.version = TELEM_VERSION;
  p.seq = seq++;
  p.uptime_s = millis() / 1000;

  // Take a snapshot of the sensor data and start a new IMU window.
  portENTER_CRITICAL(&mux);
  Power pw = power;
  Window w = win;
  win.reset();
  p.gusts = gusts;
  portEXIT_CRITICAL(&mux);

  if (pw.valid && millis() - pw.ms < POWER_STALE_MS) {
    p.flags |= F_INA_OK;
    p.vcell_mV = clampU16(pw.cell_mV);
    p.ibat_dmA = clamp16(pw.cur_mA * 10.0f);
  }

  if (digitalRead(PIN_CHG) == LOW) p.flags |= F_CHARGING;
  if (digitalRead(PIN_PGOOD) == LOW) p.flags |= F_PGOOD;
  if (digitalRead(PIN_ALERT) == LOW) p.flags |= F_ALERT;

  if (w.n > 0) {
    p.flags |= F_IMU_OK;
    p.imu_type = w.imuType;
    double n = w.n;
    float pitch = w.pitch, roll = w.roll;
    if (!w.haveOrient) {  // BNO085: fused orientation; others: tilt from averaged gravity
      double ax = w.sumA[0] / n, ay = w.sumA[1] / n, az = w.sumA[2] / n;
      pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / M_PI;
      roll = atan2(ay, az) * 180.0 / M_PI;
    }
    double mean = w.sumMag / n;
    double var = w.sumMag2 / n - mean * mean;
    p.pitch_cdeg = clamp16(pitch * 100.0f);
    p.roll_cdeg = clamp16(roll * 100.0f);
    p.turb_mg = clampU16(sqrt(var > 0 ? var : 0) * 1000.0);
    p.peak_mg = clampU16(w.peakMag * 1000.0f);
    p.rot_ddps = clampU16(w.peakRot * 10.0f);
  }

  txDone = false;
  int st = radio.startTransmit((uint8_t *)&p, sizeof(p));
  digitalWrite(PIN_LED, HIGH);
  Serial.printf("[TX] #%u  V=%.3f V  I=%.1f mA  flags=0x%02X  pitch=%.1f roll=%.1f turb=%u mg gusts=%u  %s\n",
                p.seq, p.vcell_mV / 1000.0f, p.ibat_dmA / 10.0f, p.flags,
                p.pitch_cdeg / 100.0f, p.roll_cdeg / 100.0f, p.turb_mg, p.gusts,
                st == RADIOLIB_ERR_NONE ? "ok" : "TX START FAILED");
  if (st != RADIOLIB_ERR_NONE) txDone = true;
}

void loop() {
  uint32_t now = millis();

  if (txDone && digitalRead(PIN_LED) == HIGH) {
    radio.finishTransmit();
    digitalWrite(PIN_LED, LOW);
  }

  if (txDone && now - lastTx >= TX_INTERVAL_MS) {
    lastTx = now;
    sendPacket();
  }
  delay(1);  // let the sensor tasks run
}
