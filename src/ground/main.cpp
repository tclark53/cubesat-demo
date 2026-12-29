// GROUND STATION (Heltec #2): receives telemetry, shows it on the OLED, prints CSV for the dashboard.
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <RadioLib.h>
#include <SSD1306Wire.h>
#include "telemetry.h"

SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY);
SSD1306Wire display(0x3C, PIN_OLED_SDA, PIN_OLED_SCL, GEOMETRY_128_64);

volatile bool rxFlag = false;
#if defined(ESP8266) || defined(ESP32)
ICACHE_RAM_ATTR
#endif
void onRx() { rxFlag = true; }

TelemetryPacket last = {};
bool haveLast = false;
float lastRssi = 0, lastSnr = 0;
uint32_t lastRxMs = 0, received = 0, lost = 0, badPackets = 0;
int32_t prevSeq = -1;
uint32_t lastDraw = 0, lastHeader = 0;

void printHeader() {
  Serial.println("#H,ms,seq,uptime_s,vcell_V,ibat_mA,power_mW,flags,imu,pitch_deg,roll_deg,"
                 "turb_mg,peak_g,rot_dps,gusts,rssi_dBm,snr_dB,lost,received");
}

void draw() {
  display.clear();
  display.setFont(ArialMT_Plain_10);
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  if (!haveLast) {
    display.drawString(0, 0, "CubeSat ground station");
    display.drawString(0, 14, "Listening 915 MHz SF9...");
    display.drawString(0, 28, "No packets yet");
    display.display();
    return;
  }
  uint32_t age = (millis() - lastRxMs) / 1000;
  char buf[40];
  snprintf(buf, sizeof(buf), "#%u  %.0fdBm  %.1fdB", last.seq, lastRssi, lastSnr);
  display.drawString(0, 0, buf);
  if (last.flags & F_INA_OK) {
    float v = last.vcell_mV / 1000.0f, i = last.ibat_dmA / 10.0f;
    snprintf(buf, sizeof(buf), "%.3fV  %.1fmA  %.0fmW", v, i, v * i);
  } else {
    snprintf(buf, sizeof(buf), "Power: no INA226");
  }
  display.drawString(0, 12, buf);
  snprintf(buf, sizeof(buf), "%s%s  lost %lu", (last.flags & F_CHARGING) ? "CHG " : "",
           (last.flags & F_PGOOD) ? "USB" : "BATT", (unsigned long)lost);
  display.drawString(0, 24, buf);
  if (last.flags & F_IMU_OK) {
    snprintf(buf, sizeof(buf), "P%.0f R%.0f  turb %umg", last.pitch_cdeg / 100.0f,
             last.roll_cdeg / 100.0f, last.turb_mg);
    display.drawString(0, 36, buf);
    snprintf(buf, sizeof(buf), "gusts %u  rot %.0fdps", last.gusts, last.rot_ddps / 10.0f);
    display.drawString(0, 48, buf);
  } else {
    display.drawString(0, 36, "IMU: none");
  }
  if (age > 6) {
    snprintf(buf, sizeof(buf), "%lus", (unsigned long)age);
    display.setTextAlignment(TEXT_ALIGN_RIGHT);
    display.drawString(128, 48, buf);
  }
  display.display();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n# === CubeSat ground station ===");

  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, LOW);  // power the OLED
  delay(50);
  pinMode(PIN_OLED_RST, OUTPUT);
  digitalWrite(PIN_OLED_RST, LOW);
  delay(20);
  digitalWrite(PIN_OLED_RST, HIGH);
  delay(20);
  display.init();
  display.flipScreenVertically();
  draw();

  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  int st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                       LORA_TX_DBM, LORA_PREAMBLE, LORA_TCXO_V, false);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("# [LoRa] init FAILED, code %d\n", st);
    display.clear();
    display.drawString(0, 0, "LoRa init FAILED");
    display.drawString(0, 14, String("code ") + st);
    display.display();
    while (true) delay(1000);
  }
  radio.setDio2AsRfSwitch(true);
  radio.setCRC(true);
  radio.setPacketReceivedAction(onRx);
  radio.startReceive();
  Serial.println("# [LoRa] listening");
  printHeader();
}

void handlePacket() {
  uint8_t buf[64];
  size_t len = radio.getPacketLength();
  int st = radio.readData(buf, len < sizeof(buf) ? len : sizeof(buf));
  float rssi = radio.getRSSI(), snr = radio.getSNR();
  radio.startReceive();

  if (st != RADIOLIB_ERR_NONE || len != sizeof(TelemetryPacket)) {
    badPackets++;
    Serial.printf("# bad packet: code %d, %u bytes\n", st, (unsigned)len);
    return;
  }
  TelemetryPacket p;
  memcpy(&p, buf, sizeof(p));
  if (p.magic != TELEM_MAGIC || p.version != TELEM_VERSION) {
    badPackets++;
    Serial.println("# foreign packet ignored");
    return;
  }

  if (prevSeq >= 0) {
    uint16_t gap = (uint16_t)(p.seq - (uint16_t)prevSeq);
    if (gap > 1 && gap < 1000) lost += gap - 1;
    if (gap >= 1000) prevSeq = -1;  // payload rebooted
  }
  prevSeq = p.seq;
  received++;
  last = p;
  haveLast = true;
  lastRssi = rssi;
  lastSnr = snr;
  lastRxMs = millis();

  float v = p.vcell_mV / 1000.0f, i = p.ibat_dmA / 10.0f;
  bool ina = p.flags & F_INA_OK, imuOk = p.flags & F_IMU_OK;
  const char *imuName = p.imu_type < IMU_NAME_COUNT ? IMU_NAMES[p.imu_type] : "?";
  Serial.printf("T,%lu,%u,%lu,", (unsigned long)lastRxMs, p.seq, (unsigned long)p.uptime_s);
  if (ina) Serial.printf("%.3f,%.1f,%.1f,", v, i, v * i);
  else Serial.print(",,,");
  Serial.printf("%u,%s,", p.flags, imuName);
  if (imuOk) Serial.printf("%.2f,%.2f,%u,%.3f,%.1f,", p.pitch_cdeg / 100.0f, p.roll_cdeg / 100.0f,
                           p.turb_mg, p.peak_mg / 1000.0f, p.rot_ddps / 10.0f);
  else Serial.print(",,,,,");
  Serial.printf("%u,%.1f,%.2f,%lu,%lu\n", p.gusts, rssi, snr, (unsigned long)lost,
                (unsigned long)received);

  digitalWrite(PIN_LED, HIGH);
  draw();
  digitalWrite(PIN_LED, LOW);
}

void loop() {
  if (rxFlag) {
    rxFlag = false;
    handlePacket();
  }
  uint32_t now = millis();
  if (now - lastDraw > 1000) {  // refresh "seconds since last packet"
    lastDraw = now;
    draw();
  }
  if (now - lastHeader > 30000) {  // re-send header so a late-opened dashboard sees it
    lastHeader = now;
    printHeader();
  }
}
