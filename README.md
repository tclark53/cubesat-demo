# CubeSat Christmas demo: firmware + ground station

Two Heltec WiFi LoRa 32 V3 boards and Board 1.

| Part | Runs | Does |
|---|---|---|
| **Heltec #1, payload** | `src/payload/` | Reads Board 1's INA226 (battery V, I) and the BNO085 IMU, sends a LoRa packet every 2 s |
| **Heltec #2, ground** | `src/ground/` | Receives packets, shows them on its OLED, prints CSV over USB |
| **Laptop** | `dashboard/dashboard.html` | Live charts from the ground Heltec (Chrome or Edge, works offline) |

Radio: 915 MHz, SF9, BW 125 kHz, CR 4/7, sync word 0x12. Transmit power 20 dBm (flight setting; use 10 for bench testing).

---

## 0. One-time setup (VS Code)

1. Install the **PlatformIO IDE** extension in VS Code.
2. Install the **CP210x USB driver** if your computer doesn't see the Heltec (Silicon Labs, Windows/macOS).
3. **File → Open Folder →** this `cubesat-demo` folder. PlatformIO downloads the ESP32 toolchain and libraries the first time you build (a few minutes).
4. Build both: PlatformIO sidebar → **Project Tasks → payload → Build**, then **ground → Build**.
   Or in a terminal: `pio run`.

> If a build fails, paste the error to Claude in VS Code. Libraries are pinned: RadioLib 7.x (8.x changed its API), Adafruit BNO08x, ThingPulse SSD1306.

**Screw the antennas on both Heltecs before powering them.** Transmitting without an antenna can damage the radio.

---

## Stage A: two Heltecs talking (USB only, no Board 1)

1. Plug in **Heltec #2** → `pio run -e ground -t upload` → OLED shows "Listening".
2. Plug in **Heltec #1** → `pio run -e payload -t upload`.
3. Open the payload's serial monitor (`pio device monitor -e payload`). You should see:
   ```
   [LoRa] OK: 915.0 MHz, SF9, BW 125 kHz, 20 dBm
   [INA226] not found (fine if Board 1 isn't connected), will keep trying
   [IMU] not found ...
   [TX] #0  V=0.000 V ...
   ```
4. The ground OLED shows `#seq  -40dBm ...` updating every 2 s. ✅ **Radio link works.**
5. **Close the serial monitor** on the ground board, open `dashboard/dashboard.html` in Chrome → **Connect ground Heltec** → pick its port. Packets appear. (Try **Demo data** any time to check the page with no hardware.)

| Symptom | Fix |
|---|---|
| `[LoRa] init FAILED` / LED blinking fast | Wrong board or bad USB cable; reflash |
| Payload TXs but ground shows nothing | Antennas on both? Both flashed from the same code? Boards >1 m apart (too close can saturate) |
| Dashboard "Serial error" | Another program has the port open (close PlatformIO monitor / Arduino) |

## Stage B: add the BNO085 (payload still on USB)

Wire the BNO085 to Heltec #1 (its own I2C bus):

| BNO085 pin | Heltec #1 pin |
|---|---|
| VIN (or 3V3) | **3V3** |
| GND | **GND** |
| SDA | **GPIO40** |
| SCL | **GPIO39** |

Reset the payload. The serial monitor should show `[I2C IMU ...] found: 0x4A` (or 0x4B) and `[IMU] BNO085 at 0x4A`. Tilt the board; the dashboard's **Tilt** chart follows it, and shaking it spikes **Turbulence** and counts **Gusts**.

| Symptom | Fix |
|---|---|
| Scan finds nothing | SDA/SCL swapped, or no power to the IMU |
| Found at 0x4A/0x4B but `[IMU] not found` | Breakout set to SPI/UART mode: check its PS0/PS1 pads are low (I2C). Then try `IMU_I2C_HZ 100000` in `src/payload/main.cpp` |
| Tilt freezes after a while | BNO085 reset; the code re-enables reports, but loose wires cause this. Shorten jumpers |

## Stage C: Board 1 bring-up (no Heltec attached yet)

Do this with a meter. Stop at the first step that looks wrong.

1. **Look:** solder bridges on U1/U2 (QFN), parts rotated, the "+" by the battery connector.
2. **Shorts, unpowered:** meter in resistance mode from each test point to GND: VBUS, SYS, VBAT, 3V3_FPGA, 3V3_RADIO, 1V2. Anything near 0 Ω = short, stop. (A value that climbs as caps charge is normal.)
3. **USB only, no battery:** plug a USB-C charger into J1.
   | Test point | Expect |
   |---|---|
   | VBUS | ~5.0 V |
   | SYS | ~4.4 V |
   | 3V3_FPGA | **~3.28 V** |
   | 1V2 | ~1.20 V |
   | 3V3_RADIO | ~0 V (switch off, correct) |
   PGOOD LED on. If anything is hot, unplug.
4. **Battery:** check the cell's **red wire lines up with the "+"** silkscreen, then plug it in with USB still connected. CHG LED on; VBAT ~3.7–4.2 V.
5. **Battery only:** unplug USB. 3V3_FPGA and 1V2 must stay put. ✅ **Board 1 works.**
6. **Scope (optional):** probe 3V3_FPGA with the ground spring to the GND test point next to it. A few tens of mV of ripple is fine.

## Stage D: payload on Board 1 (tier 1 + 2)

**Unplug Heltec #1's USB first.** The Heltec and Board 1 must never both power the 3.3 V rail.

| Board 1 J3 pin | Net | → Heltec #1 pin |
|---|---|---|
| 7 | 3V3_FPGA | **3V3** |
| 8 | GND | **GND** |
| 25 | SDA | **GPIO41** |
| 26 | SCL | **GPIO42** |
| 29 | CHG | **GPIO5** |
| 30 | PGOOD | **GPIO6** |
| 28 | ALERT | GPIO7 (optional) |

BNO085 power moves to Board 1 too, so it doesn't share a Heltec pin:

| Board 1 J3 pin | → BNO085 |
|---|---|
| 9 (3V3_FPGA) | VIN |
| 10 (GND) | GND |

(BNO085 SDA/SCL stay on Heltec GPIO40/39.) Leave J3 pins 13–16 (3V3_RADIO) and 27 (EN_RADIO) unconnected.

Power Board 1 (battery and/or USB on J1). The payload boots off Board 1. On the dashboard:
- **Battery voltage** shows the real cell voltage ✅ **tier 1**
- **Battery current** is ~60–150 mA, with bumps during each transmit; it goes negative while USB charges the cell
- Tiles say "Charging" / "On battery" from CHG/PGOOD
- Packets arriving across the room ✅ **tier 2**

To reflash the payload later: unplug J3's 3V3 jumper (pin 7) first, then plug in USB.

## Flight (tier 3)

1. Check that `platformio.ini` has `-D LORA_TX_DBM=20` (the current setting) and that the payload was flashed with it. For bench testing, change it to `10` and reflash. (Antenna on!)
2. Full charge indoors. Everything in the padded box, antenna pointing down out of the box.
3. Ground Heltec + laptop with the dashboard. **Download CSV** after the flight for your data.
4. Range test first: walk the payload 100 m away and check packets still arrive.

## Packet (26 bytes)

`seq, uptime, cell mV, current (0.1 mA), flags, IMU type, pitch, roll, turbulence mg, peak mg, rotation, gusts`. See `include/telemetry.h`. The ground prints CSV lines starting with `T,` (header line `#H,...`).

- **Turbulence** = standard deviation of total acceleration over each 2 s window, in milli-g. It's a gustiness index, not wind speed.
- **Gust** = acceleration leaves 1 g ± 0.35 g (ends back inside ± 0.15 g).
- **Tilt** = BNO085 fused orientation (game rotation vector).
- **Current sign:** + = battery discharging, − = charging.

## If a sensor fails

The radio runs separately from the sensors, so a loose or stuck I2C wire doesn't stop packets. The affected readings are marked missing, and the payload keeps trying to reconnect that sensor.

## If you bring a different IMU

The payload also auto-detects MPU-6050/6500/9250, ICM-206xx, ICM-20948, LSM6DS, LSM9DS1, BMI160 and BNO055 on the IMU bus (LSM6DSO32 reads ±16 g scaled as ±8 g).
