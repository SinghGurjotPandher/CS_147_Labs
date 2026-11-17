# Cooler Temperature Change Identifier (Project Team 10)
## Project — Vertical Slice Check

**Team 10:**
- Caden Lee (`cadenl4@uci.edu`)
- Daniel Wenxi Wu (`wudw1@uci.edu`)
- Gurjot Singh Pandher (`pandherg@uci.edu`)

---

## 1. Vertical Slice Objective
The test requires: **one real sensor value travels the entire path and appears on your dashboard**.

This implementation achieves a full vertical slice:
1. **Sensors on I2C**:
   - **BMP280** (`0x76`): Ambient temperature (°C) and atmospheric pressure (hPa).
   - **MPU-6050** (`0x68`): 3-axis accelerometer detecting lid opening motion.
2. **Local Display**:
   - **SPI OLED (SSD1306)** displays live temperature, lid open/closed state, and network connectivity.
3. **Cloud Connectivity**:
   - **ESP32** connects via Wi-Fi and publishes JSON telemetry over **MQTT (TLS, port 8883)** to a cloud MQTT broker (currently **EMQX Cloud**; HiveMQ Cloud also works).
4. **Laptop Dashboard**:
   - **Node-RED** subscribes to `iot/T10/telemetry` and displays a real-time **Temperature Gauge**, a **Temperature History Chart**, and a **Lid State Indicator** at `http://localhost:1880/dashboard/cooler`.

---

## 2. User, Physical Placement & Waterproofing

- **Target User & Decision:** A camper keeping food and drinks cold in an ice chest. If temperature exceeds **40°F (4.4°C)** or the lid is left unlatched, food spoils. The dashboard alerts them to add ice or shut the lid before food is ruined.
- **Physical Layout (ESP32 Outside, Sensors Inside):**
  - **ESP32 Outside:** Sits on top of the cooler lid or side so Wi-Fi is not blocked by cooler insulation and the OLED screen remains visible.
  - **Connecting Wires:** 4 standard jumper wires (3V3, GND, SDA, SCL) run under the cooler lid's soft rubber rim without breaking the thermal seal.
  - **Sensors Inside:**
    - **MPU-6050 (Motion):** Taped to the **underside of the lid** so it tilts and registers movement when opened.
    - **BMP280 (Temperature):** Taped high up on the **inside wall** to monitor air temperature while staying above pooling meltwater.
- **Waterproofing (Lab Method):** Enclose the sensor board in a small **Ziploc snack bag** (with wires exiting through a taped corner) or seal solder pins with electrical tape/hot glue to protect against condensation and melting ice.

---

## 3. Hardware Wiring

Both sensors share the ESP32 hardware I2C bus:

| Component | Pin | ESP32 GPIO | Notes |
|---|---|---|---|
| **BMP280** & **MPU-6050** | VCC | 3V3 | Power rail |
| **BMP280** & **MPU-6050** | GND | GND | Ground |
| **BMP280** & **MPU-6050** | SDA | **GPIO 21** | I2C Data line |
| **BMP280** & **MPU-6050** | SCL | **GPIO 22** | I2C Clock line |
| **MPU-6050** | AD0 | GND | Sets I2C address to `0x68` |
| **SPI OLED** | CS | **GPIO 5** | Chip Select |
| **SPI OLED** | DC | **GPIO 16** | Data / Command |
| **SPI OLED** | RES / RST | **GPIO 17** | Reset |
| **SPI OLED** | D0 / SCK | **GPIO 18** | SPI Clock |
| **SPI OLED** | D1 / MOSI | **GPIO 23** | SPI Data |
| **Buzzer** | Signal | **GPIO 27** | Driven by `tone()` |
| **LED 1 (Red)** | Anode | **GPIO 2** | Out of range (alert) |
| **LED 2 (Yellow)** | Anode | **GPIO 4** | Within 1 °C of a limit |
| **LED 3 (Green)** | Anode | **GPIO 15** | Safe (inside range) |

---

## 4. Telemetry JSON Format

Published to `iot/T10/telemetry`:
```json
{
  "seq": 105,
  "temp_c": 3.82,
  "press_hpa": 1012.45,
  "motion_g": 1.15,
  "lid_open": true,
  "rssi": -62,
  "uptime_s": 420
}
```

- When the cooler lid opens (detected by MPU-6050 motion/tilt):
  - Telemetry is published **immediately**.
  - The sampling rate temporarily increases to **every 5 seconds** (`PERIOD_FAST_MS`) to capture temperature ingress.
- When stationary / closed:
  - Publishes every **15 seconds** (`PERIOD_NORMAL_MS`).

## 5. How Lid Motion & Tilt Detection Works

The device uses the onboard **MPU-6050** 3-axis accelerometer configured for $\pm 2\,\text{g}$ full scale ($16,384\text{ LSB/g}$).

### 1. Physical Principle
- **At Rest (Lid Closed / Stationary):** 
  The sensor only experiences static Earth gravity ($1.0\,\text{g}$). The vector magnitude is:
  $$|\mathbf{a}| = \sqrt{a_x^2 + a_y^2 + a_z^2} \approx 1.00\,\text{g}$$
  In a closed horizontal cooler, the gravity vector points primarily along one axis (e.g. $a_z \approx 1.0\,\text{g}$, $a_x \approx 0$, $a_y \approx 0$).
- **Lid Opening (Motion & Rotation):**
  When someone opens the cooler lid:
  1. **Dynamic Acceleration / Jerk:** The lifting motion imparts dynamic inertial acceleration, causing $|\mathbf{a}|$ to spike or dip away from $1.00\,\text{g}$ ($| |\mathbf{a}| - 1.0 | > 0.30\,\text{g}$).
  2. **Tilt / Orientation Angle Change:** As the lid pivots along its hinge, the gravity vector rotates relative to the sensor, causing a significant shift between axes ($\Delta a_x$ and $\Delta a_y$).

### 2. Detection Algorithm in Code (`updateLidState()`)
The ESP32 samples the accelerometer every **100 ms**:
```cpp
// 1. Calculate combined vector & tilt difference from previous sample
float delta = fabsf(curr.mag - lastAccel.mag) +
              fabsf(curr.x - lastAccel.x) * 0.5f +
              fabsf(curr.y - lastAccel.y) * 0.5f;

// 2. Trigger if motion delta or dynamic magnitude deviation exceeds threshold
bool motionNow = (delta > 0.25f) || (fabsf(curr.mag - 1.0f) > 0.30f);
```

### 3. State Machine & Event Dispatching
- **Transition to OPEN:**
  - `lidOpen` becomes `true`.
  - The buzzer beeps a short 150 ms chime (`tone(IoTPins::BUZZER, 1800, 150)`).
  - Telemetry is published to the broker **immediately** (no waiting for the normal timer).
  - Sampling switches from **15 seconds** down to **5 seconds** (`PERIOD_FAST_MS`) to track temperature changes while open.
- **Stationary Hold Window:**
  - A 10-second hold timer (`LID_HOLD_TIME_MS = 10000`) prevents false flapping while someone is reaching inside. Once the lid remains still for 10 seconds, it transitions back to `CLOSED`.
- **Manual Serial Simulation:**
  - You can also type `OPEN` into the Serial Monitor to simulate a lid opening event on demand during testing.

---

## 6. Setup & Running the Vertical Slice

### Step 1: Upload Firmware to ESP32
From VS Code PlatformIO or terminal:
```bash
~/.platformio/penv/bin/pio run -t upload -d Cooler_Project
```
Open the Serial Monitor at **115200 baud**:
```bash
~/.platformio/penv/bin/pio device monitor -d Cooler_Project
```

### Step 2: Provision Wi-Fi and MQTT Broker Credentials
On first boot, the ESP32 prompts for credentials and stores them securely in non-volatile flash (NVS) using the `Preferences` library (so secrets are never committed into git):
1. **Wi-Fi SSID**
2. **Wi-Fi Password** (leave empty for open networks)
3. **MQTT Host**: your broker hostname (e.g. `xxxx.ala.eu-central-1.emqxsl.com` or `xxxx.s1.eu.hivemq.cloud`)
4. **MQTT Username**
5. **MQTT Password**

*(Note: Type `PROVISION` at any time to re-enter, or `FORGET` to erase).*

### Step 3: Start Node-RED Dashboard
1. On your laptop, start Node-RED:
   ```bash
   node-red
   ```
2. Open `http://localhost:1880` in your web browser.
3. Click the menu (top right) $\to$ **Import** $\to$ select `nodered/flows.json` from `Cooler_Project`.
4. Double-click the MQTT node $\to$ edit the `MQTT Broker` config:
   - **Connection tab**: Server = your broker hostname, Port = `8883`, check `Use TLS`.
   - **Security tab**: Enter your broker username and password.
5. Click **Deploy**.
6. Open the live dashboard at:
   ```
   http://localhost:1880/dashboard/cooler
   ```

---

## 7. Live Bench Check Demonstration Procedure

During the live check in Lab:
1. **Bootup & Scan**:
   - Power up the ESP32. Show the Serial Monitor output confirming I2C device discovery (`0x68` for MPU-6050 and `0x76` for BMP280).
2. **Verify Local OLED**:
   - Show the OLED display indicating `Cooler Monitor T10`, current temperature, `Lid: CLOSED`, and `MQTT: OK`.
3. **Demonstrate End-to-End Data Path on Dashboard**:
   - Open `http://localhost:1880/dashboard/cooler`.
   - Show the real-time temperature gauge and live history chart updating with real BMP280 readings.
4. **Trigger Lid Open / Motion Event**:
   - Lift or tilt the sensor breadboard (mimicking opening the cooler lid).
   - Observe the MPU-6050 instantly detect the motion:
     - The buzzer chirps.
     - The OLED switches to `Lid: OPEN (!)`.
     - An immediate MQTT message is published.
     - The Node-RED dashboard switches the indicator to `⚠️ LID OPEN`.

---

## 8. Temperature Threshold Alerts

The user sets a **low** and **high** temperature limit on the dashboard (Temperature Alerts group, two sliders). The ESP32 checks the temperature every 2 s and fires an alert the moment a limit is crossed.

**Data flow**
```
Dashboard slider ──► iot/T10/config  (retained JSON)  ──► ESP32 (saved to NVS)
ESP32 threshold check ──► iot/T10/alert (retained JSON) ──► Dashboard status text + popup
```

- `iot/T10/config`: `{"temp_low_c": 0.0, "temp_high_c": 4.4}`. It's **retained**, so the device picks up the latest limits whenever it (re)connects. The values are also stored in NVS, so they survive a reboot without Wi-Fi. Default: 0 – 4.4 °C (32 – 40 °F).
- `iot/T10/alert`: `{"seq":3,"state":"too_warm","temp_c":5.12,"temp_low_c":0.0,"temp_high_c":4.4,"uptime_s":812}`. `state` is `ok`, `too_warm` or `too_cold`. It's published on every state change and on reconnect.
- Telemetry now also carries `temp_low_c`, `temp_high_c` and `alert`, and the history chart draws the two limits as lines.

**On the device, when an alert fires:**
- Buzzer: two high beeps (too warm) or one long low beep (too cold), repeated every 60 s while out of range.
- Red LED = out of range, yellow = within 1 °C of a limit, green = safe.
- OLED line 2 shows `TOO WARM!` / `TOO COLD!`, otherwise the current range.

**Validation:** the limits must be within −40 to 85 °C, and high − low must be at least 1 °C. The dashboard snaps the sliders back and shows an error popup if not, and the firmware rejects bad values too.

**Testing without heat/ice:** type `THRESH <low> <high>` in the Serial Monitor (e.g. `THRESH 10 15` at room temperature should immediately trigger `too_warm`). This also republishes the retained config, so the dashboard sliders follow.
