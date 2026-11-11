# Lab 5: Cloud Communication (MQTT over TLS)

Your ESP32 publishes BMP280 temperature/pressure and the knob position to your own
**HiveMQ Cloud** broker over MQTT on port 8883 (TLS). **Node-RED** on a team laptop subscribes,
draws a live dashboard, and raises an alert when the broker reports your device **offline**
(its Last Will).

```
BMP280 + pot -> ESP32 --Wi-Fi/TLS/MQTT:8883--> HiveMQ Cloud --> Node-RED (dashboard + alert)
```

## Build and run
1. Open this folder in VS Code with PlatformIO. Build once to download the libraries.
2. Set `TEAM_ID` at the top of `src/main.cpp` (e.g. `"T07"`).
3. Complete TODOs 1-6 in `src/main.cpp` (search for TODO). It compiles before you start.
   Until TODO 1 and 2 are done, the board asks for credentials on every boot.
4. Upload, open the Serial Monitor (115200). On first boot, type your Wi-Fi and HiveMQ
   credentials when asked. They are stored in NVS flash, not in the code.
5. Node-RED: import `nodered/flows.json`, set the broker host and credentials, finish the
   two TODOs in the flow (gauge/chart, offline alert), Deploy, open
   http://localhost:1880/dashboard/lab5

Serial commands: at startup `PROVISION` / `FORGET` (3 s window, press EN to reboot);
while running `HELP`, `STATUS`, `PUB`, `PROVISION`, `FORGET`.

Wiring: nothing new. BMP280 on I2C (SDA 21, SCL 22, 0x76), potentiometer wiper on GPIO 34,
SPI OLED (CS 5, DC 16, RES 17).

**Never commit passwords.** `.gitignore` is included. Type `FORGET` before you return the kit.

---

## Publish Rate Justification (`PERIOD_MS = 5000`)

For Team 10, `PERIOD_MS` is set to **5000 ms (5 seconds)**:

1. **Environmental Dynamics:** Room temperature and atmospheric pressure change on the scale of minutes to hours. Publishing faster than once every 5 seconds yields identical, redundant sensor data.
2. **Quota & Traffic Budgeting:**
   - Daily volume: $\frac{86,400,000\text{ ms}}{5,000\text{ ms}} = 17,280\text{ messages/day}$.
   - Over the 72-hour reliability test: $17,280 \times 3 = \mathbf{51,840\text{ messages}}$.
   This comfortably stays well below the free-tier quota of the cloud broker (EMQX Serverless provides 1,000,000 session minutes and 1 GB of bandwidth), conserves ESP32 battery/power, and minimizes RF congestion on 2.4 GHz Wi-Fi.
3. **User Responsiveness:** 5 seconds provides a lively, responsive experience on the Node-RED dashboard when testing live potentiometer (knob) rotations or warming the BMP280 with a finger.
4. **Offline Detection Independence:** The telemetry publish period does **not** affect how quickly the device is marked "offline" when power is pulled; that latency is strictly determined by the 15-second MQTT keepalive timer ($1.5 \times 15\text{ s} \approx 22.5\text{ s}$).

---

## Part D: Project Analysis (Written Submission)

### Prompt: Where is the weakest point in this pipeline, and what would it cost to fix?

#### 1. The Weakest Security Link: `net.setInsecure()` (Bypassed Broker Certificate Verification)
* **The Vulnerability:** Although the connection uses TLS on port 8883, the client calls `net.setInsecure()`, disabling X.509 certificate validation. While this protects against passive eavesdroppers, it leaves the system completely vulnerable to active Man-in-the-Middle (MITM) attacks. Anyone on the same public, dormitory, or rogue hotspot network can perform ARP spoofing or DNS redirection, present a forged SSL certificate, terminate the TLS handshake, and capture the plaintext MQTT username and password. With those credentials, an attacker can hijack the broker account, inject forged sensor data, or issue unauthorized control commands.
* **Cost to Fix:** 
  - **Financial:** Free ($0). Standard public root CAs (Let's Encrypt / DigiCert) are publicly available.
  - **Memory:** Negligible (~1.5–3 KB of flash to store the root CA certificate or load `esp_crt_bundle`).
  - **Complexity & Maintenance:** Moderate. The ESP32 must synchronize its system clock using NTP at boot to validate certificate start/expiration dates. Furthermore, CA certificates expire every few years, requiring an OTA (Over-The-Air) firmware update mechanism or root bundle rotation to prevent bricking field devices.

#### 2. The Weakest Reliability Link: Local Laptop-Hosted Node-RED
* **The Vulnerability:** The central dashboard and alerting engine run locally on a student laptop. If the laptop lid closes, the OS enters power saving/sleep, or Wi-Fi drops, the entire monitoring and alert pipeline goes dark. The device may fail or disconnect in the cloud, but no one will receive the alert.
* **Cost to Fix:**
  - **Financial:** ~$3–$5/month for a lightweight cloud VPS (e.g., AWS t4g.nano, DigitalOcean Droplet, or Railway/Render container) or ~$35 one-time for an always-on Raspberry Pi running on wired Ethernet.
  - **Complexity:** Low. Containerizing Node-RED using Docker takes under 30 minutes and guarantees 24/7 uptime with automated email/SMS webhook notifications regardless of whether personal laptops are powered on.
