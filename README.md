# AgriBot software stack
ESP32-S3 + EC200U (LTE/GNSS) -> HTTPS -> Node server -> WebSocket -> dashboard

## 1. Server (Render / any Node host)
    cd server && npm install && node server.js
Env vars: DEVICE_KEY (shared secret with the bot), DASH_PASS (dashboard password, optional).
On Render: Build `npm install`, Start `node server.js`, root dir `server`.

## 2. Firmware (PlatformIO, Arduino-ESP32 v3.x)
Edit `firmware/src/config.h`: APN, SERVER_URL (https://<app>.onrender.com/api/telemetry), DEVICE_KEY, pins, soil calibration. Then `pio run -t upload`.

## 3. Dashboard
Open the server URL. Click the map to add waypoints -> Send route -> Auto. Manual drive: buttons / WASD.

## Wiring notes (default pins in config.h)
- Power: motors, MG996R (5-6 V, ~2 A stall) and the LTE modem (2 A bursts) need their own supplies/regulators; share GND with the ESP32.
- HC-SR04 ECHO is 5 V -> use a divider to 3.3 V. Avoid GPIO 35-37 (octal PSRAM), 0, 3, 45, 46.
- VL53L0X: XSHUT pins let firmware assign addresses 0x30/0x31. Mounted front-left (-25 deg) and front-right (+25 deg); ultrasonics at 0/90/180/270 deg. Change `SEN` in index.html if you mount differently.

## How it behaves
- Latency: commands ride the 1 s telemetry response, so manual driving has ~1-2 s lag. Fine for a slow field rover; for lower latency switch to MQTT/TCP.
- Safety: bot stops if no server reply for 5 s, and blocks forward/reverse motion toward obstacles < 25 cm. E-STOP in the dashboard overrides everything.
- Auto mode steers by GPS only (no compass): it learns heading from consecutive fixes, so it needs open sky and ~2 m of travel. Add a magnetometer for precise turning.
- GNSS: needs an EC200U variant with GNSS and an active antenna (AT+QGPS). SSL certificate checking is off (seclevel 0); load a CA for production.
