# SWAMP | Local fleet station

SWAMP monitors multiple RC UFO drones from one local dashboard. Each drone carries an ESP32 and an MPU-6500 or MPU-9250. A separate USB ESP32 acts as the ESP-NOW hub for each Wi-Fi channel in use.

```text
Drone 1 hotspot ─ Wi-Fi ─ ESP32 + MPU ─┐
Drone 2 hotspot ─ Wi-Fi ─ ESP32 + MPU ─┴─ ESP-NOW channel 1 ─ USB hub ─┐
Drone 3 hotspot ─ Wi-Fi ─ ESP32 + MPU ─── ESP-NOW channel 6 ─ USB hub ─┴─ Node.js ─ browser
```

Each onboard ESP32 connects to its own SSID. The gateways can all have the same IP. The laptop only needs the hub USB connections. The new firmware sends camera selection and heartbeat packets. It does not arm a drone, start a flight loop, or forward flight commands.

## Get started

1. Install Node.js 22 or later, Python 3.10 or later and the ESP32 Arduino core 4.0.0. In this directory run the following commands.

   ```sh
   npm ci
   python -m pip install -r requirements.txt
   npm start
   ```

2. Open [the local station](http://127.0.0.1:8080). Windows users can also run `start.bat` after installing the dependencies. Set `PORT` to change the local port. The decoder uses `python` unless `PYTHON` points at another interpreter.
3. Follow the [board setup and pairing guide](ESP32.md) before connecting a hub. Existing Bluetooth firmware uses a different protocol.
4. Close Serial Monitor. Use **Connect hub** to open the correct USB port. Repeat for other channels. A USB connection alone does not mark a hub online. The app waits for a SWAMP heartbeat.
5. Power up the drones and keep their sensors still until calibrated. Check the individual drone IDs, RSSI and chip models. **ESP only** means the radio can report telemetry but the board has no confirmed connection to its configured drone hotspot.

## Using the dashboard

- **Fleet** lists discovered drones. Select one with a fresh hotspot link to reveal **Front** and **Bottom**. There is one active lens on the drone’s shared stream and one preview per hub. Requesting another preview on that channel replaces the old one for all local tabs. Leaving the view stops its preview. Snapshot saves the displayed JPEG.
- **Telemetry** displays raw accelerometer and gyro axes, gyro bias and corrected rates, chip temperature, acceleration magnitude, estimated roll and pitch, relative yaw, and available MPU-9250 magnetic axes. Yaw is integrated and drifts. Magnetic readings use factory sensitivity adjustment only. Acceleration includes gravity. Missing readings are shown as unavailable. No GPS, thrust, position or altitude is inferred.
- **Export CSV** downloads the selected drone’s most recent approximately 18,000 status packets in memory, about 30 minutes at 10 Hz. Export before stopping the server. Times are UTC reception times plus board uptime. Empty fields indicate unavailable data. The first seven drone feedback bytes are included when available, excluding the credential fields.
- **Activity** shows the last 200 local page events. Session time starts when the page loads.

### Preview limitations

The [RC UFO protocol notes](working.md) describe a single endpoint with a UDP lens selector. The label shows the requested lens. The drone does not provide independent proof of optical position. Check each lens on the bench. ESP-NOW preview is bandwidth-limited and intended for inspection, not flight navigation. No simulated feed is substituted.

The onboard client requests RTSP over UDP on port 7070 at `/webcam`, then tries HTTP MJPEG and snapshot endpoints on 8080 and 80. Supported formats are complete JPEG images, [RTP/JPEG types 0 and 1](https://www.rfc-editor.org/rfc/rfc2435.html) and a subset of H.264 with in-band SPS/PPS and independently decodable single-slice IDR frames. Streams requiring authentication, interleaved TCP, out-of-band parameter sets or other packet formats may need a model-specific adapter. Each preview picture must fit 60,000 bytes. At most about 2.5 preview frames per second are requested. Radio contention and large images can lower this substantially.

### Local integration

| Endpoint | Purpose |
| --- | --- |
| GET /api/ports | Enumerate serial ports without opening them |
| POST /api/hub | JSON `{"port":"COM9"}` or `{"port":"COM9","close":true}` |
| GET /api/fleet | Hub and drone status without pairing keys or raw frame data |
| POST /api/view | JSON `{"id":1,"lens":1}`. Use 0 to stop, 1 for front or 2 for bottom |
| GET /api/drones/1/frame.jpg | Latest fresh preview, or HTTP 404 |
| GET /api/drones/1/log.csv | Per-drone history with units in column names |
| WS /live | JSON status and binary images prefixed by drone ID, lens and request token, one byte each |

Keep a WebSocket viewer connected for previews. Status expires after 2.5 seconds for drones and 3.2 seconds for hubs. A frame is considered stale after 3 seconds. The loopback server accepts same-origin browser requests. It does not serve the repository root.

### Development

Run `npm test` for serial, routing, lens, JPEG, export, HTTP, WebSocket and legacy checks. Run `python -m unittest discover` for Python checks. Tests use isolated fixtures and do not open hardware. A successful compile and test run do not verify a physical camera or radio.

The previous flight interface remains available separately via `npm run legacy` using its matching older firmware and the files under `public/`. Stop the fleet server first or choose another port. The legacy server starts sending UDP packets on launch. The previous Python server and flight scripts use that older architecture. See [historical cockpit notes](LEGACY.md).
