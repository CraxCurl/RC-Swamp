# SWAMP board setup

Use the same [Swamp sketch](Swamp/Swamp.ino) for the ground hub and each drone. The generated `Swamp/Board.h` configures one particular board. Use ESP32 Dev Module with Espressif Arduino core **4.0.0** and ESP-NOW v2 on all boards. These builds use the ESP-IDF 6 callback API.

## Plan the hardware

- Each drone has one Wi-Fi station, one MPU and one unique hotspot SSID. The ESP32 radio must stay on the drone hotspot’s channel. Use a separate USB hub for each distinct channel. Group up to seven configured drones per hub. This project limits the group size for encrypted peer compatibility. See [Espressif’s ESP-NOW guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html).
- Check each hotspot’s real 2.4 GHz channel before generating the files. On Windows, `netsh wlan show networks mode=bssid` can show the channel for each visible SSID. Channel 1 in the example is a placeholder. Repeat the check after a hotspot changes channel.
- The hub needs a data-capable USB cable and no MPU. Configure each drone board for its actual wiring. GPIO 32/33 matches the previous two-board project. The firmware also supports 21/22.

| MPU breakout | Default ESP32 | Alternate ESP32 |
| --- | --- | --- |
| SDA | GPIO 32 | GPIO 21 |
| SCL | GPIO 33 | GPIO 22 |
| GND | GND | GND |
| Supply and pull-ups | 3.3 V compatible | 3.3 V compatible |

Check the breakout’s supply requirements and use 3.3 V I²C logic. Both 0x68 and 0x69 are probed. Firmware accepts WHO_AM_I 0x70 or 0x71. It retries a missing MPU and independently probes the AK8963 on MPU-9250 boards. See the [MPU register comparison](https://www.cdiweb.com/datasheets/invensense/tdk-invensense-mpu9250-and-mpu6500.pdf) and [AK8963 data sheet](https://web.enib.fr/~kerhoas/iot/reseau-de-capteurs/carte-imu-mpu9250/documents/INVENSENSE/AK8963.pdf).

## Identify and pair

1. Run `npm run board -- identify` from the repository root. Open `Swamp/Swamp.ino` in Arduino IDE. Upload the identification build to each intended board and record the **station MAC** printed at **921600 baud**. This replaces existing firmware. If the station MACs are already known, skip this step.
2. Copy `fleet.example.json` to `fleet.local.json`. Replace every placeholder MAC and channel. Verify the two SSIDs, edit the `sda` and `scl` values for each board and add an optional `password` per drone if needed. Add more drone entries with unique IDs 1–255. Each channel needs exactly one hub.
3. Run one command from the table, then compile and upload **before** generating the next target. Reopen the sketch if the IDE has cached Board.h. Select the correct USB port each time. A board with a mismatched station MAC stays in identification mode.

| Example target | Command |
| --- | --- |
| Hub on channel 1 | `npm run board -- hub-1` |
| First drone | `npm run board -- 1` |
| Second drone | `npm run board -- 2` |
| Additional hub on channel 6 | `npm run board -- hub-6` |

4. Keep `fleet.keys.json`, `fleet.local.json`, `Swamp/Board.h` and compiled binaries private. Keep the same keys file across builds. Each node receives its own local key and the hub receives its peers’ keys. Rebuild the hub after adding peers. If keys are lost or changed, reflash affected boards with matching keys.
5. Close Serial Monitor. Start the dashboard and connect each USB hub. Confirm the hub channel, drone ID and sensor type. Verify that disconnecting one drone makes its controls disappear while other nodes keep reporting.

## Bench checks

- Keep the sensor still for 200 consecutive calibration samples. Acceleration magnitude at rest should be near 1 g. Tilt one board and confirm that only its own readings change. Both sensor chips use ±2 g and ±250 °/s ranges, so values can saturate during fast motion.
- The radio sends status around 10 Hz. Check **Send failures** and link freshness before opening video. Failure counts are cumulative local frame or transmission errors. They do not measure the end-to-end packet loss rate.
- With the drone stationary, put a distinct object in front of each lens. Select **Front** and then **Bottom**. Confirm visually that the images differ. The board sends UDP 0x06 with lens 1 or 2 to the drone gateway on port 7099 and reconnects the stream. A label alone cannot verify a physical switch.
- An ESP-only state means the hub is hearing the node but the configured hotspot has not been confirmed. Check SSID, password and channel. If no telemetry arrives, verify that each physical board has its own generated header, correct station MAC and matching keys. Recheck the hotspot channel if it changed after reboot.
- If frames never arrive, check the camera endpoint and format against the [preview limits](README.md#preview-limitations). Reduce the drone camera resolution if supported. Check the Python environment with `python -c "import av, PIL"`. Close competing camera clients.
- The hub firmware only accepts lens requests. Preview leases time out after 3.5 seconds without renewal. No flight commands are issued by this station.

## Transport

USB packets start with ASCII `SWMP`, a little-endian uint16 length, and that many packet bytes. The ten-byte packet header has four uint8 fields (kind, drone ID, lens, token) followed by three little-endian uint16 fields (sequence, offset, total). Each packet carries up to 1300 data bytes. Kinds 0 and 1 contain hub and drone JSON. Kinds 2, 3 and 4 contain JPEG, RTP/JPEG scan or H.264 fragments. Kind 5 is a radio view request. USB commands use `V <id> <lens> <token>` with a newline. The station rejects mismatched sequences, expired sources and previous request tokens.
