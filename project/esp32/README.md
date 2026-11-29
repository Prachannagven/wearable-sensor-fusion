# Wireless telemetry on the ESP32-C6-DevKitM-1

The bridge forwards the STM32 Full System CSV from USART3 to one TCP client. The laptop and ESP32 use the same trusted Wi-Fi network. The STM32 firmware and CSV format can be used as-is.

## Wiring

| STM32F407 Discovery | ESP32-C6-DevKitM-1 |
| --- | --- |
| `PD8` (USART3 TX) | `18` (GPIO18, J3 pin 9) |
| `GND` | `G` (ground) |

Power each board through its own USB port for bench testing. Leave `PD9` and ESP32 GPIO19 disconnected for the wireless link. Onboard fall acknowledgment still works via the STM32 user button. See the [Discovery wiring](../docs/WIRING.md) and [Espressif pinout](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32c6/esp32-c6-devkitm-1/user_guide.html#header-block).

## Upload and connect

1. Copy `telemetry_bridge/wifi_secrets.example.h` to `telemetry_bridge/wifi_secrets.h`. Set your 2.4 GHz network name and password in the copy. Git ignores that file.
2. In Arduino IDE, add the [Espressif Boards Manager index](https://espressif.github.io/arduino-esp32/package_esp32_index.json) under **File → Preferences → Additional Boards Manager URLs**. Install **esp32 by Espressif Systems** version 3.x or later and open `telemetry_bridge/telemetry_bridge.ino`. Select **ESP32C6 Dev Module**. To use the native USB connector, set **USB CDC On Boot → Enabled** and select its serial port. For the USB-to-UART connector, set **USB CDC On Boot → Disabled** and select the bridge's serial port. Upload the sketch to the ESP32.
3. Open the ESP32's serial monitor at 115200 baud and send `i`. Copy the `socket://` endpoint printed after it joins Wi-Fi.
4. From the repository root, start the dashboard with that endpoint. Replace the example IP address below with the ESP32's address.

   ```powershell
   python project/tools/dashboard.py socket://192.168.1.42:3333
   ```

   Add `--log wireless.csv` to keep a capture, or use `python project/tools/serial_logger.py socket://192.168.1.42:3333 wireless.csv` for logging without the dashboard. Run one client at a time. If the Wi-Fi connection drops, restart the laptop tool once the ESP32 prints its endpoint again.
