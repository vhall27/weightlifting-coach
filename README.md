# LiftCoach

LiftCoach is a weightlifting feedback device built around the Seeed Studio XIAO ESP32-C3. It uses a distance sensor to count reps and estimate bar speed, an accelerometer to estimate movement stability, and a vibration motor to give feedback when the bar moves too fast.

[Read the full project report here](https://github.com/vhall27/weightlifting-coach/blob/main/AA126%20Personal%20Project%20Report.pdf)

## Files

- src/main.cpp: standalone, original firmware, with optional USB Serial controls.
- src/wifi.cpp: firmware with a Wi-Fi access point and phone dashboard.
- data/dashboard.html: HTML, CSS, and JavaScript for the dashboard. 
- platformio.ini: PlatformIO build settings and library dependencies.

Both firmware versions are separate build environments. Only one is uploaded to the board at a time. 

## Hardware

| Component | Connection |
| --- | --- |
| XIAO ESP32-C3 | Microcontroller |
| LIS3DH accelerometer | I2C address 0x18 |
| VL53L0X distance sensor | I2C address 0x29 |
| I2C SDA | D4 |
| I2C SCL | D5 |
| Vibration motor transistor | D1 |

## Setup

Install the PlatformIO IDE extension in VS Code and open the LiftCoach folder. PlatformIO will install the required Arduino libraries.

### Standalone version

In the PlatformIO terminal:

```
pio run -e standalone -t upload
pio device monitor -b 115200
```

Place the bar at its starting position before powering on. The device automatically calibrates and starts counting reps. The Serial Monitor is optional.

Commands: start [travel_cm] [speed_cm_s] [feedback_0_or_1], finish, status, results, motor, help.

### Phone-connected version

Upload the Wi-Fi firmware and then the dashboard file system:

```
pio run -e wifi -t upload
pio run -e wifi -t uploadfs
```

Connect your phone to the LIFT-Coach Wi-Fi network (password: liftcoach). Open http://192.168.4.1 in the phone's browser. No internet connection is required.

If you edit dashboard.html, upload the file system image again. For a simulated preview, open dashboard.html directly in a browser.

## Notes

The stability score is an experimental indicator of lateral acceleration. Data is stored temporarily in device memory; export the set before restarting the board.

The Wi-Fi firmware is adapted from the saved v5 sketch to serve its existing dashboard from LittleFS rather than embedding HTML in C++.

The graphical user interface (GUI) and mobile device connectivity were implemented with the assistance of generative AI.
