<p align="center">
  <img src="docs/images/hero.png" alt="UV pure: an ESP32 water treatment tank" width="100%">
</p>

<p align="center">
  <img alt="board" src="https://img.shields.io/badge/board-ESP32-222222?style=flat-square">
  <img alt="sensors" src="https://img.shields.io/badge/sensors-pH,%20TDS,%20temp,%20level-222222?style=flat-square">
  <img alt="IoT" src="https://img.shields.io/badge/IoT-Blynk-222222?style=flat-square">
  <img alt="control" src="https://img.shields.io/badge/control-state%20machine-222222?style=flat-square">
</p>

<p align="center">
  <b>A small water treatment tank that fills, holds, drains and repeats on its own, while reporting water quality to a phone.</b><br>
  ESP32, relays, four water sensors and Blynk.
</p>

---

## Why this exists

Treating water in batches is simple when someone stands next to the tank: fill it, wait while it is treated, drain it, check the quality. This project hands that routine to an ESP32 so it runs on its own, and puts the water quality readings on an LCD and a phone.

## How it works

![Fill, treat for 3 minutes, drain for 1 minute, repeat. Diagram by the author.](docs/images/cycle.png)

1. **Fill.** The pump relay runs until the float switch reports a full tank.
2. **Treat.** Both relays off, hold for 3 minutes.
3. **Drain.** The valve relay opens for 1 minute, then the cycle starts again.
4. **Measure.** Every second the ESP32 reads pH, temperature and TDS. TDS uses a median of 30 samples and is compensated for temperature (2% per °C from 25 °C).
5. **Report.** Values and the current state go to a 20×4 I²C LCD, the serial port and Blynk.

## Features

- Runs unattended on one float switch and two timers.
- Water quality on the tank and on the phone at the same time.
- Wiring for every sensor in `Circuit/`, datasheets in `DataSheet/`.
- A plain version without Wi-Fi (`1.0 FullBasic`) and the IoT version (`2.0 IOT`).

## Quickstart

1. Open `2.0 IOT/2.0 IOT.ino` in Arduino IDE with the ESP32 board package and the Blynk library.
2. Fill in `auth`, `ssid` and `pass` with your own Blynk token and Wi-Fi.
3. Wire the sensors and relays as in `Circuit/`, calibrate pH, and upload.

## Repository layout

```
1.0 FullBasic/      standalone version, LCD only
2.0 IOT/            ESP32 + Blynk version
Full code 6-7-24/   versions used for testing and the presentation day
Circuit/            wiring for each sensor and module
DataSheet/          component datasheets
calculator/         power budget scripts
```

## Limitations and next steps

- The treatment time is fixed at 3 minutes. Tying it to a measured value would make the cycle adapt to dirtier water.
- pH and temperature use simple linear calibration factors.
- If the float switch fails, the pump has no timeout. A maximum fill time would be a cheap safety net.

## Credits

Built by Teerathap Yaisungnoen.

## License

No license file yet. All rights reserved until one is added.
