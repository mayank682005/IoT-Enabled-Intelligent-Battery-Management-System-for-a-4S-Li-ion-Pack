# IoT-Enabled Intelligent Battery Management System for a 4S Li-ion Pack

A 4S (14.8 V nominal, 16.8 V full) lithium-ion battery management system built from **discrete, widely available components** and controlled by an **ESP32**. It measures every cell, protects the pack, limits inrush current, balances the cells with an **inductor-based active balancer**, and serves a live dashboard from its own Wi-Fi hotspot.

Developed as a B.Tech Minor Project (ARP 455) at the University School of Automation and Robotics, GGSIPU East Delhi Campus.

> **Safety warning:** This is a prototype. Lithium-ion cells can catch fire if overcharged, over-discharged, short-circuited or overheated. Do not leave it unattended while charging, test with a current-limited bench supply first, and verify every protection threshold on your own hardware before relying on it.

---

## Features

- **Per-cell voltage sensing** with one differential amplifier per cell (LM324 quad op-amp, gain ≈ 0.7), so the stack's common-mode voltage is rejected
- **Active balancing** with three inductor stages (47 µH), each with two MOSFETs driven by complementary **25 kHz / 50 %** gate signals with **hardware dead time** (ESP32 MCPWM)
  - Stage 1: C1 ↔ C2
  - Stage 2: C3 ↔ C4
  - Stage 3: upper pair ↔ lower pair
- **Pack current sensing** with an ACS712-30A (33 kΩ / 47 kΩ divider to the ESP32), with zero-offset calibration at boot
- **Temperature sensing** with an LM35, with an automatic fan output and over-temperature protection
- **Low-side output stage with pre-charge:** a 100 Ω, 5 W resistor path first, then the main MOSFET once load current is detected
- **Charger control:** a MOSFET switches the input of a CC/CV buck charger, with auto-stop at full charge and a temperature cutoff
- **Latching fault protection:** over-voltage, under-voltage, over-current, over-temperature and sensor fault
- **SSD1306 OLED** with auto-rotating pages, plus a push-button to step through them
- **Web dashboard** over the ESP32's own hotspot (no internet needed) with live telemetry, graphs and control buttons
- **Settings stored in flash** (balancer, output and charger switches, current limit)
- Designed in **KiCad** (schematic and PCB)

---

## System overview

```
                 +-----------------------------+
 4S pack ------> | Cell sensing (LM324 x4)     | --\
                 | Current sensing (ACS712-30A)| ---\      +-----------+      OLED (I2C)
                 | Temperature (LM35)          | ----+---> |   ESP32   | ---> Web dashboard (Wi-Fi AP)
                 +-----------------------------+     |     |           | ---> Buzzer / fan / RGB LED
                                                     |     +-----+-----+
                                                     |           |
              6 gate signals (MCPWM) <---------------+           +--> Output FETs (pre-charge + main)
              -> 3 x inductor balancer                           +--> Charger input FET
```

### Output stage state machine

`OFF → PRECHARGE → MAIN`

1. Output enabled and no fault → resistor FET turns on (`PRECHARGE`).
2. After at least 1.5 s, when filtered load current exceeds 0.08 A for 300 ms → main FET joins (`MAIN`).
3. If current stays below 0.03 A for 3 s → back to `PRECHARGE`.
4. Any fault, or output switched off → both FETs off.

The RGB LED shows the state: red = off, orange = pre-charge, green = main.

---

## Hardware

| Block | Component |
|---|---|
| Controller | ESP32 30-pin dev board |
| Cell sensing | LM324 with 47 kΩ / 33 kΩ resistor networks (gain ≈ 0.7) |
| Current sensing | ACS712-30A (66 mV/A) + 33 kΩ / 47 kΩ divider |
| Temperature | LM35 (10 mV/°C) |
| Balancer | 3 × 47 µH inductor, 6 × MOSFET, BJT level-shift drivers; bootstrap for the top switch, PNP pull-up to the 16.8 V rail for the other high-side switches |
| Output stage | 2 × low-side N-MOSFET, 100 Ω 5 W pre-charge resistor |
| Charger | CC/CV buck module with a MOSFET on its input |
| Display | SSD1306 128×64 OLED (I2C) |
| Misc. | Fan, buzzer, WS2812 RGB LED, 2 push-buttons |

### Pin map

| Function | GPIO | Notes |
|---|---|---|
| Cell 1 / 2 / 3 / 4 sense | 32 / 33 / 35 / 34 | ADC1 (works with Wi-Fi on) |
| Current sense (ACS712) | 36 | ADC1 |
| LM35 | 39 | ADC1 |
| Balancer 1 gates (A / B) | 26 / 27 | MCPWM0A / 0B |
| Balancer 2 gates (A / B) | 16 / 17 | MCPWM1A / 1B |
| Balancer 3 gates (A / B) | 25 / 18 | MCPWM2A / 2B |
| Pre-charge FET | 2 | Gate pull-down recommended |
| Main FET | 4 | Gate pull-down recommended |
| Charger input FET | 15 | Gate pull-down recommended |
| Fan | 13 | |
| Buzzer | 5 | |
| RGB LED (WS2812) | 23 | |
| Button 1 (fault reset) | 19 | Active low, internal pull-up |
| Button 2 (next OLED page) | 14 | Active low, internal pull-up |
| OLED SDA / SCL | 21 / 22 | I2C address 0x3C |

> Keep all analog inputs on **ADC1 (GPIO 32–39)**. ADC2 cannot be used while Wi-Fi is active.
> GPIO 2, 5 and 15 are ESP32 strapping pins. Use gate pull-downs on the MOSFET outputs so they stay off during boot.

---

## Protection limits (as set in the firmware)

| Parameter | Value |
|---|---|
| Cell over-voltage | 4.25 V |
| Cell under-voltage | 2.80 V (reset allowed only above 3.00 V) |
| Over-current | adjustable 5–30 A from the dashboard, default 15 A |
| Over-temperature | 55 °C |
| Temperature sensor fault | out-of-range reading or invalid pin |
| Charge stops | any cell ≥ 4.20 V |
| Charge resumes | every cell ≤ 4.10 V |
| Charge temperature cutoff | 45 °C (resumes 5 °C lower) |
| Fan | on at ≥ 40 °C, off below 35 °C |

A fault latches, turns off both output FETs and the balancers, and blocks charging (except for under-voltage, so a deeply discharged pack can recover). The latch clears from **Button 1** or the web **OUTPUT** button, but only if the fault condition has actually gone away.

---

## Balancing

Each stage runs only when the voltage difference it acts on exceeds a threshold, with hysteresis:

- Start: **20 mV**
- Stop: **8 mV**

Stage 3 (upper half ↔ lower half) only runs while stages 1 and 2 are idle. The gates are driven by the ESP32 MCPWM peripheral at 25 kHz, 50 % duty, with 300 ns of hardware dead time. Dead time is disabled while a stage is off, so both gates sit at the off level.

---

## Firmware

### Requirements

- Arduino IDE or PlatformIO with the **ESP32 Arduino core**
- Libraries:
  - `Adafruit GFX Library`
  - `Adafruit SSD1306`
  - `Adafruit NeoPixel`
- `WiFi`, `WebServer`, `Preferences` and `Wire` come with the ESP32 core
- Uses the legacy `driver/mcpwm.h` API. On core 3.x it may print a deprecation note, but it still works.

### Build and flash

1. Put `BMS_4S.ino` and `web.h` in the same folder (the folder name must match the `.ino` file).
2. Select your ESP32 dev board and the correct COM port.
3. Make sure `SIMULATION` is `false` for real hardware (`true` runs with fake cell data).
4. Upload, then open the Serial Monitor at **115200 baud** to see the boot log and a one-line status every second.

### Calibration

- **Cell voltages:** compare each cell against a multimeter and adjust `cellCal[]` (and `cellOffset[]` if needed).
- **Current zero:** measured automatically at boot with the output FETs off. Keep the load disconnected while powering up.
- **Current polarity:** set `CURRENT_SIGN` to `-1.0` if charge and discharge show the wrong way round.
- **Temperature:** trim with `LM35_OFFSET_C`.
- **Dead time:** `DEAD_TIME_NS` assumes a 100 ns timer resolution. **Verify it on an oscilloscope** before connecting the balancer power stage.

---

## Web dashboard

1. Power the BMS and connect your phone or laptop to the hotspot:
   - SSID: `BMS-4S`
   - Password: `bms12345`
2. Open **http://192.168.4.1**

The dashboard shows pack voltage, current, power, capacity (mAh), the four cell voltages, balancer activity, temperature, output and charger state, and a live graph (voltage / current / power over seconds, minutes or hours).

Controls: **CHARGER** on/off, **BALANCER** on/off, **OUTPUT** on/off (also resets a latched fault), and a **current limit** slider (5–30 A).

> Change the default hotspot name and password in the firmware before real use.

### HTTP endpoints

| Endpoint | Purpose |
|---|---|
| `/` | Dashboard page |
| `/api/data` | JSON telemetry and history buffers |
| `/api/toggleBal` | Toggle the balancer |
| `/api/toggleCharger` | Toggle the charger |
| `/api/toggleOut` | Toggle the output, or reset a latched fault |
| `/api/setLimit?value=N` | Set the over-current limit (5–30 A) |

---

## OLED pages

Pages rotate every 3 s. Button 2 steps to the next page and pauses rotation for 15 s. A latched fault always shows the fault screen.

1. **Overview:** cell voltages, pack voltage, temperature, current, power, limit, mAh, output state, balancer state
2. **Status:** output, switch states, per-stage balancer state, cell spread (mV), charger state, fan
3. **Hotspot:** SSID, password, IP, connected clients, ACS712 zero voltage, uptime

---

## Repository layout

```
.
├── BMS_4S/
│   ├── BMS_4S.ino        # firmware
│   └── web.h             # dashboard page (HTML/JS in a PROGMEM string)
├── hardware/
│   └── kicad/            # schematic and PCB
├── docs/
│   └── BMS_Minor_Project_Report.pdf
├── images/               # schematic, PCB, prototype and dashboard screenshots
└── README.md
```

---

## Project status

- Schematic and PCB designed in KiCad
- Prototype assembled on perfboard
- Firmware complete (sensing, protection, balancing, pre-charge, charger control, dashboard)
- Bench characterisation in progress

## Future work

- State-of-charge estimation (coulomb counting plus open-circuit voltage correction)
- State-of-health from internal-resistance trends
- Closed-loop control of balancing current
- Thermal derating of charge and discharge current
- Multiple temperature sensors across the pack
- Data logging and a CAN or serial interface
- Integrated analog front end for comparison

---

## References

- Pinto et al. (2025). Development of Modular BMS Topology with Active Cell Balancing. *Batteries, 11*(11), 421.
- Cao, J., Schofield, N., & Emadi, A. (2008). Battery balancing methods: A comprehensive review. *IEEE VPPC.*
- Xing, Y., Ma, E. W. M., Tsui, K. L., & Pecht, M. (2011). Battery management systems in electric and hybrid vehicles. *Energies, 4*(11), 1840–1857.
- Erickson, R. W., & Maksimović, D. (2020). *Fundamentals of power electronics* (3rd ed.). Springer.
- Datasheets: ESP32, LM324, LM35, ACS712

The full list is in the project report.

---

## Authors

- **Mayank**
- **Sumit**

Supervised by **Dr. Subhash Nimanpure**, Assistant Professor, USAR, GGSIPU East Delhi Campus.
