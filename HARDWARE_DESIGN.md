# SentinelDrone — Hardware Layout, Circuit Diagram & BOM

> **Note:** This is a **reference hardware design** matching the capabilities of your [SentinelDrone 2D Simulator](file:///e:/drone%20project/index.html) (`Unit #SD-01`). Because no physical parts were locked in earlier, you can swap components freely as long as voltage levels (`3.3 V` logic) and protocols match.

---

## 1. Required Hardware (Bill of Materials)

| Category | Recommended Component | Qty | Purpose in SentinelDrone |
| --- | --- | --- | --- |
| **Flight Controller (MCU)** | ESP32-S3 DevKitC-1 (dual-core 240 MHz, Wi-Fi/BLE) | 1 | Custom PID loop, sensor fusion, state machine, local Wi-Fi IoT API |
| **IMU (Gyro + Accel)** | MPU6050 (GY-521, I²C) *(upgrade: ICM-42688-P)* | 1 | Pitch, roll, yaw-rate attitude stabilization |
| **Optical Flow Sensor** | PMW3901 (SPI) | 1 | GPS-denied X/Y velocity & drift hold |
| **Downward Rangefinder** | VL53L1X Time-of-Flight (I²C, up to 4 m) | 1 | Altitude hold & soft landing on charging dock |
| **2D LiDAR (360°)** | RPLIDAR C1 or A1M8 (UART, 5 V) | 1 | Wall/pillar clearance rays & obstacle avoidance |
| **Camera Module** | ESP32-CAM (OV2640, UART alert link) | 1 | Intruder motion detection & live Wi-Fi snapshot |
| **Frame + Prop Guards** | 3"–4" Indoor Cinewhoop X-Frame (with full duct guards) | 1 | Safe indoor campus flight & collision protection |
| **Motors** | 1404 / 1507 3000–3800 KV Brushless (2× CW, 2× CCW) | 4 | Lift & thrust (match prop size to frame) |
| **ESC** | 4-in-1 20A–35A Brushless ESC (PWM/DShot capable) | 1 | Drives all 4 brushless motors from 3S LiPo |
| **Battery Pack** | 3S LiPo `11.1 V` (`12.6 V` max), 1500–2200 mAh, XT30 **with 3S BMS** | 1 | Main flight power + safe onboard charging protection |
| **Voltage Regulator (BEC)** | 5 V / 3 A Buck Converter (Step-Down) | 1 | Powers ESP32-S3, LiDAR, sensors, ESP32-CAM, buzzer |
| **Battery Divider** | `100 kΩ` + `22 kΩ` (1% metal film resistors) | 1 pair | Scales `12.6 V` down to `2.27 V` for ESP32 ADC1 |
| **Buzzer Alarm** | 5 V Active Piezo Buzzer + `2N2222` NPN + `1 kΩ` resistor | 1 set | Audible intruder intrusion alarm |
| **Status LED** | 1× RGB / Status LED (or WS2812B) + `330 Ω` resistor | 1 | Mode indicator (Patrol / Manual / RTH / Alert / Charging) |
| **Dock Contacts (Drone)** | 2× Spring-loaded Pogo Pins / Copper Landing Skids | 1 pair | Bottom docking contacts for auto-charging |
| **Reverse Protection** | `1N5822` (3A) or `SS34` Schottky Diode | 1 | Prevents battery short if dock pads touch metal |
| **Charging Dock Station** | `12.6 V` CC/CV 3S LiPo Charger + Copper Pad Plate + Guide Frame | 1 | Corner auto-charging pad matching the simulator |

> **Alternative Proven Flight Stack:** For real indoor flight without hand-tuning a custom ESP32 PID loop, consider a **Pixhawk 6C / Matek H743 (ArduPilot)** or **F405/F722 (INAV/Betaflight)** flight controller paired with the **ESP32-S3** acting strictly as the IoT/LiDAR/docking companion over MAVLink/MSP.

---

## 2. Physical Top-Down Frame Layout Diagram

```mermaid
flowchart TD
    subgraph FRONT["FRONT OF DRONE (Camera Heading +X)"]
        CAM["ESP32-CAM (OV2640)<br/>Forward 76° FOV Gimbal"]
        M4["M4: Front-Left<br/>(CW Prop)"]
        M1["M1: Front-Right<br/>(CCW Prop)"]
    end

    subgraph TOP_DECK["TOP & CENTER STACK (Vibration-Isolated)"]
        LIDAR["360° 2D LiDAR<br/>(RPLIDAR C1 / A1M8)<br/>Unobstructed Top Mount"]
        FC["ESP32-S3 Flight Controller<br/>+ MPU6050 IMU (Center CG)"]
        BUZZ["5V Piezo Buzzer<br/>+ Status LED"]
    end

    subgraph MID_BELLY["MID / LOWER DECK"]
        BEC["5V 3A BEC + Divider<br/>+ 4-in-1 25A ESC"]
        BAT["3S LiPo 11.1V (XT30)<br/>with 3S BMS Board"]
        FLOW["Downward Module:<br/>PMW3901 Optical Flow<br/>+ VL53L1X ToF Rangefinder"]
        PADS["Landing Skids:<br/>+ / - Pogo Contact Pads<br/>+ Schottky Diode"]
    end

    subgraph REAR["REAR OF DRONE"]
        M3["M3: Rear-Left<br/>(CCW Prop)"]
        M2["M2: Rear-Right<br/>(CW Prop)"]
    end

    M4 --- FC
    M1 --- FC
    CAM --- FC
    LIDAR --- FC
    BUZZ --- FC
    FC --- BEC
    BEC --- BAT
    BAT --- PADS
    FLOW --- FC
    FC --- M3
    FC --- M2
```

**Mounting Tips:**
- Keep the **2D LiDAR** raised above props/standoffs so its 360° horizontal plane is unobstructed.
- Mount the **MPU6050** directly at the drone's center of gravity (CG) on soft foam tape to reject motor vibration.
- Mount **PMW3901 + VL53L1X** facing straight down with clear view of the floor (not blocked by battery strap or pogo pins).
- Place **+ / - charging skids** symmetrically underneath with wide clearance (`>= 60 mm`) so slight landing misalignment still mates with the dock plates.

---

## 3. Complete Electrical & Circuit Diagram

```mermaid
flowchart LR
    subgraph DOCK["AUTO-CHARGING DOCK (Corner Base)"]
        PSU["12.6V CC/CV<br/>3S Charger Supply"]
        PLATES["Copper Landing Plates<br/>(+ / - Alignment Guides)"]
        PSU -->|"Regulated 12.6V"| PLATES
    end

    subgraph PWR["POWER & BATTERY SUBSYSTEM"]
        POGO["Pogo Contact Pins<br/>on Landing Skids"]
        DIODE["SS34 / 1N5822<br/>Schottky Diode"]
        BMS["3S BMS<br/>Cell Balance & Protect"]
        LIPO["3S LiPo Battery<br/>11.1V Nom / 12.6V Max"]
        VDIV_BAT["Voltage Divider<br/>100k + 22k (0–2.27V)"]
        VDIV_DOC["Dock Detect Divider<br/>100k + 22k"]
        BEC["5V / 3A Buck BEC"]
    end

    subgraph MCU["ESP32-S3 DEVKITC-1 (3.3V Logic)"]
        ADC1["GPIO1 (ADC1_CH0)"]
        ADC2["GPIO2 (ADC1_CH1)"]
        I2C["GPIO8 SDA / GPIO9 SCL<br/>(I2C 400kHz)"]
        SPI["GPIO10 CS / 11 MOSI<br/>12 SCK / 13 MISO (SPI)"]
        U1["GPIO17 TX / GPIO18 RX<br/>(UART1)"]
        U2["GPIO15 TX / GPIO16 RX<br/>(UART2)"]
        PWM["GPIO4 M1 / GPIO5 M2<br/>GPIO6 M3 / GPIO7 M4"]
        IO["GPIO14 Buzzer / GPIO21 LED"]
    end

    subgraph SENS["SENSORS & CAMERA"]
        IMU["MPU6050 IMU<br/>(Addr 0x68)"]
        TOF["VL53L1X Down ToF<br/>(Addr 0x29)"]
        OF["PMW3901<br/>Optical Flow"]
        LID["RPLIDAR C1 / A1M8<br/>(5V Power, 3.3V UART)"]
        CAM["ESP32-CAM OV2640<br/>(5V Power, 3.3V UART)"]
    end

    subgraph ACT["ACTUATORS & ALARM"]
        ESC["4-in-1 Brushless ESC<br/>(M1 FR, M2 RR, M3 RL, M4 FL)"]
        MOT["4x Brushless Motors"]
        Q1["2N2222 NPN + 1k<br/>Low-Side Driver"]
        BUZ["5V Active Buzzer<br/>+ Status LED"]
    end

    PLATES -.->|"Mechanical Landing Contact"| POGO
    POGO --> DIODE --> BMS --> LIPO
    POGO --> VDIV_DOC --> ADC2

    LIPO -->|"VBAT (XT30)"| ESC
    LIPO -->|"VBAT"| BEC
    LIPO --> VDIV_BAT --> ADC1

    BEC -->|"5V / GND"| MCU
    BEC -->|"5V"| LID
    BEC -->|"5V"| CAM
    BEC -->|"5V"| BUZ

    I2C --- IMU
    I2C --- TOF
    SPI --- OF
    U1 --- LID
    U2 --- CAM
    PWM --> ESC --> MOT
    IO --> Q1 --> BUZ
```

---

## 4. ESP32-S3 Complete Pinout Table (Zero Conflicts)

All selected pins avoid ESP32-S3 USB (`GPIO19/20`), flash/PSRAM (`GPIO26–37`), and strapping pins (`GPIO0/3/45/46`). ADC1 pins are used so Wi-Fi does not interfere with battery readings.

| ESP32-S3 Pin | Signal Name | Connected To | Voltage / Protocol |
| --- | --- | --- | --- |
| `GPIO1` | `BAT_ADC` | Battery voltage divider (`100 kΩ` / `22 kΩ` midpoint) | `0–2.27 V` Analog (`ADC1_CH0`) |
| `GPIO2` | `DOCK_ADC` | Dock contact voltage divider (`100 kΩ` / `22 kΩ`) | `0–2.27 V` Analog (`ADC1_CH1`) |
| `GPIO4` | `MOTOR1_PWM` | 4-in-1 ESC `S1` (Front-Right, CCW) | `3.3 V` PWM (`400 Hz`, `1000–2000 µs`) |
| `GPIO5` | `MOTOR2_PWM` | 4-in-1 ESC `S2` (Rear-Right, CW) | `3.3 V` PWM (`400 Hz`, `1000–2000 µs`) |
| `GPIO6` | `MOTOR3_PWM` | 4-in-1 ESC `S3` (Rear-Left, CCW) | `3.3 V` PWM (`400 Hz`, `1000–2000 µs`) |
| `GPIO7` | `MOTOR4_PWM` | 4-in-1 ESC `S4` (Front-Left, CW) | `3.3 V` PWM (`400 Hz`, `1000–2000 µs`) |
| `GPIO8` | `I2C_SDA` | `MPU6050 SDA` + `VL53L1X SDA` | `3.3 V` I²C (`400 kHz`, external `4.7 kΩ` pull-up optional) |
| `GPIO9` | `I2C_SCL` | `MPU6050 SCL` + `VL53L1X SCL` | `3.3 V` I²C (`400 kHz`) |
| `GPIO10` | `FLOW_CS` | `PMW3901 CS` | `3.3 V` SPI |
| `GPIO11` | `FLOW_MOSI` | `PMW3901 MOSI` | `3.3 V` SPI |
| `GPIO12` | `FLOW_SCK` | `PMW3901 SCLK` | `3.3 V` SPI |
| `GPIO13` | `FLOW_MISO` | `PMW3901 MISO` | `3.3 V` SPI |
| `GPIO14` | `BUZZER_CTRL` | `1 kΩ` → `2N2222` Base (drives `5 V` Active Buzzer) | `3.3 V` Digital Output |
| `GPIO15` | `CAM_TX` | `ESP32-CAM U0R (RX)` | `3.3 V` UART2 (`115200 baud`) |
| `GPIO16` | `CAM_RX` | `ESP32-CAM U0T (TX)` | `3.3 V` UART2 (`115200 baud`) |
| `GPIO17` | `LIDAR_TX` | `RPLIDAR RX` | `3.3 V` UART1 (`115200` or `460800 baud` for C1) |
| `GPIO18` | `LIDAR_RX` | `RPLIDAR TX` | `3.3 V` UART1 |
| `GPIO21` | `STATUS_LED` | Status LED via `330 Ω` (or WS2812B DIN) | `3.3 V` Digital Output |
| `5V` / `GND` | Common Power | From `5 V / 3 A BEC` (Common ground with ESC & LiPo `-`) | `5.0 V` Regulated |

### Voltage Divider Math (`3S LiPo`)
- Formula: `V_adc = V_bat × R2 / (R1 + R2)` with `R1 = 100 kΩ`, `R2 = 22 kΩ`
- Full `12.6 V` → `2.27 V` (safe below ESP32 `3.3 V` ADC limit)
- Nominal `11.1 V` → `2.00 V`
- **20% RTH Threshold** (`~10.5 V` under light load, or `11.1 V` resting) → `1.89 V`

---

## 5. Flight Controller Firmware

The starter firmware is located at [sentinel_fc.ino](file:///e:/drone%20project/firmware/sentinel_fc/sentinel_fc.ino).

### Flashing Requirements (Arduino IDE)
1. Install **esp32** board package by Espressif (`v3.x` supported; code handles LEDC pin attach).
2. Select Board: **ESP32S3 Dev Module** (`USB CDC On Boot: Enabled` for serial debug).
3. Wire all `3.3 V` sensors and **remove all propellers** before powering on!
4. After flashing, connect phone/laptop to Wi-Fi AP:
   - **SSID:** `SentinelDrone-SD01`
   - **Password:** `sentinel1234`
   - **Endpoints:**
     - `http://192.168.4.1/status` — live JSON telemetry (`state`, `bat_v`, `bat_pct`, `roll`, `pitch`, `alt_m`, `lidar_min_m`, `alert`, `zone`)
     - `http://192.168.4.1/arm?v=1` (or `v=0` to disarm)
     - `http://192.168.4.1/mode?m=auto` (or `m=manual`)
     - `http://192.168.4.1/rth` — triggers autonomous Return to Charge
     - `http://192.168.4.1/manual?roll=0&pitch=0&yaw=0&thr=0.45` — manual control stick values

> **⚠️ Safety Warning (Must Read Before Any Flight):**
> - **Never install propellers during bench testing or PID tuning.**
> - Verify motor spin direction (`M1/M3 CCW`, `M2/M4 CW`) and IMU sign convention (tilting drone right must increase thrust on right motors `M1/M2` to level it back).
> - Never charge a multi-cell LiPo unattended without a **3S BMS + proper CC/CV charger + reverse-polarity diode**; add a smoke stopper on first power-up.
> - Custom ESP32 flight firmware is ideal for learning, bench demos, and architecture validation. For free indoor flight around people, start with **ArduPilot/PX4 or Betaflight** PID loops and tether-test first.
