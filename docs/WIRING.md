# Hardware Wiring, Power & Safety Guide

Companion to `docs/RESEARCH.md` and `docs/FIRMWARE_PLAN.md` for building an
**ESP-12E/F (ESP8266) + MPU6050 + 4× Coreless Brushed Motor** mini quadcopter.

---

## 1. Pin Assignment (ESP-12E / ESP-12F)

| ESP8266 Pin | Function | Direction | Boot / Electrical Notes |
|---|---|---|---|
| `GPIO4` | MPU6050 `SDA` | I²C Bi-dir | 3.3k–4.7k pull-up to 3.3 V (usually on GY-521 breakout) |
| `GPIO5` | MPU6050 `SCL` | I²C Output | 3.3k–4.7k pull-up to 3.3 V; short twisted pair to IMU |
| `GPIO12` | **Motor 1** (Front-Right, CCW) | PWM Out | 100 Ω gate resistor + **10 kΩ pull-down to GND** |
| `GPIO13` | **Motor 2** (Rear-Right, CW) | PWM Out | 100 Ω gate resistor + **10 kΩ pull-down to GND** |
| `GPIO14` | **Motor 3** (Rear-Left, CCW) | PWM Out | 100 Ω gate resistor + **10 kΩ pull-down to GND** |
| `GPIO15` | **Motor 4** (Front-Left, CW) | PWM Out | **Strapping pin**: MUST have **10 kΩ pull-down to GND** for flash boot |
| `GPIO16` | Status LED | Digital Out | Active-low (series 330 Ω to 3.3 V) |
| `ADC0` (`TOUT`) | 1S LiPo Sense | Analog In | Voltage divider scaling `4.20 V → 1.00 V` max (`ADC=1023`) |
| `GPIO0` | Flash Boot | Strapping | 10 kΩ pull-up to 3.3 V (hold LOW only during UART flash) |
| `GPIO2` | Boot / Spare | Strapping | 10 kΩ pull-up to 3.3 V (must be HIGH at boot) |
| `CH_PD` / `EN` | Chip Enable | Input | 10 kΩ pull-up to 3.3 V |
| `RST` | Reset | Input | 10 kΩ pull-up to 3.3 V + 100 nF to GND |

---

## 2. Coordinate Frame & Motor Layout (Props-In Quad-X)

Mount the **MPU6050** chip face-up as close to the Center of Gravity (CG) as
possible with vibration-damping foam tape, using **Body FLU** orientation:
- **`+X`** points **Forward** (nose)
- **`+Y`** points **Left** (port wing)
- **`+Z`** points **Up** (stationary level reads `[0, 0, +1g]`)

```text
          FRONT (+X)
     M4 (FL, CW)   M1 (FR, CCW)
          \         /
           \  [IMU] /
    (+Y)    \  ^X  /
    LEFT     \ |  /     RIGHT (-Y)
             /    \
            /      \
     M3 (RL, CCW)  M2 (RR, CW)
           REAR (-X)
```

---

## 3. Coreless Motor MOSFET Stage (×4 Channels)

Each brushed motor (e.g. `8520`, `720`, or `716` 1S coreless motor) is driven by
a low-$R_{\text{DS(on)}}$, low-$V_{\text{GS(th)}}$ N-channel MOSFET (**AO3400A**
or **SI2302DS**, SOT-23):

```text
  VBAT (1S LiPo 3.3V..4.2V)
    +---------+----------+
    |         |          |
  ( M )    [SS14]     [100nF]   <-- Schottky flyback diode (cathode to VBAT)
    |      Schottky   ceramic       + 100 nF ceramic right across motor pads
    +---------+----------+
              | (Drain)
   GPIOx ---[100R]---+---> Gate  [AO3400A / SI2302]
                     |            | (Source)
                   [10k]          |
                     |            |
                    GND ---------+  (Star-routed directly to LiPo '-' pad)
```

---

## 4. Power Rail & 1S ADC Divider

1. **3.3 V LDO**: Use a low-dropout (<150 mV @ 300 mA) CMOS LDO such as
   **AP2112K-3.3**, **ME6211C33**, or **XC6206P332MR** (**avoid AMS1117-3.3**:
   its ~1.1 V dropout browns out immediately on a 1S LiPo!).
2. **Bulk Decoupling**: Place **470 µF – 1000 µF low-ESR capacitor** across
   `VBAT` and `GND` at the battery connector, plus `10 µF + 100 nF` ceramic
   directly at the ESP-12E `VCC`/`GND` pins.
3. **ADC Voltage Divider**:
   - Bare ESP-12E/F `TOUT` (`A0`) input range is `0.0 V – 1.0 V`:
     use **`R_top = 330 kΩ`** (`VBAT` → `A0`) and **`R_bot = 100 kΩ`** (`A0` → `GND`),
     giving `1.00 V` at `4.30 V` (`adc_scale_mv = 4300`).
   - NodeMCU / Wemos D1 Mini boards already include an onboard `220 kΩ / 100 kΩ`
     divider (`0 – 3.2 V`); add **`100 kΩ`** in series with `VBAT` to scale up to
     `4.20 V` (`adc_scale_mv = 4200`, firmware default).

---

## 5. Pre-Flight Bench & Safety Checklist

1. **Props OFF** for all initial flashing, calibration, and direction tests.
2. Verify all 4 motors stay completely **OFF** during power-up, reset, and IMU
   calibration (`LED_PAT_BOOT_CAL` double-blink).
3. Enable `MPFC_FLAG_BENCH_CAP` (15% duty limit) and tilt the frame by hand:
   - Tilt **Right** (`+roll`) → **M1 (FR) & M2 (RR)** speed up.
   - Tilt **Nose Down** (`+pitch`) → **M1 (FR) & M4 (FL)** speed up.
   - Rotate **CCW** (`+yaw`) → **M1 (FR) & M3 (RL)** speed up.
4. Verify the **Failsafe Ladder**: arm at hover throttle with props off, power
   off the ground transmitter, and confirm:
   - Within `200 ms`: LED switches to rapid 10 Hz failsafe blink (`ST_FAILSAFE`),
     attitude self-levels, throttle caps/holds for `500 ms`, then ramps smoothly
     down and cuts all 4 motors to `0` at `1500 ms`.
5. Power the transmitter back ON with ARM switch still ON: confirm the drone
   remains **DISARMED** (`ARM_SWITCH_LATCHED`) until ARM is cycled OFF → ON.
