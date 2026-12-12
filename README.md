# Plant BIS – Four-Electrode Bio-Impedance Spectroscope for Plant Rot Diagnosis

> **Working title: rename as needed.** A low-cost, USB-powered, handheld four-electrode (tetrapolar) bio-impedance spectroscope built on an STM32 Nucleo-F446RE, for non-destructive screening of plant tissue rot (demo: banana peel freshness).

![status](https://img.shields.io/badge/status-MVP-yellow) ![board](https://img.shields.io/badge/board-NUCLEO--F446RE-blue) ![framework](https://img.shields.io/badge/framework-Arduino%20%2F%20STM32duino-teal) ![license](https://img.shields.io/badge/license-MIT-green)

Community Project (1BCP308), Dept. of Electronics & Telecommunication Engineering, Dayananda Sagar College of Engineering, Bengaluru (VTU), 2026-27.

---

## Contents

1. [Overview](#overview)
2. [Media](#media)
3. [Key specs](#key-specs)
4. [System block diagram](#system-block-diagram)
5. [Pinout](#pinout)
6. [Circuit connections](#circuit-connections)
7. [Firmware](#firmware)
8. [Calibration and bring-up checks](#calibration-and-bring-up-checks)
9. [Classification](#classification)
10. [Repository layout](#repository-layout)
11. [Docs and papers](#docs-and-papers)
12. [Known differences between the synopsis and the built hardware](#known-differences-between-the-synopsis-and-the-built-hardware)
13. [Safety](#safety)
14. [Team and acknowledgements](#team-and-acknowledgements)
15. [License](#license)

---

## Overview

Rot caused by fungal and bacterial pathogens starts inside plant tissue, with cell-membrane breakdown, long before wilting or discolouration is visible. Single-frequency resistance meters cannot separate rot from simple dehydration. This project measures complex impedance (|Z| and phase) at **15 frequencies from 1 kHz to 100 kHz** using four needles:

* The **outer pair (E1, E4)** injects a DC-free AC current of at most 10 µA.
* The **inner pair (E2, E3)** senses voltage through high-impedance CMOS op-amps, so needle-contact impedance does not corrupt the result.

The STM32 generates a sine sweep with its DAC, samples voltage and current simultaneously with two ADCs, extracts complex impedance with a software lock-in (single-bin DFT), and applies a stored ratiometric calibration. Results appear on a 1.8" TFT and stream over USB serial.

## Media

> Add your files to `docs/media/images/` and `docs/media/videos/`, then update the names below.

### Images

| | |
|---|---|
| ![Prototype](docs/media/images/prototype.jpg) <br> *Breadboard prototype* | ![TFT result screen](docs/media/images/tft-result.jpg) <br> *TFT result screen* |
| ![Needle holder](docs/media/images/needles.jpg) <br> *Four-needle holder* | ![Scan graph](docs/media/images/scan-graph.png) <br> *Impedance spectrum* |

### Videos

* [Demo video: banana peel scan](docs/media/videos/demo.mp4)
* [Build walkthrough](docs/media/videos/build.mp4)
* YouTube: `https://youtu.be/XXXXXXXX` *(replace)*

## Key specs

| Item | Value |
|---|---|
| Controller | STM32 Nucleo-F446RE (Cortex-M4F, 12-bit DAC, 2× 12-bit ADC, DMA) |
| Electrode topology | 4-electrode (tetrapolar), Ø0.20–0.25 mm stainless needles, 5 mm pitch |
| Frequency range | 15 points, 1 kHz to 100 kHz (table below) |
| Excitation | DC-free, ≤ 10 µA peak (1 µF block + 100 kΩ limit) |
| Sampling | DAC 1 MS/s (TIM6), ADC1+ADC2 dual simultaneous 500 kS/s (TIM2); coherent sampling, 100 ms capture |
| Analog front end | 3× OPA2365 (rail-to-rail CMOS), single supply, Vmid = 1.65 V |
| Display | 1.8" ST7735 TFT, 160×128, SPI |
| Power | 5 V USB |
| Serial | 115200 baud, ST-LINK Virtual COM Port |
| Calibration | Complex ratiometric, 4.7 kΩ 4-wire standard, stored in flash sector 7 (`0x08060000`) |

### Frequency plan

| # | f (Hz) | DAC samples/period | ADC samples/period |
|---|---|---|---|
| 1 | 1000 | 1000 | 500 |
| 2 | 1250 | 800 | 400 |
| 3 | 2000 | 500 | 250 |
| 4 | 2500 | 400 | 200 |
| 5 | 4000 | 250 | 125 |
| 6 | 5000 | 200 | 100 |
| 7 | 6250 | 160 | 80 |
| 8 | 10000 | 100 | 50 |
| 9 | 12500 | 80 | 40 |
| 10 | 20000 | 50 | 25 |
| 11 | 25000 | 40 | 20 |
| 12 | 31250 | 32 | 16 |
| 13 | 50000 | 20 | 10 |
| 14 | 62500 | 16 | 8 |
| 15 | 100000 | 10 | 5 |

## System block diagram

```mermaid
flowchart LR
    MCU["STM32 Nucleo-F446RE"]
    DAC["DAC1 (PA4)\n1 MS/s sine"]
    SK["U2A Sallen-Key LPF\nunity gain"]
    INJ["1 uF block + 100 kOhm\ncurrent limit"]
    E1(("E1"))
    E2(("E2"))
    E3(("E3"))
    E4(("E4"))
    TIA["U2B TIA\n100 kOhm || 10 pF"]
    DIFF["U3 differential amp\ngain 2"]
    ADC2["ADC2 (PA1)\ncurrent"]
    ADC1["ADC1 (PA0)\nvoltage"]
    TFT["ST7735 TFT\n(SPI)"]
    USB["USB serial\n115200"]

    MCU --> DAC --> SK --> INJ --> E1
    E1 -. tissue .- E2
    E2 -. tissue .- E3
    E3 -. tissue .- E4
    E4 --> TIA --> ADC2 --> MCU
    E2 --> DIFF
    E3 --> DIFF
    DIFF --> ADC1 --> MCU
    MCU --> TFT
    MCU --> USB
```

---

## Pinout

### Nucleo-F446RE connections

| Nucleo pin | MCU pin | Function | Connects to |
|---|---|---|---|
| **A2** | PA4 | DAC1 out (sine drive) | 10 kΩ → Sallen-Key input (row M) |
| **A1** | PA1 | ADC2 in (**current**) | 220 Ω from U2 pin 7; 2.2 nF to GND |
| **A0** | PA0 | ADC1 in (**voltage**) | 220 Ω from U3 pin 7; 2.2 nF to GND |
| **3V3** | – | Supply | 10 Ω → +3V3A rail; TFT VCC |
| **GND** | – | Ground | GND rails, TFT GND |
| **D10** | PB6 | TFT CS | TFT CS |
| **D9** | PC7 | TFT DC / A0 | TFT DC |
| **D8** | PA9 | TFT RESET | TFT RESET |
| **D11** | PA7 | SPI MOSI | TFT SDA |
| **D13** | PA5 | SPI SCK | TFT SCK |
| – | PC13 | **B1** blue user button | On-board |
| – | – | Black button | On-board, **RESET** (not readable by firmware) |
| USB | – | ST-LINK VCP | Power, programming, serial |

> Route the PA4 wire away from the PA0 and PA1 wires. Keep analog wires short.

### 1.8" ST7735 TFT

| TFT pin | Nucleo |
|---|---|
| VCC | 3V3 |
| GND | GND |
| CS | D10 |
| RESET | D8 |
| DC / A0 | D9 |
| SDA (MOSI) | D11 |
| SCK | D13 |
| LED / Backlight | 3V3 |

If colours look wrong, see the `INVOFF` and `MADCTL` comments in `tftInit()`.

### OPA2365 dual op-amp (same pin map for U1, U2, U3)

| Pin | Function |
|---|---|
| 1 | OUT A |
| 2 | −IN A |
| 3 | +IN A |
| 4 | V− (GND) |
| 5 | +IN B |
| 6 | −IN B |
| 7 | OUT B |
| 8 | V+ (+3V3A) |

Place each chip across the breadboard centre trench with the pin-1 dot facing left. Bottom row, left to right: pins 1, 2, 3, 4. Top row, right to left: pins 5, 6, 7, 8.

```
            pin8  pin7  pin6  pin5      top row
             V+   OutB  -InB  +InB
        ┌─────┴─────┴─────┴─────┴─────┐
        │  ●                          │  <- pin-1 dot
        └─────┬─────┬─────┬─────┬─────┘
             OutA  -InA  +InA   V-
            pin1  pin2  pin3  pin4      bottom row
```

### Op-amp roles

| Chip | Half | Role |
|---|---|---|
| U1 | A | Vmid (1.65 V) buffer |
| U1 | B | Spare, tied as follower to Vmid |
| U2 | A | Sallen-Key reconstruction filter |
| U2 | B | Transimpedance (current-sense) amplifier |
| U3 | A + B | Differential voltage amplifier (2-op-amp, gain 2) |

---

## Circuit connections

### Breadboard rules

* **Unplug USB while placing wires.**
* Rails: top red = **+3V3A**, top blue = **GND**, bottom red = **Vmid**, bottom blue = **GND**. Join the two blue rails with one jumper.
* One node = one 5-hole row. **Never put both legs of one resistor in the same row.**

### Step 1 – U1: clean power and Vmid (1.65 V)

**Power**

1. Nucleo GND → blue GND rail.
2. Nucleo 3V3 → **10 Ω** → top red rail (+3V3A).
3. **22 µF**: + leg to +3V3A, − leg (stripe) to GND.

**Chip U1**

| Pin | Connect to |
|---|---|
| 8 | +3V3A; 100 nF from pin 8 to GND |
| 4 | GND |
| 3 | 10 kΩ to +3V3A; 10 kΩ to GND; 10 µF (+ on pin 3, − to GND) |
| 2 | jumper to pin 1 |
| 1 | jumper to pin 2; **10 Ω** to the Vmid rail |
| 5 | Vmid rail |
| 6 | jumper to pin 7 |
| 7 | jumper to pin 6 |

4. 1 µF from the Vmid rail to GND.

**Check (USB in):** +3V3A = 3.2–3.3 V, Vmid = 1.60–1.65 V.

### Step 2 – U2: reconstruction filter, current injection, current sensor

**Sallen-Key low-pass (U2A, unity gain)**

| From | To |
|---|---|
| Nucleo PA4 (A2) | 10 kΩ → row **M** |
| Row M | 10 kΩ → U2 pin 3 |
| U2 pin 3 | 82 pF → GND |
| Row M | 130 pF → U2 pin 1 |
| U2 pin 2 | jumper to pin 1 |

**Injection chain**

| From | To |
|---|---|
| U2 pin 1 | 1 µF → **E1 node** row |
| E1 node | 1 MΩ → Vmid |
| E1 node | 100 kΩ → row **E1** (free leg = electrode E1) |

**Current sensor (U2B transimpedance amplifier)**

| Pin | Connect to |
|---|---|
| 8 | +3V3A; 100 nF to GND |
| 4 | GND |
| 5 | Vmid rail |
| 6 | row **E4** (electrode E4); 100 kΩ to pin 7; 10 pF to pin 7 |
| 7 | back to pin 6 via the 100 kΩ ∥ 10 pF; 220 Ω → Nucleo PA1 (A1) |

* 2.2 nF from PA1 to GND.
* The 10 pF across the feedback resistor is **required** (prevents ringing and oscillation when a cable or needle lead loads the input).

**Check (firmware idle, no fixture):** U2 pin 1 ≈ 1.5 V, E1 node ≈ Vmid, U2 pin 7 ≈ Vmid (1.6 V).

### Step 3 – U3: differential voltage amplifier

Pick four matched 10 kΩ resistors (call them RA, RB, RC, RD) by measuring a strip.

| Pin | Connect to |
|---|---|
| 8 | +3V3A; 100 nF to GND |
| 4 | GND |
| 3 (+IN A) | 1 kΩ → row **E2**; **1 MΩ to Vmid** |
| 5 (+IN B) | 1 kΩ → row **E3**; **1 MΩ to Vmid** |
| 2 (−IN A) | **RA** to pin 1; **RB to Vmid** |
| 1 (OUT A) | RA to pin 2; **RC to pin 6** |
| 6 (−IN B) | RC from pin 1; RD to pin 7 |
| 7 (OUT B) | RD to pin 6; 220 Ω → Nucleo PA0 (A0) |

* 2.2 nF from PA0 to GND.
* Result: `Vout = Vmid + 2·(V(E3) − V(E2))`. Gain 2, sign inverted; calibration removes the sign.
* The 1 MΩ bias resistors keep E2/E3 from floating (and the output from drifting to a rail) when nothing is connected.

**Check (firmware idle):** U3 pin 1 and pin 7 ≈ Vmid. PA0 and PA1 ≈ 1.6 V (about 1860–2050 ADC counts).

> **Important correction:** earlier versions put RB between pin 1 and Vmid and RC between pin 2 and pin 6, which gives `2·V(E3) − V(E2)` and is not a differential amplifier. Use RB: **pin 2 → Vmid** and RC: **pin 1 → pin 6** as above.

### Step 4 – Four-needle test fixture (calibration standard)

```
E1 row ──2.2 kΩ── E2 row ──4.7 kΩ── E3 row ──2.2 kΩ── E4 row
```

| Row | What goes in it |
|---|---|
| E1 | free leg of the 100 kΩ, first 2.2 kΩ leg |
| E2 | other leg of first 2.2 kΩ, first leg of 4.7 kΩ, and the 1 kΩ from U3 pin 3 |
| E3 | other leg of 4.7 kΩ, first leg of second 2.2 kΩ, and the 1 kΩ from U3 pin 5 |
| E4 | other leg of second 2.2 kΩ, and the wire to U2 pin 6 |

**Power-off check:** E1–E2 ≈ 2.2 kΩ, E2–E3 ≈ 4.7 kΩ, E3–E4 ≈ 2.2 kΩ, E1–E4 ≈ 9.1 kΩ. Any reading near 0 Ω means a resistor is bypassed.

For plants, replace the fixture with the four needles in the same four rows, in order **E1, E2, E3, E4**.

### Complete signal path

```
PA4 ─10k─ M ─10k─ U2A(+) ┐                       
          │              ├ U2A out ─1µF─ node ─100k─ E1 ═tissue═ E2 ═ E3 ═ E4 ─ U2B(−) ─┬─ U2B out ─220Ω─ PA1
          130pF─U2A out    82pF─GND         └1MΩ→Vmid                                  └ 100k ∥ 10 pF feedback
                                                                                         
E2 ─1k─ U3A(+) ─1MΩ→Vmid        U3 differential amp (gain 2) ─ U3B out ─220Ω─ PA0
E3 ─1k─ U3B(+) ─1MΩ→Vmid        (2.2 nF to GND on both PA0 and PA1)
```

### Troubleshooting

| Symptom | Look at |
|---|---|
| Vmid wrong | Both 10 kΩ at U1 pin 3; U1 pin 1 ↔ pin 2 jumper |
| U2 pin 7 far from Vmid | U2 pin 5 on Vmid; 100 kΩ and 10 pF between pins 6 and 7 |
| U3 pin 7 far from Vmid | RB on pin 2 (not pin 1), RC from pin 1 to pin 6, both 1 MΩ to Vmid |
| 0 V across the 4.7 kΩ in the fixture | A resistor bypassed (both legs in one row) |
| Currents fine but V flat | 1 kΩ at U3 pin 3 and pin 5 reaching the E2 and E3 rows |

The complete step-by-step build guide is in [`docs/Plant_BIS_Rebuild_Guide.md`](docs/Plant_BIS_Rebuild_Guide.md). The bill of materials is in [`hardware/BOM.md`](hardware/BOM.md).

---

## Firmware

**File:** [`firmware/Plant_BIS_F446RE/Plant_BIS_F446RE.ino`](firmware/Plant_BIS_F446RE/Plant_BIS_F446RE.ino) (v3.3)

### Build and upload

1. Install the **STM32duino** core (STMicroelectronics STM32 boards) in the Arduino IDE.
2. Board: **Nucleo-64**, board part number **NUCLEO-F446RE**. Upload method: ST-LINK.
3. Open the `.ino` (the folder name must match the sketch name), compile, upload.
4. Open the serial monitor at **115200 baud** and send `H` for help.

### How it works

* **Drive:** TIM6 clocks DAC1 (PA4) through DMA at 1 MS/s; the sine is centred at DAC code 1870 and auto-reduced if the ADC clips.
* **Capture:** TIM2 triggers ADC1 (voltage) and ADC2 (current) in dual simultaneous mode at 500 kS/s. 100 ms (50 000 samples) per frequency, an integer number of periods, after a settling delay.
* **DSP:** coherent single-bin DFT (software lock-in) on both channels, then `Z = (V/I) / H(f)` with the stored complex calibration `H(f)`.
* **Quality flags:** clip, ADC overrun, noisy, open circuit, timing, timeout.
* **Display:** the TFT uses a RAM framebuffer pushed over SPI between sweeps, so SPI activity never couples into a capture.
* **Calibration storage:** flash sector 7. If no valid calibration exists, a built-in default (from a 4.7 kΩ run) is used so scanning works immediately.

### Controls

| Input | Menu screen | Plant screen |
|---|---|---|
| **B1 (blue), short press** | Next plant | **Scan** |
| **B1 (blue), hold 2 s** | Select | **Calibrate** |
| No input for 5 s | Auto-select | – |
| Power-up with B1 held | Calibrate | – |

The black Nucleo button is **RESET**.

### Serial commands (115200 baud)

| Cmd | Action |
|---|---|
| `S` | Scan (CSV-style spectrum output) |
| `C` | Calibrate (use the 4.7 kΩ fixture) |
| `P` | Plant menu |
| `W` | Print TFT wiring |
| `D` | Diagnostics |
| `T` | Self-test (DAC, current and voltage channels) |
| `M` | Live monitor |
| `O` | Old-style test (raw min/max) |
| `R` | Register dump |
| `K` | DC bias test |
| `X` | Erase stored calibration |
| `H` | Help |

### Key configuration constants

| Constant | Value | Meaning |
|---|---|---|
| `DAC_CENTER` | 1870 | Sine centre code |
| `DAC_FULLSCALE` | 1240 | Counts at drive amplitude 1.0 |
| `DRIVE_AMP_START` | 0.85 | Starting drive, auto-reduced on clip |
| `CAPTURE_SAMPLES` | 50000 | 100 ms per frequency |
| `R_CAL_OHMS` | 4700 | Calibration standard |
| `Z_SHORT_OHM` / `Z_OPEN_OHM` | 100 / 200000 | Plausibility limits |
| `TFT_SPI_HZ` | 8 MHz | Lower to 2 MHz for long wires |

---

## Calibration and bring-up checks

1. Build the fixture (Step 4) and run the power-off resistance check.
2. Upload the firmware and run these checks:

| Command | Expected with the 2.2k–4.7k–2.2k fixture |
|---|---|
| `T` | DAC pin amp ≈ 1050 counts; I amp ≈ 800–1000; V amp ≈ 90 |
| `M` | I p-p ≈ 1800–2000, I freq ≈ 1000 Hz, V p-p ≈ 180 |
| `C` | Calibration passes with flags 0 |
| `S` | All 15 lines read ≈ 4700 Ω, phase ≈ 0° |

3. **Differential-amp test:** swap the E3–E4 2.2 kΩ for 4.7 kΩ and scan. It should still read about 4700 Ω. A reading near 0 Ω means U3 is wired wrong.
4. **Optional RC phantom:** 4.7 kΩ ∥ 3.3 nF C0G should give φ = −45° near 10.3 kHz and |Z| = 4.7 kΩ/√2 there.
5. Calibrate on the fixture, then connect the needles (E1→E4 in order) to the sample.

## Classification

### Banana peel mode (current MVP)

Primary metric is |Z| at 1 kHz. Thresholds in firmware v3.3:

| |Z(1 kHz)| | State |
|---|---|
| ≥ 1200 Ω | MORE FRESH / INTACT |
| 900 – 1200 Ω | FRESH / EARLY DRIFT |
| 750 – 900 Ω | SLIGHTLY ROTTED / BREAKDOWN |
| ≤ 750 Ω | COMPLETELY ROTTED |
| outside 100 Ω – 200 kΩ, or open/timeout flag | CONTACT / MEASUREMENT ISSUE |

The thresholds are `BANANA_FRESH_Z1K`, `BANANA_MID_Z1K`, `BANANA_ROTTED_Z1K` and should be re-tuned on your own samples. More plants can be added by extending `PLANT_NAME[]` / `PLANT_COUNT`.

### Health Index (general tissue)

* Dispersion ratio **Zr = |Z(1 kHz)| / |Z(100 kHz)|** (healthy > 1, damaged ≈ 1)
* **Peak negative phase** φpeak and its frequency fc
* **HI (0–100)** = 100·(w1·Zn + w2·φn), with Zr and |φpeak| normalised and clipped to 0–1

| Status | HI |
|---|---|
| HEALTHY | ≥ 70 |
| CHECK | 40 – 69 |
| DAMAGED | < 40 |
| BAD CONTACT | not computed |

The HI limits (`HI_ZR_LO`, `HI_ZR_FULL`, `HI_PH_FULL`) are placeholders until tuned on known fresh and rotten samples.

---

## Repository layout

```
.
├── README.md
├── LICENSE
├── .gitignore
├── firmware/
│   └── Plant_BIS_F446RE/
│       └── Plant_BIS_F446RE.ino      # v3.3 firmware
├── hardware/
│   └── BOM.md                        # parts list
└── docs/
    ├── Plant_BIS_Rebuild_Guide.md    # full step-by-step build guide
    ├── BIS_Plant_Rot_Diagnosis_Synopsis.docx
    ├── papers/                       # put the research-paper PDFs here
    │   └── README.md
    └── media/
        ├── images/                   # put images here
        └── videos/                   # put videos here
```

## Docs and papers

* [Rebuild guide](docs/Plant_BIS_Rebuild_Guide.md)
* [Project synopsis (VTU)](docs/BIS_Plant_Rot_Diagnosis_Synopsis.docx): abstract, objectives, literature survey, methodology, Cole model, references
* [Research papers](docs/papers/README.md)

## Known differences between the synopsis and the built hardware

The synopsis was written before the build. Where they differ, **this README, the rebuild guide and the firmware describe the built system.**

| Item | Synopsis | Built hardware / firmware |
|---|---|---|
| Display | ILI9341 2.4"/2.8", 240×320 | ST7735 1.8", 160×128 |
| Buttons | PC13 (Measure) + PA10 (Mode) | Only PC13 (B1) is used; black button is RESET |
| +3V3A filter | Ferrite bead + 22 µF | 10 Ω + 22 µF |
| Sallen-Key caps | 150 pF / 75 pF | 130 pF / 82 pF |
| TIA feedback cap | 2.2 pF | 10 pF (required for stability) |
| U3 bias | Not shown | 1 MΩ from pin 3 and pin 5 to Vmid |
| Classifier | HEALTHY / CHECK / DAMAGED via HI | Banana-peel states on |Z(1 kHz)|, plus HI |

## Safety

* Excitation is hardware-limited to ≤ 10 µA peak with no DC component.
* Power from USB only. Do not use the instrument on people or animals; it is a research and educational prototype.

## Team and acknowledgements

* Purujith Kadekar
* Tejas
* Guide: Jayanth C, Assistant Professor, Dept. of E&TE, DSCE Bengaluru

Built with STM32duino, OPA2365 (TI) and the Cole–Cole impedance model.

## License

MIT, see [`LICENSE`](LICENSE).
