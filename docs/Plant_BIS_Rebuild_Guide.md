# Plant BIS – Complete Rebuild Guide (3× OPA2365, corrected)

Same circuit idea as your old guide, rebuilt from scratch with every pin listed. **Read the next section first: three things are different from the old guide.**

## What is different from the old guide

1. **U3 (voltage amplifier): two resistors were on the wrong pins.** Old Step 3 put resistor #2 between pin 1 and Vmid, and resistor #3 between pin 2 and pin 6. Traced node by node, that wiring gives `Vout = 2·V(E3) − V(E2)`, which is not a difference amplifier (the E3-side voltage is mixed in). The correct placement is **#2: pin 2 → Vmid** and **#3: pin 1 → pin 6**. That gives `Vout = Vmid + 2·(V(E3) − V(E2))`, with both inputs high-impedance. Step 3 below uses the corrected placement.
2. **10 pF across the TIA feedback resistor is now required**, not optional. Without it the current-sense amplifier can ring or oscillate once a cable or needle lead loads its input. Use one 10 pF capacitor, or two 20 pF capacitors in series.
3. **1 MΩ bias resistors from U3 pin 3 and pin 5 to Vmid are added.** Without them, E2 and E3 float when no needle or fixture is connected, and the amplifier output can drift to a rail.

Everything else (U1, the Sallen-Key filter, the current path, the ADC filters) is checked and unchanged.

## Parts list

|Part|Qty|Used for|
|-|-|-|
|OPA2365 dual op-amp on adapter|3|U1, U2, U3|
|10 Ω|2|3V3A filter, Vmid output|
|10 kΩ|8|2 Vmid divider, 2 Sallen-Key, **4 matched** for U3|
|1 kΩ|2|U3 input protection|
|100 kΩ|2|current limiter, TIA feedback|
|1 MΩ|3|E1 DC bleed, 2 × U3 input bias|
|220 Ω|2|ADC input filters|
|2.2 kΩ, 4.7 kΩ|2 + 1|test fixture|
|22 µF electrolytic|1|3V3A filter|
|10 µF electrolytic|1|Vmid divider|
|1 µF ceramic|2|Vmid rail, E1 coupling|
|100 nF (marking 104)|3|one per chip|
|130 pF (marking 131), 82 pF (marking 82)|1 + 1|Sallen-Key filter|
|10 pF (or 2 × 20 pF in series)|1|TIA feedback|
|2.2 nF (marking 222)|2|ADC input filters|

## OPA2365 pin map (each dual chip)

|Pin|Function|
|-|-|
|1|OUT A|
|2|−IN A|
|3|+IN A|
|4|V− (GND)|
|5|+IN B|
|6|−IN B|
|7|OUT B|
|8|V+ (+3V3A)|

Place each chip across the centre trench with the pin 1 dot facing left. Bottom row left to right: pins 1, 2, 3, 4. Top row right to left: pins 5, 6, 7, 8 (pin 8 is top-left, directly across from pin 1).

## Rules before you start

* **Unplug USB while placing wires.**
* **Rails:** top red = +3V3A, top blue = GND, bottom red = Vmid, bottom blue = GND. Join the two blue rails with one jumper.
* A "row" is one 5-hole strip. Each node below is its own row. **Never put both legs of the same resistor in the same row.**
* Keep wires short. Route the PA4 wire away from the PA0 and PA1 wires.

## Step 1 – U1: clean power and Vmid (1.65 V)

**Power**

1. Nucleo GND → blue GND rail.
2. Nucleo 3V3 → 10 Ω → top red rail (+3V3A).
3. 22 µF: + leg to +3V3A, − leg (stripe) to GND.

**Chip U1**

|Pin|Connect to|
|-|-|
|8|+3V3A; 100 nF from pin 8 to GND|
|4|GND|
|3|10 kΩ to +3V3A; 10 kΩ to GND; 10 µF (+ on pin 3, − to GND)|
|2|jumper to pin 1|
|1|jumper to pin 2; 10 Ω to the Vmid rail|
|5|Vmid rail|
|6|jumper to pin 7|
|7|jumper to pin 6|

4. 1 µF from the Vmid rail to GND.

**Check (USB in):** +3V3A = 3.2 to 3.3 V. Vmid = 1.60 to 1.65 V.

## Step 2 – U2: reconstruction filter, current injection, current sensor

**Sallen-Key low-pass (U2A, unity gain)**

|From|To|
|-|-|
|Nucleo PA4 (A2)|10 kΩ → row **M** (middle node)|
|Row M|10 kΩ → U2 pin 3|
|U2 pin 3|82 pF → GND|
|Row M|130 pF → U2 pin 1|
|U2 pin 2|jumper to pin 1|

**Injection chain**

|From|To|
|-|-|
|U2 pin 1|1 µF → **E1 node** row|
|E1 node|1 MΩ → Vmid|
|E1 node|100 kΩ → row **E1** (the free leg is where electrode E1 attaches)|

**Current sensor (U2B transimpedance amplifier)**

|Pin|Connect to|
|-|-|
|8|+3V3A; 100 nF to GND|
|4|GND|
|5|Vmid rail|
|6|row **E4** (electrode E4 attaches here); 100 kΩ to pin 7;|
|7|the 100 kΩ back to pin 6; 220 Ω → Nucleo PA1 (A1)|

* 2.2 nF from PA1 to GND.

**Check (firmware idle, no fixture):** U2 pin 1 ≈ 1.5 V, E1 node ≈ Vmid, U2 pin 7 ≈ Vmid (1.6 V).

## Step 3 – U3: corrected differential amplifier

Four matched 10 kΩ resistors: measure a strip of them and use the four that read closest. Call them **RA, RB, RC, RD**.

|Pin|Connect to|
|-|-|
|8|+3V3A; 100 nF to GND|
|4|GND|
|3 (+IN A)|1 kΩ → row **E2**; **1 MΩ to Vmid**|
|5 (+IN B)|1 kΩ → row **E3**; **1 MΩ to Vmid**|
|2 (−IN A)|**RA** to pin 1; **RB to Vmid**|
|1 (OUT A)|RA to pin 2; **RC to pin 6**|
|6 (−IN B)|RC from pin 1; RD to pin 7|
|7 (OUT B)|RD to pin 6; 220 Ω → Nucleo PA0 (A0)|

* 2.2 nF from PA0 to GND.
* **Result:** `Vout = Vmid + 2·(V(E3) − V(E2))`. The gain is 2 and the sign is inverted. Calibration removes the sign.

**Check (firmware idle):** U3 pin 1 and pin 7 ≈ Vmid. PA0 and PA1 both ≈ 1.6 V (about 1860 to 2050 ADC counts).

## Step 4 – Test fixture

Build four rows, each its own strip:

**E1 row — 2.2 kΩ — E2 row — 4.7 kΩ — E3 row — 2.2 kΩ — E4 row**

|Row|What goes in it|
|-|-|
|E1|free leg of the 100 kΩ, plus the first 2.2 kΩ leg|
|E2|the other leg of the first 2.2 kΩ, the 4.7 kΩ first leg, and the 1 kΩ from U3 pin 3|
|E3|the 4.7 kΩ other leg, the second 2.2 kΩ first leg, and the 1 kΩ from U3 pin 5|
|E4|the other leg of the second 2.2 kΩ, and the wire to U2 pin 6|

**Power-off resistance check:** E1 row to E2 row ≈ 2.2 kΩ, E2 to E3 ≈ 4.7 kΩ, E3 to E4 ≈ 2.2 kΩ, E1 to E4 ≈ 9.1 kΩ. Any reading near 0 Ω means a resistor is bypassed.

For plants, replace the fixture with the four needles in the same four rows, in the order E1, E2, E3, E4.

## Step 5 – Display (unchanged)

TFT: CS → D10, RESET → D8, DC/A0 → D9, SDA → D11, SCK → D13, VCC → 3V3, GND → GND. Backlight to 3V3.

## Step 6 – Firmware checks (upload the latest sketch)

|Command|Expect with the fixture|
|-|-|
|`T`|DAC pin amp ≈ 1050 counts; I amp ≈ 800 to 1000; V amp ≈ 90|
|`M`|I p-p ≈ 1800 to 2000, I freq ≈ 1000 Hz, V p-p ≈ 180|
|`C`|calibration passes with flags 0|
|`S`|all 15 lines read ≈ 4700 Ω, phase ≈ 0°|

**Differential-amplifier test:** swap the E3–E4 2.2 kΩ for 4.7 kΩ and scan. It should still read about 4700 Ω. A reading near 0 Ω means U3 is wired wrong.

## If a check fails

|Symptom|Look at|
|-|-|
|Vmid wrong|Step 1: both 10 kΩ at pin 3, U1 pin 1 jumper|
|U2 pin 7 far from Vmid|U2 pin 5 on Vmid; 100 kΩ and 10 pF between pins 6 and 7|
|U3 pin 7 far from Vmid|RB on pin 2 (not pin 1), RC from pin 1 to pin 6, both 1 MΩ to Vmid|
|0 V across the 4.7 kΩ in the fixture|a resistor bypassed: both legs in one row|
|Currents fine but V flat|1 kΩ at pin 3 and pin 5 reaching the E2 and E3 rows|



