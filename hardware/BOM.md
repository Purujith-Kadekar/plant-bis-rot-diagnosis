# Bill of materials (breadboard build, 3× OPA2365)

| Part | Qty | Used for |
|------|-----|----------|
| STM32 Nucleo-F446RE | 1 | Controller (DAC, dual ADC, DMA, USB VCP) |
| 1.8" ST7735 TFT, 160×128, SPI | 1 | Display |
| OPA2365 dual op-amp on SOP8→DIP8 adapter | 3 | U1, U2, U3 |
| 10 Ω | 2 | +3V3A filter, Vmid output isolation |
| 10 kΩ | 8 | 2 Vmid divider, 2 Sallen-Key, **4 matched** for U3 (RA–RD) |
| 1 kΩ | 2 | U3 input protection |
| 100 kΩ | 2 | Current limiter (E1), TIA feedback |
| 1 MΩ | 3 | E1 DC bleed, 2× U3 input bias |
| 220 Ω | 2 | ADC input filters |
| 2.2 kΩ, 4.7 kΩ | 2 + 1 | 4-wire test fixture / calibration standard |
| 22 µF electrolytic | 1 | +3V3A bulk |
| 10 µF electrolytic | 1 | Vmid divider filter |
| 1 µF ceramic / film | 2 | Vmid rail, E1 DC-blocking |
| 100 nF (104) | 3 | One per chip supply pin |
| 130 pF (131), 82 pF (82) | 1 + 1 | Sallen-Key filter |
| 10 pF (or 2× 20 pF in series) | 1 | TIA feedback compensation (**required**) |
| 2.2 nF (222) | 2 | ADC input filters |
| Stainless acupuncture needles Ø0.20–0.25 mm, linear holder, 5 mm pitch | 4 | E1–E4 electrodes |
| Breadboard, jumper wires, USB cable | – | – |

Use C0G/NP0 for the small capacitors where possible, and measure a strip of 10 kΩ resistors to pick the 4 closest-matched for U3.
