# Fritzing connector and pin order verification

Status: connector identities and order were cross-checked against the source Fritzing SVG/FZP metadata and the cited pinout documentation where a model-specific source exists. Wire endpoints are generated from the same FZP breadboard connector elements, and the browser test measures every path endpoint against that element's `getBBox()` center through `getScreenCTM()`.

## Physical order checks

| Part | Physical header / terminal order in the selected Fritzing view | Cross-check | Result |
|---|---|---|---|
| ESP32 DOIT V1 30-pin | Side A, top→bottom: EN, VP/GPIO36, VN/GPIO39, GPIO34, GPIO35, GPIO32, GPIO33, GPIO25, GPIO26, GPIO27, GPIO14, GPIO12, GPIO13, GND, VIN. Side B, top→bottom: GPIO23, GPIO22, GPIO1, GPIO3, GPIO21, GPIO19, GPIO18, GPIO5, GPIO17, GPIO16, GPIO4, GPIO2, GPIO15, GND, 3V3. | DOIT 30-pin pinout figure; Fritzing view connector centers sorted by SVG coordinates. | Match. The Fritzing labels `VP`/`VN` are GPIO36/GPIO39. |
| ESP32 DevKitC V4 38-pin | J1, top→bottom: 3V3, EN, IO36, IO39, IO34, IO35, IO32, IO33, IO25, IO26, IO27, IO14, IO12, GND, IO13, IO9, IO10, IO11, 5V/VIN. J3, top→bottom: GND, IO23, IO22, IO1, IO3, IO21, GND, IO19, IO18, IO5, IO17, IO16, IO4, IO0, IO2, IO15, IO8, IO7, IO6. | Espressif DevKitC V4 J1/J3 header tables and pin-layout figure. | Match. Three physical GND positions exist; the generated canvas uses the final FZP GND element (J3 top GND) as the selected shared-ground endpoint. |
| L298N module | Motor screw blocks: M1-01/M1-02 are OUT1/OUT2; M2-01/M2-02 are OUT3/OUT4. Control header FZP labels ENB, IN4, IN3, IN2, IN1, ENA in top→bottom SVG coordinate order; power block labels 5V, GND, 12V in top→bottom order. | Fritzing module image and connector metadata; ST L298 datasheet confirms bridge outputs and control inputs. | Match for this selected module drawing. L298N clone boards can rotate or reorder terminal blocks; check the silk labels on the owned board before wiring. The selected FZP does not expose the regulator's separate `5V-EN` jumper as a connector. |
| HC-SR04 | Header, left→right from the transducer face: VCC, TRIG, ECHO, GND. | SparkFun HC-SR04 module datasheet labels the four pins in that order; FZP SVG connector x-coordinates match. | Match. |
| GY-521 / MPU-6050 | Header, top→bottom: VCC, GND, SCL, SDA, XDA, XCL, AD0, INT. | Fritzing SVG labels and connector y-coordinates; the UMass GY-521 pin guide confirms the four used pins and I2C signal names. | Match for the selected GY-521 breakout illustration. |
| Yellow TT gear motor | Two leads, top→bottom in this generic Fritzing view: pin 1, pin 2. | Fritzing generic gear-motor SVG/FZP. No owned motor model or polarity standard is identified by the wiring contract. | Connector order matches the illustration; motor lead polarity is intentionally unspecified. |
| 18650 holder / pack | Generic holder: `battery +` is the left battery output connector and `battery -` the right; separate `holder +`/`holder -` contacts are distinct FZP connectors. Since v2.2.0 the pack view shows the real 2S1P pack: two cells, one series link. | Fritzing holder SVG/FZP connector labels; custom composition documents the 2S1P (two-cell series) topology. | Connector labels match. The owned holder/pack model is not identified, so the image does not certify its internal bus-bar topology — the Day-1 multimeter check (7.4-8.4 V = series) does. |
| Breadboard distribution | Logical `5V`, `GND`, `3V3` nets are placed on Fritzing bus holes W1, X1, Y1 respectively. | `half_breadboard.fzp` rows/rail connector IDs and matching SVG elements. | The source JSON names logical nets but does not specify physical rows; the three rail anchors are explicit guide choices. |
| Divider resistors | Each resistor uses `connector0pin` as terminal 1 and `connector1pin` as terminal 2. | `resistor.svg` breadboard connector elements; values and row numbers follow the existing divider schedule. | Match to the generic through-hole resistor illustration. |

**v2.1.1 power clarification:** keep both `5V-EN` jumpers ON. Each module's 78M05 regulator is powered from that board's VS input and supplies its own VSS logic (L298N IC pin 9). L298N #2's `+5V` connector is a local regulator output; it remains unwired and must never be paralleled with L298N #1's system 5V output. The regulator-selection jumper itself is not exposed as a connector in the selected FZP, so verify the physical jumper position on both owned boards at the bench.

## Connector map: every connector in the FZP files

`FZP connector id/name` is the library metadata identity. `SVG element` is the exact breadboard-view target used for image placement and endpoint calculation. “Unused” means no external point-to-point endpoint in `wiring.json`; physical internal jumper settings are noted separately.

`wiring.json` contains `signal` and `notes` fields but no physical wire-color field. The canvas uses a consistent signal-category palette; the colors are illustrative and are not a frozen jumper-wire color specification.

### DOIT V1 30-pin

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector0` | 3V3 | `connector0pin` | `esp32:3V3` | wired |
| `connector1` | GND | `connector1pin` | `esp32:GND` (equivalent alternate; not selected) | wired |
| `connector2` | D15 | `connector2pin` | `esp32:GPIO15` | unused |
| `connector3` | D2 | `connector3pin` | `esp32:GPIO2` | unused |
| `connector4` | D4 | `connector4pin` | `esp32:GPIO4` | wired |
| `connector5` | RX2 | `connector5pin` | `esp32:GPIO16` | unused |
| `connector6` | TX2 | `connector6pin` | `esp32:GPIO17` | unused |
| `connector7` | D5 | `connector7pin` | `esp32:GPIO5` | unused |
| `connector8` | D18 | `connector8pin` | `esp32:GPIO18` | wired |
| `connector9` | D19 | `connector9pin` | `esp32:GPIO19` | wired |
| `connector10` | D21 | `connector10pin` | `esp32:GPIO21` | wired |
| `connector11` | RX0 | `connector11pin` | `esp32:GPIO3` | unused |
| `connector12` | TX0 | `connector12pin` | `esp32:GPIO1` | unused |
| `connector13` | D22 | `connector13pin` | `esp32:GPIO22` | wired |
| `connector14` | D23 | `connector14pin` | `esp32:GPIO23` | wired |
| `connector15` | EN | `connector15pin` | `esp32:EN` | unused |
| `connector16` | VP | `connector16pin` | `esp32:GPIO36` | wired |
| `connector17` | VN | `connector17pin` | `esp32:GPIO39` | wired |
| `connector18` | D34 | `connector18pin` | `esp32:GPIO34` | wired |
| `connector19` | D35 | `connector19pin` | `esp32:GPIO35` | wired |
| `connector20` | D32 | `connector20pin` | `esp32:GPIO32` | wired |
| `connector21` | D33 | `connector21pin` | `esp32:GPIO33` | wired |
| `connector22` | D25 | `connector22pin` | `esp32:GPIO25` | wired |
| `connector23` | D26 | `connector23pin` | `esp32:GPIO26` | wired |
| `connector24` | D27 | `connector24pin` | `esp32:GPIO27` | wired |
| `connector25` | D14 | `connector25pin` | `esp32:GPIO14` | wired |
| `connector26` | D12 | `connector26pin` | `esp32:GPIO12` | unused |
| `connector27` | D13 | `connector27pin` | `esp32:GPIO13` | wired |
| `connector28` | GND | `connector28pin` | `esp32:GND` (selected physical GND) | wired |
| `connector29` | VIN | `connector29pin` | `esp32:VIN` | wired |

### DevKitC V4 38-pin

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector0` | 3.3 | `connector1pin` | `esp32:3V3` | wired |
| `connector1` | EN | `connector2pin` | `esp32:EN` | unused |
| `connector2` | GPIO36 | `connector3pin` | `esp32:GPIO36` | wired |
| `connector3` | GPIO39 | `connector4pin` | `esp32:GPIO39` | wired |
| `connector4` | GPIO34 | `connector5pin` | `esp32:GPIO34` | wired |
| `connector5` | GPIO35 | `connector6pin` | `esp32:GPIO35` | wired |
| `connector6` | GPIO32 | `connector7pin` | `esp32:GPIO32` | wired |
| `connector7` | GPIO33 | `connector8pin` | `esp32:GPIO33` | wired |
| `connector8` | GPIO25 | `connector9pin` | `esp32:GPIO25` | wired |
| `connector9` | GPIO26 | `connector10pin` | `esp32:GPIO26` | wired |
| `connector10` | GPIO27 | `connector11pin` | `esp32:GPIO27` | wired |
| `connector11` | GPIO14 | `connector12pin` | `esp32:GPIO14` | wired |
| `connector12` | GPIO12 | `connector13pin` | `esp32:GPIO12` | unused |
| `connector13` | GND | `connector14pin` | `esp32:GND` (equivalent alternate; not selected) | wired |
| `connector14` | GPIO13 | `connector15pin` | `esp32:GPIO13` | wired |
| `connector15` | GPIO9 | `connector16pin` | `esp32:GPIO9` | unused |
| `connector16` | GPIO10 | `connector17pin` | `esp32:GPIO10` | unused |
| `connector17` | GPIO11 | `connector18pin` | `esp32:GPIO11` | unused |
| `connector18` | VIN | `connector19pin` | `esp32:VIN` | wired |
| `connector19` | GPIO6 | `connector20pin` | `esp32:GPIO6` | unused |
| `connector20` | GPIO7 | `connector21pin` | `esp32:GPIO7` | unused |
| `connector21` | GPIO8 | `connector22pin` | `esp32:GPIO8` | unused |
| `connector22` | GPIO15 | `connector23pin` | `esp32:GPIO15` | unused |
| `connector23` | GPIO2 | `connector24pin` | `esp32:GPIO2` | unused |
| `connector24` | GPIO0 | `connector25pin` | `esp32:GPIO0` | unused |
| `connector25` | GPIO4 | `connector26pin` | `esp32:GPIO4` | wired |
| `connector26` | GPIO16 | `connector27pin` | `esp32:GPIO16` | unused |
| `connector27` | GPIO17 | `connector28pin` | `esp32:GPIO17` | unused |
| `connector28` | GPIO5 | `connector29pin` | `esp32:GPIO5` | unused |
| `connector29` | GPIO18 | `connector30pin` | `esp32:GPIO18` | wired |
| `connector30` | GPIO19 | `connector31pin` | `esp32:GPIO19` | wired |
| `connector31` | GND | `connector32pin` | `esp32:GND` (equivalent alternate; not selected) | wired |
| `connector32` | GPIO21 | `connector33pin` | `esp32:GPIO21` | wired |
| `connector33` | GPIO3 | `connector34pin` | `esp32:GPIO3` | unused |
| `connector34` | GPIO1 | `connector35pin` | `esp32:GPIO1` | unused |
| `connector35` | GPIO22 | `connector36pin` | `esp32:GPIO22` | wired |
| `connector36` | GPIO23 | `connector37pin` | `esp32:GPIO23` | wired |
| `connector37` | GND | `connector38pin` | `esp32:GND` (selected physical GND) | wired |

### L298N module

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector1` | 12V | `connector1pin` | `l298n_left/right:12V` | wired |
| `connector2` | GND | `connector2pin` | `l298n_left/right:GND` | wired |
| `connector3` | 5V | `connector3pin` | L298N #1: system 5V output to ESP32 VIN/breadboard; L298N #2: local 78M05 output, terminal unconnected while VSS is powered internally | separate outputs; never parallel |
| `connector4` | ENA | `connector4pin` | `l298n_left/right:ENA` | wired |
| `connector5` | IN1 | `connector5pin` | `l298n_left/right:IN1` | wired |
| `connector6` | IN2 | `connector6pin` | `l298n_left/right:IN2` | wired |
| `connector7` | IN3 | `connector7pin` | `l298n_left/right:IN3` | wired |
| `connector8` | IN4 | `connector8pin` | `l298n_left/right:IN4` | wired |
| `connector9` | ENB | `connector9pin` | `l298n_left/right:ENB` | wired |
| `connector10` | M1-01 | `connector10pin` | `l298n_left/right:OUT1_OUT2` (motor lead pair) | wired |
| `connector11` | M1-02 | `connector11pin` | `l298n_left/right:OUT1_OUT2` (motor lead pair) | wired |
| `connector13` | M2-01 | `connector13pin` | `l298n_left/right:OUT3_OUT4` (motor lead pair) | wired |
| `connector14` | M2-02 | `connector14pin` | `l298n_left/right:OUT3_OUT4` (motor lead pair) | wired |
| `connector15` | ENA-5V | `connector15pin` | ENA-to-5V shunt pins | remove the ENA jumper cap per baseline |
| `connector16` | ENB-5V | `connector16pin` | ENB-to-5V shunt pins | remove the ENB jumper cap per baseline |

The selected board FZP has no connector for its regulator-select `5V-EN` jumper. The `ENA-5V` and `ENB-5V` entries above are the motor-enable shunt positions and must not be mistaken for the regulator jumper.

## Owner bench checks still open

- **Generic motor polarity:** test with wheels lifted; if a motor spins backwards, swap its two wires at that motor's L298N output terminal pair.
- **Owned holder topology:** verify the 2-cell holder is SERIES — with two matched cells (within 0.05 V) installed, measure about 7.4–8.4 V across the pack leads (3.7–4.2 V means the holder is parallel: do not use it).

### HC-SR04

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector1` | VCC | `connector8` | `sonar_front/left/right:VCC` | wired |
| `connector2` | Trig | `connector9` | `sonar_front/left/right:TRIG` | wired |
| `connector3` | Echo | `connector10` | `sonar_front/left/right:ECHO` | wired |
| `connector4` | GND | `connector11` | `sonar_front/left/right:GND` | wired |

### GY-521 MPU-6050

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector0` | VCC | `connector0pin` | `imu:VCC` | wired |
| `connector1` | GND | `connector1pin` | `imu:GND` | wired |
| `connector2` | SCL | `connector2pin` | `imu:SCL` | wired |
| `connector3` | SDA | `connector3pin` | `imu:SDA` | wired |
| `connector4` | XDA | `connector4pin` | `imu:XDA` | unused |
| `connector5` | XCL | `connector5pin` | `imu:XCL` | unused |
| `connector6` | AD0 | `connector6pin` | `imu:AD0` | unused |
| `connector7` | INT | `connector7pin` | `imu:INT` | unused |

### Yellow TT gear motor

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector0` | pin 1 | `connector0pin` | `motor_front/rear_left/right` lead 1 (pair endpoint; polarity not set) | used in grouped motor-pair connection |
| `connector1` | pin 2 | `connector1pin` | `motor_front/rear_left/right` lead 2 (pair endpoint; polarity not set) | used in grouped motor-pair connection |

### Generic 18650 holder

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector0` | holder + | `connector0pin` | no wiring.json endpoint | unused holder contact |
| `connector1` | holder - | `connector1pin` | no wiring.json endpoint | unused holder contact |
| `connector2` | battery + | `connector2pin` | `battery_pack:B+` | used |
| `connector3` | battery - | `connector3pin` | `battery_pack:B-` | used |

### EchoMaze 2S1P two-cell pack (v2.2.0)

| FZP connector | FZP name | SVG connector element | Wiring pin / endpoint | Status |
|---|---|---|---|---|
| `connector0` | B+ | `connector2pin` | `battery_pack:B+` | wired |
| `connector1` | B- | `connector3pin` | `battery_pack:B-` | wired |

## Source references

- [Espressif ESP32-DevKitC V4 guide: J1/J3 header tables and pin layout](https://docs.espressif.com/projects/esp-idf/en/v4.4/esp32/hw-reference/esp32/get-started-devkitc.html)
- [DOIT ESP32 DevKit V1 30-pin pinout PDF](https://raw.githubusercontent.com/RuiSantosdotme/ESP32-Course/master/img/ESP32-DOIT-DEVKIT-V1-Board-Pinout.pdf)
- [ST L298 datasheet](https://dfimg.dfrobot.com/enshop/image/data/DRI0009/L298N%20datasheet.pdf) and [L298N module pinout documentation](https://mokxi.com/docs/parts/l298n)
- [HC-SR04 module datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf?file=HCSR04.pdf)
- [GY-521 / MPU-6050 pin guide](https://make.cs.umass.edu/uc/mpu6050.html)
- Component SVG/FZP licensing and original authors are recorded in [ATTRIBUTION.md](ATTRIBUTION.md); the two-cell pack drawing (v2.2.0) is a CC-BY-SA adaptation of the attributed Fritzing 18650-holder SVG.
