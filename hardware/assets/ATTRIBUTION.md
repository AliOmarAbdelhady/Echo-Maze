# EchoMaze Hardware Assets Attribution & Licenses

All graphics and parts metadata used in the EchoMaze Visual Wiring Guide are open-source hardware assets.
They are processed offline and embedded into the self-contained HTML guide.

## Part Assets Inventory

| Asset Name | Source / Repository | Original Author / Contributor | License |
|---|---|---|---|
| **ESP32 DOIT DevKit V1 (30-Pin)** (`esp32_doit_v1_30pin`) | [jorgechacblogspot/librerias_fritzing](https://github.com/jorgechacblogspot/librerias_fritzing) | Peter Van Epp (vanepp), Jorge Chac | CC-BY-SA 3.0 |
| **ESP32 DevKitC (38-Pin)** (`esp32_devkitc_38pin`) | [jorgechacblogspot/librerias_fritzing](https://github.com/jorgechacblogspot/librerias_fritzing) | Fritzing Community / Jorge Chac | CC-BY-SA 3.0 |
| **L298N Dual H-Bridge Driver** (`l298n_driver`) | [coderfls/Fritzing-Parts](https://github.com/coderfls/Fritzing-Parts) | coderfls / Fritzing Community | CC-BY-SA 3.0 |
| **HC-SR04 Ultrasonic Sensor** (`hc_sr04`) | [fritzing/fritzing-parts](https://github.com/fritzing/fritzing-parts) | Fritzing core / rre36 | CC-BY-SA 3.0 |
| **MPU-6050 / GY-521 6-DOF IMU** (`mpu6050`) | [fritzing/fritzing-parts](https://github.com/fritzing/fritzing-parts) | InvenSense / SparkFun / Fritzing core | CC-BY-SA 3.0 |
| **Half-Size Solderless Breadboard** (`half_breadboard`) | [fritzing/fritzing-parts](https://github.com/fritzing/fritzing-parts) | Fritzing core team | CC-BY-SA 3.0 |
| **Through-Hole Resistor** (`resistor`) | [fritzing/fritzing-parts](https://github.com/fritzing/fritzing-parts) | Fritzing core team | CC-BY-SA 3.0 |
| **Yellow TT DC Gear Motor** (`gear_motor`) | [coderfls/Fritzing-Parts](https://github.com/coderfls/Fritzing-Parts) | Fritzing forum / coderfls | CC-BY-SA 3.0 |
| **18650 Li-Ion Cell Holder** (`18650_holder`) | [AlexGyver/Fritzing_custom_parts](https://github.com/AlexGyver/Fritzing_custom_parts) | AlexGyver / Fritzing Community | CC-BY-SA 3.0 / MIT |
| **2S1P Two-Cell Pack Assembly** (`battery_pack_2s1p`, v2.2.0) | Derived by composition from the attributed `18650_holder` breadboard SVG above (two cell instances + drawn rails) | EchoMaze guide assembly; original cell illustrations by AlexGyver / Fritzing Community | CC-BY-SA 3.0; derived artwork retains the source license |

## Processing & Offline Embedding Note

Per EchoMaze offline architecture requirements:
1. Raw downloads are staged in `hardware/assets/_downloads/`.
2. Curated SVGs and `.fzp` files are maintained in `hardware/assets/parts/`.
3. Generator script `tools/build_wiring_guide.py` optimizes and inlines all vector graphics into `hardware/wiring-guide.html`. Zero external network requests are made at runtime.
