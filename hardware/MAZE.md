# EchoMaze Physical Maze Specification & Sensor Architecture v2.1.0

**Profile:** `v2.1.0` (3x HC-SR04 Acoustic Sensing · 35 cm interior between walls, 36.5 cm centre-to-centre pitch (1.5 cm walls) · Zero-Purchase)  
**Related Specs:** [`wiring.json`](wiring.json) · [`WIRING.md`](WIRING.md) · [`BOM.md`](BOM.md)  
**Date:** 2026-11-15  

---

## 1. Executive Summary & Design Rationale

This specification standardizes the physical maze environment, vehicle dimensional fit, sensor mounting topology, and coordinate conventions for the EchoMaze autonomous mobile robot.

### Key Architectural Resolutions in v2.1.0:
1. **Physical Fit Verification:** The standard 4WD chassis footprint ($15\,\text{cm} \times 25\,\text{cm}$) has a maximum diagonal pivot sweep diameter of $\approx 29.15\,\text{cm}$. In a cell with a $35\,\text{cm} \times 35\,\text{cm}$ interior between walls (36.5 cm centre-to-centre pitch, 1.5 cm walls), the vehicle can execute full $360^\circ$ in-place zero-radius turns with $2.9\,\text{cm}$ clearance at the tightest corner angle.
2. **IR Sensor Deprecation:** The baseline digital infrared obstacle sensors (FC-51 / TCRT5000 powered at 3.3V) have an effective physical detection threshold of only $4\,\text{cm} - 6\,\text{cm}$. Because nominal side clearance to cell walls is $\mathbf{10\,\text{cm}}$, IR sensors are completely blind to lateral walls. They are **officially dropped from the baseline**.
3. **Tri-Acoustic Wall Sensing Array:** Wall sensing is executed by **3× HC-SR04 ultrasonic distance sensors** (Front, Left, Right) mounted at $8\,\text{cm} - 10\,\text{cm}$ elevation and fired strictly in a sequential round-robin schedule.

---

## 2. Maze Physical Specifications

```
             +--------- 35 cm interior (between walls) ---------+
             |                                             |
             |                   FRONT                     |
             |               +-----------+                 |
             |               |  HC-SR04  |                 |
             |               +-----+-----+                 |
             |                     |                       |
             |       10 cm         v         10 cm         |
             |   <---------> +-----------+ <--------->     |
   LEFT WALL |   +---------+ |           | +---------+     | RIGHT WALL
             |   | HC-SR04 | |   CHASSIS | | HC-SR04 |     |
             |   |  (LEFT) | |  15x25 cm | | (RIGHT) |     |
             |   +---------+ |           | +---------+     |
             |               |           |                 |
             |               +-----------+                 |
             |                   REAR                      |
             |                                             |
             +---------------------------------------------+
```

| Parameter | Specification | Tolerance / Limits | Engineering Rationale |
|---|---|---|---|
| **Cell Inner Dimensions (interior between walls; pitch 36.5 cm)** | **$35.0\,\text{cm} \times 35.0\,\text{cm}$** ($350 \times 350\,\text{mm}$) | $\pm 0.5\,\text{cm}$ | Provides $10.0\,\text{cm}$ side clearance for $15\,\text{cm}$ vehicle width; allows full in-place pivot rotation. |
| **Wall Height** | **$\ge 15.0\,\text{cm}$** ($150\,\text{mm}$) | Min $15\,\text{cm}$, Max $25\,\text{cm}$ | High enough to contain the $15^\circ$ ultrasonic conical beam; prevents acoustic beam spillover over the top. |
| **Wall Thickness** | **$1.2\,\text{cm} - 1.8\,\text{cm}$** (standard $15\,\text{mm}$) | $\pm 0.3\,\text{cm}$ | Typical MDF, plywood, or particle board thickness. Grid center-to-center pitch = $36.5\,\text{cm}$. |
| **Wall Material** | **Flat, rigid, acoustically reflective** | Surface roughness $< 1\,\text{mm}$ | Smooth MDF, sanded plywood, painted wood, or rigid PVC/coroplast. Must reflect 40 kHz ultrasound specularly without absorption. Open-cell foam or fabric coverings are prohibited. |
| **Floor Surface** | **Flat, rigid, uniform traction** | Level within $\pm 2^\circ$ | Smooth plywood, vinyl tile, or dense poster board. Must provide sufficient friction for rubber TT wheels to prevent excessive wheel slippage during skid-steering. |
| **Lighting Independence** | **Complete ($0 - 100,000\,\text{lux}$)** | Pitch black to full daylight | Ultrasonic time-of-flight acoustic sensing is 100% immune to ambient sunlight, shadows, fluorescent flicker, and maze wall color. |

---

## 3. Vehicle Kinematics & Dimensional Clearances

### 3.1 Chassis Dimensions
- **Width ($W$):** $15.0\,\text{cm}$ ($150\,\text{mm}$) outside tire edge to outside tire edge.
- **Length ($L$):** $25.0\,\text{cm}$ ($250\,\text{mm}$) front bumper to rear bumper.
- **Wheelbase:** $\sim 15.0\,\text{cm}$.
- **Track Width:** $\sim 13.0\,\text{cm}$.

### 3.2 Rotational Geometry & Sweep Diameter
When executing an in-place spin turn (left wheels reverse, right wheels forward):
$$\text{Diagonal Radius } R_{diag} = \sqrt{\left(\frac{W}{2}\right)^2 + \left(\frac{L}{2}\right)^2} = \sqrt{7.5^2 + 12.5^2} = \sqrt{56.25 + 156.25} = \sqrt{212.5} \approx 14.58\,\text{cm}$$
$$\text{Pivot Sweep Diameter } D_{sweep} = 2 \times R_{diag} \approx \mathbf{29.15\,\text{cm}}$$

### 3.3 Clearances Inside a 35 cm (Interior) Cell
1. **Centered Lateral Clearance (Straight Driving):**
   $$\text{Side Clearance } C_{side} = \frac{35.0\,\text{cm} - 15.0\,\text{cm}}{2} = \mathbf{10.0\,\text{cm}}\quad (100\,\text{mm})$$
2. **Centered Longitudinal Clearance (Front/Rear):**
   $$\text{End Clearance } C_{end} = \frac{35.0\,\text{cm} - 25.0\,\text{cm}}{2} = \mathbf{5.0\,\text{cm}}\quad (50\,\text{mm})$$
3. **Corner Turning Clearance at 45° Diagonal:**
   Inside the $35.0\,\text{cm} \times 35.0\,\text{cm}$ interior (between walls), the distance from cell center to the 4 corners is:
   $$R_{cell\_corner} = \sqrt{17.5^2 + 17.5^2} = \sqrt{306.25 + 306.25} \approx 24.75\,\text{cm}$$
   At the closest approach to the flat wall during rotation (when robot angle is $\pm 45^\circ$, the corner of the chassis is at radius $14.58\,\text{cm}$ while the wall perpendicular distance is $17.5\,\text{cm}$):
   $$\text{Minimum Dynamic Wall Clearance} = 17.50\,\text{cm} - 14.58\,\text{cm} = \mathbf{2.92\,\text{cm}}\quad (\approx 29\,\text{mm})$$
   *Verdict:* The robot has comfortable geometric margin ($>2.9\,\text{cm}$) to rotate freely within any standard cell without contacting the perimeter walls.

---

## 4. Sensor Mounting Heights, Orientations & Beam Dynamics

```
               WALL (Height >= 15 cm)
    +-----------------------------------------------+
    |                                               |
    |                                               |
    |             Acoustic Beam Spot                |
    |              (Diameter ~7 cm)                 |
    |                 /---------\                   |
    |                |     X     |                  |
    |                 \---------/                   |
====|======================^========================|==== Sensor Centerline (8-10 cm)
    |                      |                        |
    |                      | 8-10 cm                |
    |                      v                        |
----+-----------------------------------------------+---- FLOOR
```

### 4.1 Mounting Heights
All three HC-SR04 sensors must be rigidly mounted at **$8.0\,\text{cm} - 10.0\,\text{cm}$ above the maze floor**:
- **Why NOT lower ($<6\,\text{cm}$):** The HC-SR04 transducer emits a conical acoustic lobe with approximately $15^\circ$ half-angle ($30^\circ$ total beam width). If mounted lower than $6\,\text{cm}$, the lower edge of the beam reflects off the floor surface at a grazing angle, causing phantom echoes, premature triggering, and erratic distance spikes.
- **Why NOT higher ($>12\,\text{cm}$):** The top edge of the acoustic beam would spill over the top of $15\,\text{cm}$ walls, causing missed wall detections or false "open corridor" readings.
- **Optimal Range:** At $8.0\,\text{cm} - 10.0\,\text{cm}$, the beam center strikes the vertical midpoint of the $15\,\text{cm}$ wall. At $10\,\text{cm}$ side distance, the acoustic spot on the wall has a diameter of $\approx 5.3\,\text{cm}$, fitting cleanly within the wall height.

### 4.2 Sensor Orientations
1. **Front Sensor (`sonar_front`):**
   - **Boresight Angle:** $0.0^\circ$ (aligned with longitudinal robot centerline).
   - **Elevation Angle:** $0.0^\circ$ (strictly horizontal / parallel to floor).
   - **Primary Function:** Forward collision avoidance, cell-center stopping verification, detecting North wall presence ($< 18\,\text{cm}$ = Wall Present, $> 25\,\text{cm}$ = Open Passage).
2. **Left Sensor (`sonar_left`):**
   - **Boresight Angle:** $+90.0^\circ$ (perpendicular to robot left flank).
   - **Elevation Angle:** $0.0^\circ$ (strictly horizontal).
   - **Primary Function:** West wall detection, lateral corridor centering ($10.0\,\text{cm} \pm 1.5\,\text{cm}$ setpoint), proportional heading trim.
3. **Right Sensor (`sonar_right`):**
   - **Boresight Angle:** $-90.0^\circ$ (perpendicular to robot right flank).
   - **Elevation Angle:** $0.0^\circ$ (strictly horizontal).
   - **Primary Function:** East wall detection, lateral corridor centering ($10.0\,\text{cm} \pm 1.5\,\text{cm}$ setpoint), proportional heading trim.

---

## 5. Acoustic Sensing Protocol & Timing Execution

### 5.1 Physics of 40 kHz Ultrasound
- **Speed of Sound in Air ($c$):** $\approx 343\,\text{m/s}$ at $20^\circ\text{C}$ ($29.15\,\mu\text{s/cm}$ round-trip time).
- **Time-to-Distance Formula:**
  $$\text{Distance (cm)} = \frac{\text{Echo Pulse Width } (\mu\text{s})}{58.3}$$
- **Measurement Ranges:**
  - Minimum blind distance: $2.0\,\text{cm}$ (transducer ringing period).
  - Normal cell range: $6.0\,\text{cm} - 35.0\,\text{cm}$.
  - Firmware timeout: $25.0\,\text{ms}$ (`ECHO_TIMEOUT_US = 25000`, `esp32_sonar.h:41`; $\approx 4.3\,\text{m}$ maximum distance limit — firmware further clamps valid readings to $20-4000\,\text{mm}$).

### 5.2 Mandatory Sequential Firing Rule (Round-Robin)
> [!IMPORTANT]
> **NEVER FIRE ULTRASONIC SENSORS SIMULTANEOUSLY.**  
> Firing two or three HC-SR04 sensors concurrently creates catastrophic acoustic crosstalk: the receiver on the Left sensor will pick up secondary wall reflections emitted by the Front sensor, resulting in corrupt, wildly fluctuating distance measurements.

### 5.3 Scheduling & Reverberation Dead-Time
A complete environment scan cycle consists of 3 sequential phases with a **minimum $30\,\text{ms}$ acoustic decay pause** between successive pings:

```
[ FRONT PING ]  --->  [ 30ms PAUSE ]  --->  [ LEFT PING ]  --->  [ 30ms PAUSE ]  --->  [ RIGHT PING ]  --->  [ 30ms PAUSE ]
(Trig 32 / Echo 34)   (Acoustic decay)     (Trig 33 / Echo 35)   (Acoustic decay)     (Trig 14 / Echo 36)   (Cycle repeat)
|<---- ~35ms ---->|   |<--- 30ms --->|     |<---- ~35ms ---->|   |<--- 30ms --->|     |<---- ~35ms ---->|   |<--- 30ms --->|
```

- **Phase 1 (Front Scan):** Emit $10\,\mu\text{s}$ pulse on `GPIO 32`. Measure pulse on `GPIO 34` (timeout $25\,\text{ms}$). Pause $30\,\text{ms}$.
- **Phase 2 (Left Scan):** Emit $10\,\mu\text{s}$ pulse on `GPIO 33`. Measure pulse on `GPIO 35` (timeout $25\,\text{ms}$). Pause $30\,\text{ms}$.
- **Phase 3 (Right Scan):** Emit $10\,\mu\text{s}$ pulse on `GPIO 14`. Measure pulse on `GPIO 36` (timeout $25\,\text{ms}$). Pause $30\,\text{ms}$.
- **Total Frame Period:** each slot is at most $25\,\text{ms}$ echo timeout + $30\,\text{ms}$ reverberation gap $= 55\,\text{ms}$ of hardware time (plus 10 ms control-tick rounding), so the full F→L→R cycle is $\approx 165-180\,\text{ms}$ ($\approx 5.5-6\,\text{Hz}$ complete environmental update rate). During forward moves the firmware switches to a front-priority F→L→F→R pattern, giving a fresh front sample every $\approx 110-120\,\text{ms}$ (`FRONT_SENSE_PERIOD_MS = 120`, `robot_config.h`).

---

## 6. Maze Conventions, Coordinates & Navigation Logic

### 6.1 Grid & Coordinate Conventions
- **Grid Layout:** 2D Cartesian plane $(X, Y)$ where each grid index represents one cell: 35 cm interior between walls, 36.5 cm centre-to-centre pitch (1.5 cm walls).
- **Coordinate Origin $(0, 0)$:** The **Start Cell**, located by convention in the South-West (bottom-left) corner of the maze.
- **Directional Headings:**
  - **North ($0^\circ$, $+Y$):** Forward heading upon match start.
  - **East ($+90^\circ$, $+X$):** $90^\circ$ clockwise turn from North.
  - **South ($180^\circ$, $-Y$):** Reverse heading.
  - **West ($270^\circ$ / $-90^\circ$, $-X$):** $90^\circ$ counter-clockwise turn from North.

### 6.2 Start Cell Convention
- Coordinates: $(0, 0)$.
- Physical Boundary: Bounded on three sides by rigid outer walls (West wall, South wall, East wall). Open on the North side.
- Initial Alignment: Robot is placed manually in the exact center of cell $(0, 0)$ facing North ($0^\circ$).
- Initial Sensor Verification:
  - `sonar_left`: Reads $\sim 10\,\text{cm}$ (West wall detected).
  - `sonar_right`: Reads $\sim 10\,\text{cm}$ (East wall detected).
  - `sonar_front`: Reads $> 25\,\text{cm}$ (North corridor open).

### 6.3 Goal Cell Conventions
- **Single-Cell Goal:** Designated coordinate $(X_{goal}, Y_{goal})$ specified in match configuration.
- **Classic Center $2 \times 2$ Goal Cluster:** In an $N \times M$ grid (e.g. $8 \times 8$ or $16 \times 16$), the goal is the 4-cell center cluster:
  $$\{(N/2 - 1, M/2 - 1),\ (N/2, M/2 - 1),\ (N/2 - 1, M/2),\ (N/2, M/2)\}$$
- **Goal Reached Criterion:** The robot successfully navigates into any cell belonging to the goal cluster and comes to a complete controlled stop.

### 6.4 Wall Detection & Centering Thresholds
When the robot is positioned at the geometric center of a cell:
- **Wall Detected (Closed):** Measured distance $D \le 18.0\,\text{cm}$.
- **Wall Absent (Open Passage):** Measured distance $D > 25.0\,\text{cm}$.
- **Lateral Deviation Error ($e_{lat}$):**
  $$e_{lat} = D_{left} - D_{right}$$
  - If both walls are present: Firmware applies proportional steering trim $\Delta PWM = K_p \times (D_{left} - D_{right})$ to steer toward cell center ($e_{lat} = 0$).
  - If only Left wall is present: Steer to maintain $D_{left} = 10.0\,\text{cm}$.
  - If only Right wall is present: Steer to maintain $D_{right} = 10.0\,\text{cm}$.
  - If neither wall is present: Rely strictly on MPU-6050 Gyro Z yaw heading hold loop.
