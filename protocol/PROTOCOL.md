# EchoMaze Wire Protocol v2 Specification

**Standard:** EchoMaze Binary Framed Protocol (v2.4)  
**Target:** ESP32 Robot Car $\longleftrightarrow$ Laptop ROS 2 Autonomy Bridge  
**Transport:** Raw TCP Stream on Port 5000 (ESP32 = Server, Laptop = Client)  
**Discovery:** Multicast DNS (`echomaze.local:5000`)  
**Framing:** Consistent Overhead Byte Stuffing (COBS) with `0x00` Delimiter  
**Integrity:** CRC16-CCITT-FALSE over `[ver, msg_id, seq, payload]`, Little-Endian  
**Endianness:** Little-Endian for all multi-byte integers  
**Version Byte:** `0x02`  

This is protocol **v2.2**: the frame version byte remains major `0x02`, while
HELLO/HELLO_ACK minor version is `2`. In v2.2, `CELL_OBS.heading` changes
meaning from the previous world-cardinal interpretation to an ARM-relative
counter-clockwise cardinal index; clients must update that interpretation even
though the payload length and offsets are unchanged.

**v2.3** (compatible addition, HELLO/HELLO_ACK minor `3`): new client command
`SET_GEOMETRY` (`0x10`) and capability bit 7 `CAP_GEOMETRY` let the client set
the maze cell size at runtime. A v2.3 client still accepts v2.2 firmware: it
checks `CAP_GEOMETRY` before sending `SET_GEOMETRY`, and firmware without the
bit keeps its compiled cell size.

**v2.4** (compatible addition, HELLO/HELLO_ACK minor `4`): new client command
`CMD_HORN` (`0x11`) and capability bit 8 `CAP_HORN` sound the car horn (a 5 V
active buzzer) while the operator holds a button. Firmware advertises
`CAP_HORN` only when a buzzer is fitted; clients check it before sending
`CMD_HORN`. v2.2 and v2.3 firmware keep working with a v2.4 client.

---

## 1. Network Transport & Discovery Architecture

### 1.1 Dual-Mode Wi-Fi Architecture
1. **Primary (Station / STA Mode):**
   - The ESP32 connects to the local wireless LAN (or mobile hotspot).
   - Announces its presence via Multicast DNS (mDNS) as `echomaze.local`.
   - The laptop bridge resolves `echomaze.local` and connects to TCP port `5000`.
2. **Fallback (Access Point / AP Mode):**
   - If configured router credentials fail to connect within 8 seconds, the ESP32 activates standalone AP mode (`EchoMaze-AP`, WPA2 pass: `echomaze123`).
   - Static IP: `192.168.4.1`, TCP Server on port `5000`.

### 1.2 Connection Lifecycle & Watchdog
- **Heartbeat:** Both laptop and robot emit `HEARTBEAT` (0x03) at **20 Hz** (every 50 ms).
- **Hardware Motor Watchdog:** The firmware trips its link watchdog after **200 ms** without a valid frame (about 3 missed 20 Hz heartbeats, so Wi-Fi jitter is tolerated), leaving 150 ms of scheduling and output margin inside the unchanged **350 ms end-to-end requirement** (last frame to motors at 0 PWM). On trip, in every state including a running primitive, all motor drivers are instantly cut to 0 PWM and the robot transitions to `STATE_FAULT_LINK`.
- **Wheels vs primitives:** `CMD_WHEELS` is accepted only in `STATE_ARMED`. While a primitive is running (`CMD_PRIMITIVE` accepted, no `PRIMITIVE_DONE/FAILED` yet) it is rejected with `ERROR (ERR_BAD_STATE)` and never touches the PWM: the primitive controller owns the motors. Accepting a start of a primitive cancels any active `CMD_WHEELS` lease (`ttl_ms`), so no lease outlives it. A `CMD_PRIMITIVE` that is rejected at start (e.g. an obstacle already in front, answered with `PRIMITIVE_FAILED`) also clears the wheels lease and leaves the motors at zero: the client must send a new `CMD_WHEELS` to drive manually again. Clients must not echo the robot's own motor output back as `CMD_WHEELS` (no wire change; this only makes the existing BAD_STATE rule explicit for the running-primitive case).
- **STOP preempts a primitive:** `CMD_PRIMITIVE` with `primitive_type = 5 (STOP)` received while a primitive is running (state `RUNNING_PRIMITIVE`) cuts the motors immediately (before the next control tick) and ends the running primitive with `PRIMITIVE_FAILED` reason `4` (`DISARMED_ABORT`, i.e. "aborted by the client"; the same reason DISARM and E-STOP produce). No `PRIMITIVE_DONE` and no `CELL_OBS` follow; the robot stays `ARMED`. E-STOP and DISARM abort a running primitive the same way and latch `FAULT_ESTOP` / `DISARMED`. No wire change; a dedicated `STOPPED` reason would be a minor protocol bump and is not applied.
- **`RECENTRE` primitive, type 6 (2026-11-20, batch-7 RCA A2):** brain-requested fore-aft re-centre against the front wall; standing still, heading held, no turn. The firmware measures the front echo at rest (>= 5 fresh samples, spread <= 25 mm, reading 30..570 mm), folds it onto the cell lattice (canonical readings 45 + k*365 mm) and creeps to the nearest canonical position in closed-loop steps of <= 80 mm (max 3 steps, total <= 190 mm, reverse <= 190 mm; every step is re-measured and must move the reading the right way by >= 40% of the command, else it ends there). `param` is ignored. `PRIMITIVE_DONE.ticks_traveled` = the reverse distance moved (mm), 0 for a forward/zero move. STOP / E-STOP / DISARM preempt it like any primitive; deadline 10 s. Older firmware answers `PRIMITIVE_FAILED` (unknown type). The post-turn automatic re-centre keeps its 120/80 mm bounds.
- **Resting-STOP preemption by `CMD_WHEELS` (2026-11-18):** a STOP primitive owns no motion (motors already zero; only sonar sampling for `CELL_OBS`, ~0.7 s). A `CMD_WHEELS` received while such a RESTING STOP runs preempts it: the STOP ends `PRIMITIVE_FAILED` reason `4` (`DISARMED_ABORT`) on the next control tick (no `PRIMITIVE_DONE`, no `CELL_OBS`), and the wheels lease/PWM take effect at once. Motion primitives (`FWD_CELL`, turns) keep the rejection above. Fixes the measured "manual dead right after A→B": the manual takeover sends STOP, and arrow keys inside its window were bounced with `ERR_BAD_STATE` while `/api/status` showed `ARMED/IDLE`.
- **Arming Prerequisite:** The robot boots in `STATE_DISARMED`. Any motion command (`CMD_WHEELS` or `CMD_PRIMITIVE`) received while disarmed is rejected with `ERROR (ERR_BAD_STATE)`. The client must issue `ARM` before movement is allowed. `ARM` does **not** inspect the front sonar (since 2026-11-18): a blocked front is reported via the `OBSTACLE` fault flag only, and safety is enforced at motion time (`CMD_WHEELS` forward is refused with motors cut below 150 mm; `FWD_CELL` has its own start gate). Previously `ARM` was refused with a valid front reading < 150 mm, which — combined with the E-STOP latch requiring DISARM→ARM, and a disarmed robot being unable to move — made recovery after an E-STOP stop near a wall impossible.
- **E-STOP recovery restores actuator control (2026-11-18):** `ESTOP` latches `FAULT_ESTOP` **and** the actuator-layer emergency latch (all `setPwm` clamped to 0; on the ESP32 the transport-level safety cut also latches on the `ESTOP` and `DISARM` frames themselves). A successful `ARM` — reachable only after `DISARM` cleared the `FAULT_ESTOP` state latch — clears the actuator emergency latch. The full recovery is exactly `DISARM` → (optional `realign`) → `ARM`: after it the robot drives again. Before this, the actuator latch was never cleared anywhere and the robot would ARM but never move again until reboot.

---

## 2. Framing & Wire Layout

Every packet transmitted over the TCP stream is framed using **COBS (Consistent Overhead Byte Stuffing)** and terminated by a single zero byte (`0x00`).

```
+-------------------------------------------------------------------------------+
| Raw Frame (Pre-COBS)                                                          |
| [ver: 1B] [msg_id: 1B] [seq: 2B LE] [payload: N bytes] [crc16: 2B LE]         |
+-------------------------------------------------------------------------------+
                                  │
                          COBS Encoding
                                  │
                                  ▼
+-------------------------------------------------------------------------------+
| Wire Byte Stream                                                              |
| [COBS Encoded Block: N + 7 bytes (no 0x00 bytes)] [Delimiter: 0x00]           |
+-------------------------------------------------------------------------------+
```

### 2.1 Pre-COBS Frame Fields

| Field | Type | Size | Description |
| :--- | :--- | :--- | :--- |
| `ver` | `uint8` | 1 byte | Protocol version; must be `0x02`. |
| `msg_id` | `uint8` | 1 byte | Message type identifier (`0x01` – `0x11`). |
| `seq` | `uint16` | 2 bytes | Monotonically increasing sequence number (0–65535, wraps to 0). |
| `payload` | `bytes` | N bytes | Message-specific serialized payload (0 to 1024 bytes). |
| `crc16` | `uint16` | 2 bytes | CRC16-CCITT-FALSE computed over `ver + msg_id + seq + payload`. |

### 2.2 CRC16-CCITT-FALSE Specification
- **Polynomial:** `0x1021` ($x^{16} + x^{12} + x^5 + 1$)
- **Initial Value:** `0xFFFF`
- **Reflect Input:** `False`
- **Reflect Output:** `False`
- **XOR Output:** `0x0000`
- **Verification Vector:** ASCII string `b"123456789"` produces `0x29B1`.

---

## 3. Message Catalog & Payload Layouts

### 3.1 Message Registry

| ID (`msg_id`) | Name | Direction | Description |
| :--- | :--- | :--- | :--- |
| `0x01` | `HELLO` | Client $\to$ Robot | Handshake initialization with client version. |
| `0x02` | `HELLO_ACK` | Robot $\to$ Client | Handshake acknowledgment with firmware version & capabilities. |
| `0x03` | `HEARTBEAT` | Bi-directional | 20 Hz keep-alive timestamp ping. |
| `0x04` | `ARM` | Client $\to$ Robot | Requests transition to ARMED state. |
| `0x05` | `DISARM` | Client $\to$ Robot | Requests transition to DISARMED state (motors off). |
| `0x06` | `ESTOP` | Bi-directional | Emergency stop: hardware cutoff, latches `FAULT_ESTOP`. |
| `0x07` | `SET_MODE` | Client $\to$ Robot | Configures manual PWM, velocity PID, or discrete cell mode. |
| `0x08` | `CMD_WHEELS` | Client $\to$ Robot | Direct differential drive PWM/velocity with lease TTL. |
| `0x09` | `CMD_PRIMITIVE` | Client $\to$ Robot | Executes discrete Micromouse grid primitive. |
| `0x0A` | `PRIMITIVE_DONE` | Robot $\to$ Client | Notifies primitive completion with encoder ticks traveled. |
| `0x0B` | `PRIMITIVE_FAILED`| Robot $\to$ Client | Notifies primitive abort with failure code. |
| `0x0C` | `TELEMETRY` | Robot $\to$ Client | 50 Hz high-rate sensor, IMU, encoder, and battery state. |
| `0x0D` | `CELL_OBS` | Robot $\to$ Client | Wall presence (L/F/R) and confidence upon cell arrival. |
| `0x0E` | `LOG` | Robot $\to$ Client | Diagnostic text string with severity level. |
| `0x0F` | `ERROR` | Bi-directional | Rejection of malformed, unsupported, or out-of-order command. |
| `0x10` | `SET_GEOMETRY` | Client $\to$ Robot | v2.3: maze cell inner size and pitch for travel, front stop and centring. |
| `0x11` | `CMD_HORN` | Client $\to$ Robot | v2.4: horn (buzzer) on/off with a lease TTL, hold-to-sound. |

---

### 3.2 Detailed Payload Layouts

#### `HELLO` (0x01) — 2 Bytes
```
Offset  Type    Name                    Description
0       uint8   client_version_major    Client protocol major version (2)
1       uint8   client_version_minor    Client protocol minor version (4)
```

#### `HELLO_ACK` (0x02) — 7 Bytes
```
Offset  Type    Name                    Description
0       uint8   fw_version_major        Firmware major version
1       uint8   fw_version_minor        Firmware minor version
2       uint8   fw_version_patch        Firmware patch version
3..6    uint32  capabilities            Bitmask of hardware capabilities (LE)
```
*Capabilities Bitmask:*
- Bit 0 (`0x0001`): `CAP_ENCODERS`
- Bit 1 (`0x0002`): `CAP_FRONT_SONAR`
- Bit 2 (`0x0004`): `CAP_SIDE_SONAR` (Left & Right HC-SR04 ultrasonic rangefinders, v2.1)
- Bit 3 (`0x0008`): `CAP_IMU`
- Bit 4 (`0x0010`): `CAP_BATTERY_MON`
- Bit 5 (`0x0020`): `CAP_PRIMITIVES`
- Bit 6 (`0x0040`): `CAP_SPEED_PID`
- Bit 7 (`0x0080`): `CAP_GEOMETRY` (accepts `SET_GEOMETRY`, v2.3)
- Bit 8 (`0x0100`): `CAP_HORN` (horn buzzer fitted, accepts `CMD_HORN`, v2.4)

#### `HEARTBEAT` (0x03) — 4 Bytes
```
Offset  Type    Name                    Description
0..3    uint32  t_ms                    Timestamp in milliseconds (LE)
```

#### `ARM` (0x04) — 4 Bytes
```
Offset  Type    Name                    Description
0..3    uint32  session_id              Unique session token
```

#### `DISARM` (0x05) — 1 Byte
```
Offset  Type    Name                    Description
0       uint8   reason                  0=NORMAL, 1=OPERATOR_STOP, 2=MISSION_COMPLETE
```

#### `ESTOP` (0x06) — 1 Byte
```
Offset  Type    Name                    Description
0       uint8   source                  0=CLIENT_CMD, 1=ROBOT_BUMP, 2=PROXIMITY_CRITICAL
```

#### `SET_MODE` (0x07) — 1 Byte
```
Offset  Type    Name                    Description
0       uint8   mode                    0=MANUAL_PWM, 1=SPEED_CLOSED_LOOP, 2=PRIMITIVE
```

#### `CMD_WHEELS` (0x08) — 6 Bytes
```
Offset  Type    Name                    Description
0..1    int16   left                    Signed PWM (-255..255) or speed (LE)
2..3    int16   right                   Signed PWM (-255..255) or speed (LE)
4..5    uint16  ttl_ms                  Lease deadline before motor cutoff (LE)
```

#### `CMD_PRIMITIVE` (0x09) — 4 Bytes
```
Offset  Type    Name                    Description
0..1    uint16  request_id              Unique transaction ID (LE)
2       uint8   primitive_type          1=FWD_CELL, 2=TURN_L90, 3=TURN_R90, 4=TURN_180, 5=STOP
3       uint8   param                   For FWD_CELL: cell count n >= 1; else 0
```

#### `PRIMITIVE_DONE` (0x0A) — 7 Bytes
```
Offset  Type    Name                    Description
0..1    uint16  request_id              Transaction ID matching CMD_PRIMITIVE (LE)
2       uint8   primitive_type          Executed primitive type
3..6    int32   ticks_traveled          Net encoder ticks traversed during primitive (LE)
```

#### `PRIMITIVE_FAILED` (0x0B) — 4 Bytes
```
Offset  Type    Name                    Description
0..1    uint16  request_id              Transaction ID matching CMD_PRIMITIVE (LE)
2       uint8   primitive_type          Attempted primitive type
3       uint8   reason                  1=OBSTACLE, 2=TIMEOUT, 3=STALL, 4=DISARM, 5=YAW_ERROR, 6=LINK_LOST, 7=TRAVEL_UNVERIFIED
```

Reason 7 means a forward primitive finished its time model with no valid front echo, so the distance was unverified. The brain may estimate a cell for escape, but the observation cannot update the map until an independent sonar anchor confirms the pose. Escape requires separate clear-out confirmation.

#### `TELEMETRY` (0x0C) — 38 Bytes (@ 50 Hz)
```
Offset  Type    Name                    Description
0..3    uint32  t_ms                    Uptime in milliseconds (LE)
4..5    int16   gyro_z                  Scaled yaw rate (0.01 deg/s, LE)
6..7    int16   yaw                     Scaled heading (-18000..18000 centidegrees, LE)
8..9    int16   accel_x                 Scaled acceleration X (milli-g, LE)
10..11  int16   accel_y                 Scaled acceleration Y (milli-g, LE)
12..13  uint16  front_range_mm          Front HC-SR04 sonar range (0xFFFF = invalid, LE)
14..15  uint16  left_range_mm           Left HC-SR04 sonar range in mm (0xFFFF = invalid, LE)
16..17  uint16  right_range_mm          Right HC-SR04 sonar range in mm (0xFFFF = invalid, LE)
18..21  int32   enc_ticks_fl            Front-left wheel encoder ticks (LE, 0 if absent)
22..25  int32   enc_ticks_fr            Front-right wheel encoder ticks (LE, 0 if absent)
26..29  int32   enc_ticks_rl            Rear-left wheel encoder ticks (LE)
30..33  int32   enc_ticks_rr            Rear-right wheel encoder ticks (LE)
34..35  uint16  battery_mv              Pack battery voltage in mV (LE)
36      uint8   state                   0=DISARMED, 1=ARMED, 2=FAULT_LINK, 3=FAULT_SENSOR, 4=FAULT_ESTOP
37      uint8   fault_flags             Bitmask: 0x01=LINK, 0x02=OBSTACLE, 0x04=BATT, 0x08=STALL, 0x10=IMU
```

#### `CELL_OBS` (0x0D) — 9 Bytes
```
Offset  Type    Name                    Description
0..1    int16   cell_x                  Cell coordinate X (LE)
2..3    int16   cell_y                  Cell coordinate Y (LE)
4       uint8   heading                 ARM-relative cardinal index k (0..3), increasing counter-clockwise
5       uint8   walls                   Bitmask: Bit0=Left wall, Bit1=Front wall, Bit2=Right wall,
                                        Bit3=Left UNKNOWN, Bit4=Front UNKNOWN, Bit5=Right UNKNOWN (bits 6..7 reserved 0)
6       uint8   confidence_left         Confidence percentage (0..100)
7       uint8   confidence_front        Confidence percentage (0..100)
8       uint8   confidence_right        Confidence percentage (0..100)
```

`CELL_OBS` is sent once, ~0.2-0.7 s after every `PRIMITIVE_DONE` (turns and `STOP` included). Each side is classified from the **median of up to 12 sonar samples** taken 60 ms apart, ignoring invalid/dropout readings: a wall needs a **majority of the valid readings** within the wall threshold, and a side with **fewer than 3 valid readings is UNKNOWN** (its UNKNOWN bit is set, its wall bit is 0 and its confidence is 0). Old clients that only test bits 0..2 keep working; clients should treat an UNKNOWN side as "no information", not "open". See vector `CELL_OBS_UNKNOWN_SIDE`.

`heading` is `k = nearest_cardinal(wrap(imu_yaw - arm_reference_yaw))`, normalized to `0..3`: 0 is the robot's yaw captured by the last successful ARM from DISARMED, and positive indices advance counter-clockwise (`TURN_L90` adds 1; `TURN_R90` subtracts 1; `TURN_180` adds 2), modulo 4. Quantization chooses the nearest cardinal, with exact half-cardinal ties rounded away from zero in the wrapped signed delta. A fresh DISARMED -> ARM captures a new reference; re-ARM after a recoverable fault retains the existing reference. Firmware reports no maze/world pose. The brain converts this ARM-relative index to its maze cardinal using `maze_heading = (start_heading - k) mod 4` when maze indices run clockwise (`N=0,E=1,S=2,W=3`). The payload remains 9 bytes, but this semantic change is incompatible with clients that interpreted heading as a world cardinal; those clients must update and must not treat an absent/invalid value as north. This contract is v2.2; the frame version byte remains the major version `0x02`.

#### `LOG` (0x0E) — Variable Length
```
Offset  Type    Name                    Description
0       uint8   level                   0=DEBUG, 1=INFO, 2=WARN, 3=ERROR
1..2    uint16  text_length             Length in bytes of UTF-8 string (LE)
3..N    bytes   text                    UTF-8 encoded log string
```

#### `ERROR` (0x0F) — 4 Bytes
```
Offset  Type    Name                    Description
0       uint8   ref_msg_id              Message ID of rejected command
1..2    uint16  ref_seq                 Sequence number of rejected command (LE)
3       uint8   error_code              1=BAD_STATE, 2=INVALID_PARAM, 3=UNSUPPORTED, 4=BUSY, 5=LEASE_EXPIRED
```

#### `SET_GEOMETRY` (0x10) — 4 Bytes (v2.3)
```
Offset  Type    Name                    Description
0..1    uint16  inner_mm                Clear space between the walls of one cell, mm (LE)
2..3    uint16  pitch_mm                Wall-centre to wall-centre distance (inner + wall thickness), mm (LE)
```
Accepted in any state except while a primitive runs (`ERROR(BUSY)`). Out-of-range values
(`inner_mm` 300–600, wall `pitch_mm - inner_mm` 3–50) are refused with `ERROR(INVALID_PARAM)`
and the previous geometry stays. No reply on success. The setting lasts until reboot; the
bridge resends it on every handshake. The reference maze is 350 / 365.

#### `CMD_HORN` (0x11) — 3 Bytes (v2.4)
```
Offset  Type    Name                    Description
0       uint8   on                      1 = sound the horn, 0 = silence it (any non-zero byte means 1)
1..2    uint16  ttl_ms                  Lease: the horn stops by itself after this long (LE). Clamped to 1..1000 ms.
```
Hold-to-sound, like the `CMD_WHEELS` lease: the client sends `on=1` when the button goes
down and again before the lease ends while it is held (apps: every 150 ms with a 400 ms
lease), and `on=0` on release. `on=1` with `ttl_ms=0` means off. A lost release, a dead
client or a dropped link therefore silences the horn within the lease; link loss (TCP close
or a client replacement) silences it at once. The horn is not motion: it is accepted in every
state (DISARMED, ARMED, running primitive, FAULT_*), never touches the motors and never
changes the state. No reply on success; a wrong payload length is `ERROR(INVALID_PARAM)`, and
firmware without a buzzer answers `ERROR(UNSUPPORTED)` (and does not set `CAP_HORN`).
Golden vectors `CMD_HORN_ON` / `CMD_HORN_OFF`.

---

## 4. Golden Test Vectors Cross-Reference

Authoritative binary test vectors are stored in [`vectors.json`](vectors.json). Each vector specifies:
- `name`: Descriptive test case name.
- `msg_id` & `seq`: Header identifiers.
- `payload_hex`: Serialized payload bytes.
- `crc16_bytes_le_hex`: Little-endian CRC16-CCITT-FALSE bytes.
- `pre_cobs_hex`: Raw frame before COBS encoding.
- `wire_hex`: Wire transmission bytes (COBS encoded block + `0x00`).

Both the Python `echomaze_proto` package and future ESP32 C++ firmware codecs are verified against this identical vector suite byte-for-byte.
