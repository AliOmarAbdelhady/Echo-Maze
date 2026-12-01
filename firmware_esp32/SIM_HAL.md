# EchoMaze native_sim HAL socket contract

**Authority:** This is the single authoritative SIM_HAL contract for the
`native_sim` firmware and the `echomaze_sim` adapter. The adapter's copy at
`ros2_ws/src/echomaze_sim/SIM_HAL.md` describes the same wire layout, but its
telemetry rate (50 Hz) differs from the previous version of this firmware doc
(100 Hz). The implementation and adapter parameter default are 50 Hz; the
previous 100 Hz input claim and lock-step clock claim here were inaccurate.

## Transport

- UDP over IPv4 loopback (`127.0.0.1`).
- Firmware binds to `127.0.0.1:6000` by default. `native_sim` accepts optional
  arguments `[tcp_port] [udp_port]`; defaults are TCP 5000 and UDP 6000.
- The adapter sends sensor datagrams to UDP 6000. Firmware records the source
  UDP port from the latest valid-sized datagram and returns motor datagrams to
  that port. The adapter defaults to source port 6001 and falls back to an OS
  ephemeral port if 6001 is occupied.
- Input datagrams are sent at 50 Hz by default (configurable in the adapter).
  Firmware polls the socket from its 100 Hz main loop and sends motor output
  datagrams at that loop cadence after it has learned the peer port.
- The native simulator uses a monotonic real-time clock. Incoming UDP packets
  do not advance simulation time or synchronize the firmware clock.

## Simulator to firmware: sensor datagram

Each datagram is 20 bytes (legacy) or 24 bytes (current), packed little-endian as `<hhhhhHii` + optional `I`:

| Offset | Type | Field | Unit / meaning |
|---:|---|---|---|
| 0 | `int16` | `front_mm` | Front sonar distance in mm; valid if `0 < value < 4000`; otherwise timeout/dropout |
| 2 | `int16` | `left_mm` | Left sonar distance in mm; same validity rule |
| 4 | `int16` | `right_mm` | Right sonar distance in mm; same validity rule |
| 6 | `int16` | `heading_cdeg` | Yaw in centidegrees |
| 8 | `int16` | `gyro_z` | Yaw rate in centidegrees/second |
| 10 | `uint16` | `vbat_mv` | Battery voltage in millivolts |
| 12 | `int32` | `ticks_l` | Cumulative left encoder ticks (baseline robot has no encoders) |
| 16 | `int32` | `ticks_r` | Cumulative right encoder ticks (baseline robot has no encoders) |
| 20 | `uint32` | `front_gen` | optional (24-byte datagram): front sample generation, increments only when the adapter produced a NEW valid front measurement |

A sonar value of `-1` is encoded as `0xffff` and is exposed as invalid to the
firmware. Datagrams of at least 20 bytes are consumed. With `front_gen` (24 bytes) the firmware HAL generation and timestamp (firmware clock) advance only when `front_gen` changes, like the real sensor, so a frozen-but-valid sonar is observable by the freshness check. A 20-byte datagram has no generation information: every datagram counts as a new sample and a warning is logged once. Input numeric values are little-endian two's-complement,
except the unsigned battery voltage.

## Firmware to simulator: motor datagram

Each datagram is 5 bytes, packed little-endian as `<hhB` (the adapter also accepts the legacy 4-byte `<hh`):

| Offset | Type | Field | Unit / meaning |
|---:|---|---|---|
| 0 | `int16` | `pwm_l` | Left motor command, signed PWM in `-255..255` |
| 2 | `int16` | `pwm_r` | Right motor command, signed PWM in `-255..255` |
| 4 | `uint8` | `flags` | bit0 = front-sonar priority (`IRange::setFrontPriority`: the real F-L-F-R schedule while a forward move runs, incl. the start-up standstill); other bits 0 |

Positive and negative signs select direction; zero requests stop. The simulator
HAL forwards the state machine's commanded PWM without physical motor dynamics.
Those dynamics belong to the simulator adapter / physics model.

## Safety thresholds

The HAL transports readings without applying safety thresholds. Firmware policy
uses a 7.2 V battery warning threshold, 7.0 V cutoff, and 7.2 V recovery
threshold; battery cutoff stops motors and disallows ARM until recovery. The
front sonar obstacle policy and link watchdog are defined by firmware control
and protocol behavior, not by this UDP transport.
