# SIM_HAL contract pointer

The authoritative firmware and adapter wire contract is maintained in
[`firmware_esp32/SIM_HAL.md`](../../../firmware_esp32/SIM_HAL.md). This file is
only a pointer; do not copy or independently edit packet layouts, rates, clock
semantics, or safety behavior here.

The adapter's configurable `telemetry_rate_hz` defaults to 50 Hz. The firmware
uses a monotonic real-time clock; UDP input does not advance or synchronize it.
