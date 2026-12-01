# Place the robot (`/brain/realign`) — required before every ARM cycle

**Why.** A successful `DISARMED -> ARM` makes the firmware treat the direction the robot faces *right now* as heading
`k = 0` (see `firmware_esp32/MOTION.md`, `protocol/PROTOCOL.md` CELL_OBS). The brain turns `k` into a maze cardinal with
`maze_heading = (start_heading - k) mod 4`, so it must know where the robot physically stands and which way it faces
at that ARM. Before this service the only way to change that was to restart the brain; every later fresh ARM left the
brain faulted ("heading frame reset by fresh DISARMED->ARM").

**What it does.** `ros2 service /brain/realign` (`echomaze_interfaces/srv/Realign`):

| field | meaning |
|---|---|
| `start_row`, `start_col` | cell the robot stands in (row +north, col +east) |
| `start_heading` | direction it faces at the next ARM: 0=N 1=E 2=S 3=W |
| result `success`, `message` | refusal text names the reason |

Accepted **only while the last firmware state seen is `DISARMED`**. Refused (nothing changes) when ARMED / any FAULT /
state unknown, for a heading outside 0..3, or a cell outside the maze. On success the brain stops any navigation,
sets the belief pose and the ARM heading reference, clears the heading-frame fault and the fault reason, and keeps the
learned wall map (walls are world-fixed). `/maze/state` reports `realign_count` and `heading_frame_valid`.

**REST / UI.** `POST /api/brain/realign {"start_row":0,"start_col":0,"start_heading":0}` through the UI bridge:
200 ok · 400 bad cell/heading · 409 brain/UI refuses (not DISARMED) · 503 no ROS brain/service (fail closed) · 504 timeout.
Web app and mobile app show a **PLACE ROBOT** step (row, col, facing) before ARM; it is hidden while ARMED.

**Operator workflow (simulation and real robot).**
1. Put the robot in a start cell, facing a maze cardinal (physically, on the real robot).
2. DISARM if needed. In the app: **PLACE ROBOT** with that cell and facing.
3. **ARM**. The firmware now defines this facing as k = 0, and the brain agrees.
4. Pick ESCAPE / A→B / MANUAL.
Any new DISARM -> ARM cycle needs steps 2-3 again (picking up and moving the robot included).

**Contract / tests.** `tests/contract/test_brain_realign.py`; the `arm_and_wait` fixture realigns before each ARM.
Brain unit tests: `test/test_realign.py`. Fake-ROS contract mode implements the same lifecycle.

## Related brain diagnostics in `/maze/state`
`travel_corrections` (belief corrected from the front-range ruler after a FWD that drove a different number of cells
than commanded; each is also logged at WARN), `travel_unverified` (FWDs the ruler could not judge: no echo or
unstable), `front_check_failures`, `realign_count`, `heading_frame_valid`. An ambiguous ruler (two measurements
disagree) is a FAULT "position uncertain: front-range travel is ambiguous after FWD", never a guess. The per-FWD
cost of the checks is set by `front_check_settle_s` (0.3 s), `front_check_samples`, and can be switched off with
`travel_check_enabled` / `front_check_enabled`.
