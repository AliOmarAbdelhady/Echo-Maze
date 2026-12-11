# HC-SR04 signal-path and native watchdog review

This review covers the path from the three physical HC-SR04 modules to wall classification, plus the native-simulator watchdog regression investigated alongside it. It does not replace the installed-sensor procedure in [SONAR-CALIBRATION.md](SONAR-CALIBRATION.md).

## Watchdog evidence

The intermittent 350 ms test failure predates the sonar/calibration work. I built committed HEAD (`dd35bf7`) in an isolated worktree and ran the watchdog and RECENTRE-stop tests five times there and five times on the then-current shared tree, under the same host load (load averages approximately 0.83/0.97/1.07):

| Build | Watchdog, 50 trials per run | RECENTRE STOP |
|---|---:|---:|
| Committed HEAD | 3 failures / 5 runs (trials 46, 36, 41); two passes max 348.03 and 338.91 ms | 5/5 passed, 6.2–43.4 ms |
| Shared tree before fix | 4 failures / 5 runs (trials 43, 31, 31, 43); one pass max 328.00 ms | 5/5 passed, 6.4–31.2 ms |

The mock plant sent and received at the same nominal 100 Hz but consumed only one motor datagram per iteration. Normal scheduler jitter therefore accumulated an unbounded UDP queue; late watchdog trials observed old non-zero PWM even after the simulator had emitted zero. The polling assertion also judged when the pytest thread next ran, rather than when the receiver got zero. Independently, `main_sim.cpp` published motor output immediately before the state-machine tick, leaking one pre-watchdog command for one control cycle.

The fix drains every queued motor datagram on each plant iteration, records the zero datagram's monotonic receive time in the receiver thread, and publishes native-simulator output after the safety tick. It does not change the 200 ms firmware watchdog or the 350 ms assertion. A burst regression (64 non-zero packets followed by zero) fails with the former one-packet-per-loop harness and now proves that the latest command is visible promptly. After the fix, five more 50-trial runs all passed with maximum cutoff 225.20–227.90 ms; RECENTRE STOP passed all five at 10.7–21.3 ms.

The full black-box run exposed a separate deterministic harness collision: its incrementing fixture ports eventually reached 8080, where the bridge client connected to an unrelated service instead of that fixture's native simulator. Test ports are now kernel-assigned loopback ports. The subsequent full run passed 40 tests with one pre-existing expected xfail.

## Sonar path comparison

| Stage | EchoMaze implementation | Reference comparison and result |
|---|---|---|
| Electrical input | Each 5 V ECHO uses a 1 kΩ/2 kΩ divider, nominally 3.33 V. | ESP32 input absolute maximum is 3.6 V, so the divider is required and is retained. Its 667 Ω Thevenin resistance against the ESP32's approximately 2 pF input capacitance is nanosecond-scale, not a meaningful microsecond echo-width scale error; wiring/module/temperature effects still belong in per-sensor calibration. Measure the real divider tap before operation. |
| Trigger | GPIO low 2 µs, high 10 µs, then low. | Matches both HC-SR04 datasheets and NewPing's trigger sequence. |
| Capture | One sensor is active; a GPIO CHANGE ISR timestamps rising/falling edges with `esp_timer_get_time()`. Main-loop work remains non-blocking. | ESP-IDF documents `esp_timer_get_time()` as lock-free and callable from tasks and ISRs with 1 µs resolution. RMT can provide hardware edge capture and glitch filtering, but a migration would not improve the specified 1 µs HC-SR04 conversion resolution without real evidence of ISR loss. |
| Timeout/range | 25 ms echo timeout; accepted raw range 20–4000 mm; pulse width converts with `pulse_us * 10 / 58`. | The datasheets specify 2–400 cm and `pulse_us / 58 = cm`; 25 ms is slightly short of a nominal 4 m return (~23.2 ms) while leaving scheduling margin. No change. NewPing similarly bounds echo wait from configured maximum distance. |
| Multi-sensor schedule | Only one transducer is active, in F/L/R or forward-priority F/L/F/R order. | Sequential firing matches NewPing's multi-sensor example. A real defect allowed a short successful echo plus 30 ms to trigger the next sensor only ~40 ms later. Both HC-SR04 datasheets recommend a measurement cycle longer than 60 ms. The scheduler now enforces at least 60 ms from one array trigger to the next, independent of echo duration: 180 ms normal full scan and 120 ms front-to-front in priority mode. |
| Calibration | A valid raw echo is corrected independently as `true_mm = scale * raw_mm + offset_mm`. | The hook is after pulse conversion but before `SonarChannel::addSample`, so it precedes median and Kalman stages. Invalid/no-echo bypasses calibration and remains invalid. Identity coefficients preserve uncalibrated behavior. |
| Robust filtering | A three-sample median rejects isolated spikes; after two misses, the next valid echo reseeds stale history. A scalar Kalman stage is used only while static; forward control bypasses it to avoid stop latency. | NewPing's `ping_median()` also excludes no-echo samples. EchoMaze additionally propagates missing measurements into Kalman covariance and never fabricates an echo. Published HC-SR04 Kalman gains/variances are installation-specific, so the calibration tool reports per-channel variance rather than copying paper constants. |
| Observation sampling | A settled wall observation takes up to 12 reads and needs 5 valid samples per side. | Reads had been spaced 60 ms even though a side channel updates only every 180 ms, counting the same cached value up to three times. Sampling is now 180 ms so evidence is independent at the physical channel cadence. |
| Classification | Valid near echoes become WALL, valid far echoes OPEN, flank grazes UNKNOWN. | The accumulated observation already treated too few valid echoes as UNKNOWN, but the public one-shot classifier silently treated an invalid echo like OPEN. It now sets the per-side UNKNOWN bit. No echo is never OPEN. |

The array deliberately remains GPIO-ISR based instead of adopting RMT: the ISR does only two timestamp operations, the driver is non-blocking, native timing tests cover sequential behavior, and no captured trace shows missed edges. RMT is the next justified step only if oscilloscope/logic-analyser comparison demonstrates ISR latency or false edges on the installed car.

## Sources reviewed

- HC-SR04 timing, range, beam and >60 ms cycle: [Elecfreaks datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf), [Multicomp HC-SR04 datasheet](https://www.mouser.com/datasheet/2/813/HCSR04-2307007.pdf).
- Reference driver and multi-sensor sequencing: [NewPing implementation](https://github.com/microflo/NewPing/blob/master/NewPing.cpp), [maintained NewPing header/examples](https://github.com/eduherminio/NewPing/tree/master/examples).
- ESP32 timestamp/capture alternatives: [ESP-IDF high-resolution timer](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32/api-reference/system/esp_timer.html), [ESP-IDF RMT](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/rmt.html), [ESP-IDF HC-SR04 example driver](https://github.com/vgerwen/hcsr04).
- ESP32 voltage limits/input capacitance: [ESP32 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf).
- Filter behavior and setup-specific noise: [Al Tahtawi 2018](https://doi.org/10.22146/ijitee.36646), [Setiawan et al. 2023](https://doi.org/10.12928/biste.v5i2.8089).

## Required installed-car verification

Do not infer this from simulation. With motors disabled and the car stationary, use a logic analyser or oscilloscope to verify: each TRIG high pulse is about 10 µs; consecutive triggers across all three modules are at least 60 ms apart; each divided ECHO high level is below 3.6 V; and ECHO width agrees with a perpendicular flat wall. Then run the per-sensor calibration procedure, reflash, check withheld distances, and perform the documented slow FWD_CELL stop check with an operator ready to E-STOP.

## Offline validation snapshot

The firmware-focused results are: native unit tests 119/119; Python calibration tests 4/4; native-simulator black-box tests 40 passed with 1 expected xfail; five repeated post-fix watchdog runs (250 cutoff trials) and five RECENTRE STOP runs all passed; `native_sim` and `esp32dev` builds succeeded. No live-car command or flash was performed.

`maze_stress.py` is a pure brain benchmark, so none of the firmware changes in this review can affect its result. The first fresh shared-tree 300-maze snapshot was SCAN 178/300, A_TO_B 296/300, ESCAPE 297/300 and DEMO 280/300. Concurrent brain work changed during this review; the final snapshot was 300/300 for all four modes, and the final 1000-maze snapshot was SCAN 998/1000, A_TO_B 1000/1000, ESCAPE 1000/1000 and DEMO 999/1000, with zero reported collisions/map-error categories; SCAN's two failures were `Markov recovery unresolved after 6 steps`. These before/after numbers describe the shared brain tree, not an effect of sonar firmware.

The required domain-81 brain suite completed with 1174 passed and 7 failed. One failure was a fixed test port (5699) colliding with another concurrent suite; the other six were existing/current border-exit expectations in `test_r19_fixes.py` and `test_r34_pose_axes.py`, reproduced 6/6 in isolation. This task did not edit the brain code or those tests.
