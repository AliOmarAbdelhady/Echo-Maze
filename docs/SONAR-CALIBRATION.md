# Per-sensor sonar calibration

The front, left and right HC-SR04 modules must be calibrated independently after they are mounted. The firmware applies

```text
true_mm = scale * raw_mm + offset_mm
```

to each valid echo before the median and Kalman filters. A missing echo remains UNKNOWN; calibration never turns it into a distance.

## Why and limits

The HC-SR04 datasheet specifies a 2–400 cm range, a 10 us trigger, an approximately 15 degree measuring angle and the echo conversion `pulse_us / 58 = cm`. It also asks for a large, smooth target; use a flat wall, not a narrow ruler or chair leg. The same operating range is independently reported in peer-reviewed HC-SR04 filter studies. Sources: [Elecfreaks HC-SR04 datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf), [Multicomp HC-SR04 datasheet](https://www.mouser.com/datasheet/2/813/HCSR04-2307007.pdf), [Al Tahtawi 2018](https://doi.org/10.22146/ijitee.36646), [Setiawan et al. 2023](https://doi.org/10.12928/biste.v5i2.8089).

The linear measured-to-reference fit follows NIST calibration guidance and published HC-SR04 calibration work. Sources: [NIST calibration curves](https://www.itl.nist.gov/div898/handbook/mpc/section3/mpc366.htm), [NIST linear least squares](https://www.itl.nist.gov/div898/handbook/pmd/section1/pmd141.htm), and [Mekanova HC-SR04 linear-regression study](https://jurnal.utu.ac.id/jmekanova/article/viewFile/9333/pdf).

Air temperature changes echo time. A common dry-air approximation is `c = 331.3 + 0.606 T` m/s with `T` in degrees Celsius; the simpler `331 + 0.6 T` form gives about 343 m/s at 20 C. Humidity and pressure also have smaller effects. Record the room temperature with the results and recalibrate if the demo environment is materially different. Sources: [Texas Instruments, Physics of Ultrasound](https://www.ti.com/content/dam/videos/external-videos/en-us/7/3816841626001/6214448537001.mp4/subassets/physics_of_ultrasound_0.pdf), [Cramer, JASA 1993](https://doi.org/10.1121/1.405827).

## Prepare the car

1. Work with the car DISARMED on a level surface. Do not hold it in the air and do not run a motion mode.
2. Fix the left sensor tilt before calibration. A smooth wall that produces no echo cannot be corrected by scale/offset; it stays UNKNOWN.
3. Use a tape measure and a smooth, rigid wall at least about 0.5 m square. Measure from the **front plane of the selected sensor's two metal transducers**, not from the bumper or chassis.
4. Make the sensor face parallel to the wall, so its acoustic axis is perpendicular to it. Keep other objects out of the beam.
5. In `firmware_esp32/include/robot_config.h`, temporarily keep all six `SONAR_*_SCALE/OFFSET_MM` values at `1.0f/0.0f`. For variance intended as a Kalman `R`, also temporarily set `SONAR_KALMAN_ENABLE = false`; otherwise the reported variance is variance after the existing Kalman filter.
6. Build and flash that firmware using the normal owner-controlled procedure. Start only the laptop/car stack you control, on a ROS domain other than 42.

Take 30 topic messages at every reference distance. The tool records `inf` as a dropout, rejects isolated within-distance outliers with a robust median/MAD gate, fits least squares, and reports residuals plus within-distance variance in mm².

Recommended reference distances cover the actual maze decision ranges while staying above the 20 mm minimum:

- Front: 50, 100, 200 and 300 mm.
- Left and right: 75, 100, 150 and 200 mm.

## Capture and fit

Run inside the ROS container after sourcing `environments/setup_ros2.sh`. Replace `<domain>` with the domain used by the stack you started. The commands only subscribe to range topics; they never arm or command the car.

```bash
python3 tools/calibrate_sonars.py --domain-id <domain> --channels front \
  --distances-mm 50,100,200,300 --samples 30 --output-csv logs/calib/sonar_front.csv

python3 tools/calibrate_sonars.py --domain-id <domain> --channels left \
  --distances-mm 75,100,150,200 --samples 30 --output-csv logs/calib/sonar_left.csv

python3 tools/calibrate_sonars.py --domain-id <domain> --channels right \
  --distances-mm 75,100,150,200 --samples 30 --output-csv logs/calib/sonar_right.csv
```

At each prompt, place and measure the wall, wait for the reading to settle, then press Enter. Do not move the car during a batch. If a channel has repeated dropouts, correct its aim, mounting or wiring and repeat; do not fit around missing echoes.

Offline fitting is deterministic and needs no ROS installation:

```bash
python3 tools/calibrate_sonars.py --csv logs/calib/sonar_front.csv --channels front
```

The supplied stationary capture has no reference distances, so it can report variance but cannot fit scale or offset:

```bash
python3 tools/calibrate_sonars.py --csv logs/calib/sonar_stationary_1.csv
```

## Install and verify

1. Review the per-distance residual table. Repeat any channel with large systematic residuals, many rejected samples, or many dropouts. A linear fit cannot repair a tilted sensor or specular no-return geometry.
2. Paste the six printed constants into `robot_config.h`. Restore `SONAR_KALMAN_ENABLE` to its intended setting. The within-distance variance is evidence for that channel's Kalman measurement variance `R`; do not use the fit residual variance as `R`.
3. Run `cd firmware_esp32 && pio test -e native`, then build the ESP32 image with `uv run --with platformio pio run -e esp32dev`. Have the owner flash it.
4. With the car still DISARMED, test withheld distances that were not in the fit: front at 125 and 250 mm; each side at 125 and 175 mm. Collect at least 30 readings at each point. Their mean should match the tape measure within the residual envelope printed by the fit, and `inf` must still appear as no echo.
5. Confirm the side-wall boundary on both sides with a wall just below and just above the classifier threshold, then run one owner-supervised `FWD_CELL` toward a known wall and measure the final sensor-face distance. Do not continue autonomy if a calibrated channel reports a nearer wall as farther away or if UNKNOWN becomes a numeric reading.

Calibration corrects sensor distance only. `SONAR_FRONT_INSET_MM` is chassis geometry (sensor face versus bumper/reference point) and must be measured separately. Once front scale/offset is real-car calibrated, revisit the simulation-only `FWD_SONAR_READING_BIAS_MM` rather than counting the same bias twice.
