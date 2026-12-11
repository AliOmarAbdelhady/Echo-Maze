# Machine-learning experiments: what was tried and why it was removed

Removed 2026-12-09. The full code, data and models are in git history (`git show dd35bf7:ml/...`,
restore with `git checkout dd35bf7 -- ml`).

The brain ran **with every model switched off** in all scan, escape and go-to-cell runs
(`ml_acoustic_weight` default `0.0`, `ml_completion_shadow` default `false`, no launch script enabled them).
Removing the code does not change the robot's behaviour; it removes ~460 lines from the brain, 11 MB of
data/models, and a source of flaky tests.

## 1. Acoustic wall model (LightGBM, `ml/acoustic`)

Classified a stationary look as WALL / OPEN / GRAZE to feed the Markov localizer.

| metric | hand rules | model |
|---|---:|---:|
| accuracy (held-out looks) | 97.06 % | 97.25 % |
| GRAZE recall / precision | 0 % | 47 % / 43 % (only 128 GRAZE examples in 11,638) |
| Markov re-localisation top-1, all seeds (193 steps) | 88.1 % | 89.1 % |
| mean rank of the true cell (lower is better) | **3.66** | 4.54 |

Training data came only from the Gazebo simulator. A sim-trained sonar model is exactly where the reality
gap is largest (angle of incidence, surface material and specular reflection are idealised in simulation).

## 2. Maze-completion prior (LightGBM, `ml/completion`)

Predicted P(open) for unknown edges during a scan. Ran as a shadow: logged, never read back.
Held-out AUC 0.72; it missed its own exit criterion (AUC > 0.80, Brier < 0.17).

## 3. Information-gain frontier choice (`ml/frontier`)

Tested whether the completion prior could choose the next frontier better than nearest-frontier.
On 512 paired mazes every information-gain arm was **worse** than the existing rule:

| arm | moves / maze | Δ vs baseline (CI95) |
|---|---:|---|
| baseline (nearest frontier) | **127.9** | — |
| ig + learned prior | 136.0 | +8.1 [+7.2, +9.1] |
| ig + uniform prior | 135.4 | +7.4 [+6.5, +8.4] |

## What does help instead

The learning that helps a cheap HC-SR04 is fitting a few parameters to **real** measurements:
per-sensor linear calibration (`tools/calibrate_sonars.py`) and measured noise variance as the Kalman R
(`docs/SONAR-CALIBRATION.md`, `docs/KALMAN-FILTER.md`). Probabilistic Robotics makes the same point for sonar
beam models: learn the model's parameters from real data.

If ML is revisited, first record hundreds of **real-car** labelled looks, then show a gain over the rules on
held-out real data before wiring anything into the brain.

Sources: Google, *Rules of Machine Learning*, Rule #1
(https://developers.google.com/machine-learning/guides/rules-of-ml/); E. Yan, *The First Rule of ML*
(https://eugeneyan.com/writing/first-rule-of-ml/); *The Reality Gap in Robotics* (arXiv 2510.20808);
CDSR 2023, low-cost ultrasonic sensor characterisation for simulation
(https://avestia.com/CDSR2023_Proceedings/files/paper/CDSR_202.pdf); P. Abbeel, beam sensor model lecture
(https://www.cs.berkeley.edu/~pabbeel/cs287-fa13/slides/BeamSensorModel.pdf).
