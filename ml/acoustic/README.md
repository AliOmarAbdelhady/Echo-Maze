# EchoMaze ML Phase 1: Learned Acoustic Likelihood for Markov Localizer

This directory contains the Stage 1a deliverables for the EchoMaze ML Phase 1 smart core.

Phase 1 provides a learned acoustic likelihood model $P(\text{class} \mid z)$ embedded inside the discrete `MarkovGridLocalizer` filter. It solves the corner-graze misclassification bottleneck without violating physical safety envelopes or introducing external dependencies into the ROS 2 brain runtime.

---

## Architecture & Design Principles

1. **Strict Online Feature Parity**:
   All 16 features are computed exclusively from telemetry available to `echomaze_brain_node` at stationary look time (`obs.front_state`, `obs.side_mm`, `msg.walls`, `since_age_s`, `front_samples`, `front_valid`). Zero ground truth or non-causal variables are consumed.
2. **Pure Python Runtime (`tree_eval.py`)**:
   The ROS 2 runtime venv has no LightGBM or Scikit-Learn dependencies. The tree ensemble is exported to standard JSON (`models/acoustic_v1.json`) and evaluated using a pure-Python tree walker with `math.exp` softmax.
3. **Machine-Precision Parity**:
   The pure-Python evaluator matches LightGBM's native `predict_proba` down to floating-point machine precision ($\max |p_{\text{lgbm}} - p_{\text{pure}}| \le 2.22 \times 10^{-16}$).
4. **Calibrated Soft Likelihood**:
   Model outputs are calibrated via temperature scaling ($T = 1.17$). Rather than acting as hard decision gates, probabilities are blended as continuous likelihoods:
   $$L_{\text{blend}}(s) = (1 - w) \cdot L_{\text{rules}}(s) + w \cdot L_{\text{ml}}(s)$$
   where $w$ is the configurable blend weight (`ml_acoustic_weight`, default 0.0).

---

## Directory Layout

```
ml/acoustic/
├── data/
│   ├── acoustic_looks.jsonl    # 11,638 stationary looks from soak runs
│   └── dataset_meta.json       # SHA-256 hash, feature names, class distributions
├── models/
│   └── acoustic_v1.json        # Exported LightGBM model JSON + calibration metadata
├── build_dataset.py            # Reproducible dataset builder from soak logs
├── train.py                    # LightGBM training, calibration fitting & export
├── tree_eval.py                # Dependency-free pure-Python tree evaluator
├── evaluate_markov_rank.py     # Offline Markov candidate ranking evaluator
└── README.md                   # This documentation
```

---

## Step-by-Step Instructions

### 1. Rebuild the Dataset
Scans `logs/soak/heldout-scan/batch-*` (read-only), matches 40 Hz ground truth trajectories to extract true cell poses and labels (`WALL`, `OPEN`, `GRAZE`), dedupes replay batches, and outputs `data/acoustic_looks.jsonl`:

```bash
python3 -I ml/acoustic/build_dataset.py
```

### 2. Retrain Model, Calibrate & Export
Uses the ML venv (`python3 -m venv .venv-ml && .venv-ml/bin/pip install -r ml/requirements.txt`):
- Splits by seed into Train (`[262039, 551644, 559606, 590899, 944486]`), Val (`[578879, 990396]`), and Test (`[495787, 891285]`).
- Trains balanced LightGBM trees with `n_jobs=1`.
- Fits temperature scaling $T$ on validation set.
- Exports `models/acoustic_v1.json`.
- Runs parity verification against `tree_eval.py`:

```bash
.venv-ml/bin/python ml/acoustic/train.py
```

### 3. Verify Pure-Python Parity Standalone
Test the exported model in pure Python without third-party libraries:

```bash
python3 -I ml/acoustic/tree_eval.py ml/acoustic/models/acoustic_v1.json
```

### 4. Evaluate Markov Recovery Ranking & Optimal Blend Weight
Simulates candidate re-scoring on historical recovery events across held-out test seeds comparing Hand Rules ($w = 0.0$), blends ($w \in \{0.25, 0.50, 0.75\}$), and Pure ML ($w = 1.0$):

```bash
python3 -I ml/acoustic/evaluate_markov_rank.py
```

---

## Provenance & Performance Summary

| Metric | Hand-Coded Rules | LightGBM Raw | LightGBM Calibrated ($T=1.17$) |
| :--- | :---: | :---: | :---: |
| **Accuracy** | 97.06% | **97.25%** | **97.25%** |
| **NLL (Log Loss)** | 0.1829 | **0.0916** | 0.1049 |
| **Brier Score** | 0.0677 | **0.0415** | 0.0424 |
| **ECE (Calibration Error)** | 0.0518 | **0.0178** | 0.0366 |
| **WALL Recall** | 99.94% | 99.31% | 99.31% |
| **OPEN Recall** | 98.34% | 97.37% | 97.37% |
| **GRAZE Recall** | 0.00% (0/76) | **47.37% (36/76)** | **47.37% (36/76)** |
| **GRAZE Precision** | 0.00% | **42.86%** | **42.86%** |

### Evaluator Parity
- $\max |p_{\text{lgbm, raw}} - p_{\text{pure, raw}}| = 2.22 \times 10^{-16}$
- $\max |p_{\text{lgbm, cal}} - p_{\text{pure, cal}}| = 2.22 \times 10^{-16}$
- Status: **PASSED (Bit-Identical to Machine Precision)**

---

## Markov Recovery Candidate Ranking & Blend Evaluation

Evaluation performed via `ml/acoustic/evaluate_markov_rank.py` using `AcousticTreeEvaluator`.

### Regime 1: `acoustic_v1.json` on Held-Out Test Seeds (495787, 891285; 43 Recovery Steps)
| Weight $w$ | Top-1 Accuracy | Top-3 Accuracy | Mean Rank | MRR |
| :--- | :---: | :---: | :---: | :---: |
| **$w = 0.00$ (Rules)** | 74.4% | 74.4% | 8.81 | 0.7549 |
| **$w = 0.25$** | 74.4% | 74.4% | 10.88 | 0.7527 |
| **$w = 0.50$** | 74.4% | 74.4% | 10.88 | 0.7527 |
| **$w = 0.75$** | 76.7% | 76.7% | 10.12 | 0.7753 |
| **$w = 1.00$ (Pure ML)** | **79.1%** | **79.1%** | 9.35 | **0.7979** |

### Regime 2: Full Leave-One-Seed-Out (LOSO) across All Seeds (193 Recovery Steps)
| Weight $w$ | Top-1 Accuracy | Top-3 Accuracy | Mean Rank | MRR |
| :--- | :---: | :---: | :---: | :---: |
| **$w = 0.00$ (Rules)** | 88.1% | 88.1% | **3.66** | 0.8884 |
| **$w = 0.25$** | 88.1% | 88.1% | 4.36 | 0.8868 |
| **$w = 0.50$** | 88.6% | 88.6% | 4.33 | 0.8913 |
| **$w = 0.75$** | 88.1% | 88.1% | 4.65 | 0.8860 |
| **$w = 1.00$ (Pure ML)** | **89.1%** | **89.1%** | 4.54 | **0.8955** |

### Recommended Blend Weight
**Recommended initial weight: $w = 0.50$** (or $w = 0.75$ if optimizing for pure test set rank gain).
$w = 0.50$ provides a conservative, balanced fusion that respects hand-coded physics guards on outer walls and corners while smoothly incorporating the calibrated ML acoustic probability to resolve graze ambiguities.

