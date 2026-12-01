"""
echomaze_brain.core.ml_sensor_model
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Pure Python ML acoustic sensor model evaluator and feature extraction.
Zero third-party dependencies (no numpy, no scipy, no lightgbm, no sklearn).

Evaluates exported LightGBM multiclass models (acoustic_v1.json) for
stationary scan look acoustic likelihood.
"""

from __future__ import annotations

import json
import math
import os
import sys
from typing import Any, Dict, List, Optional, Tuple, Union

from .types import CellObservation

FEATURE_NAMES = [
    "f_mm",
    "l_mm",
    "r_mm",
    "f_blind",
    "l_blind",
    "r_blind",
    "fw_wall_f",
    "fw_wall_l",
    "fw_wall_r",
    "since_age_s",
    "front_samples",
    "front_valid",
    "front_valid_ratio",
    "min_side_mm",
    "side_corridor",
    "side_diff_mm",
]

CLASS_NAMES = ["WALL", "OPEN", "GRAZE"]


def extract_acoustic_features(obs: CellObservation) -> List[float]:
    """
    Extract the 16 acoustic features defined by ml/acoustic/build_dataset.py
    strictly from CellObservation available online to the brain at stationary look time.
    """
    # 1. f_mm: Front sonar distance in mm (float).
    # Brain variable: obs.front_state[1] if obs.front_state[0] == "echo" else 2500.0.
    f_mm_val: Optional[float] = None
    if obs.front_state and obs.front_state[0] == "echo" and obs.front_state[1] is not None:
        f_mm_val = float(obs.front_state[1])

    # 2. l_mm: Left sonar distance in mm (float).
    # Brain variable: obs.side_mm[0] if obs.side_mm[0] is not None else 1500.0.
    l_mm_val: Optional[float] = None
    if obs.side_mm and obs.side_mm[0] is not None:
        l_mm_val = float(obs.side_mm[0])

    # 3. r_mm: Right sonar distance in mm (float).
    # Brain variable: obs.side_mm[1] if obs.side_mm[1] is not None else 1500.0.
    r_mm_val: Optional[float] = None
    if obs.side_mm and obs.side_mm[1] is not None:
        r_mm_val = float(obs.side_mm[1])

    # 4. f_blind: Front sonar blind flag (1.0 = blind/none, 0.0 = valid echo).
    # Brain variable: 1.0 if obs.front_state is None or obs.front_state[0] == "blind" else 0.0.
    f_blind = 1.0 if f_mm_val is None else 0.0

    # 5. l_blind: Left sonar blind flag (1.0 = blind/none, 0.0 = valid echo).
    # Brain variable: 1.0 if obs.side_mm[0] is None else 0.0.
    l_blind = 1.0 if l_mm_val is None else 0.0

    # 6. r_blind: Right sonar blind flag (1.0 = blind/none, 0.0 = valid echo).
    # Brain variable: 1.0 if obs.side_mm[1] is None else 0.0.
    r_blind = 1.0 if r_mm_val is None else 0.0

    f_mm = f_mm_val if f_mm_val is not None else 2500.0
    l_mm = l_mm_val if l_mm_val is not None else 1500.0
    r_mm = r_mm_val if r_mm_val is not None else 1500.0

    # 7-9. fw_wall_f, fw_wall_l, fw_wall_r
    fw_walls = getattr(obs, "fw_walls", None)
    if fw_walls is not None:
        fw_wall_f = 1.0 if (fw_walls & 0x02) else 0.0
        fw_wall_l = 1.0 if (fw_walls & 0x01) else 0.0
        fw_wall_r = 1.0 if (fw_walls & 0x04) else 0.0
    else:
        fw_wall_f = 1.0 if obs.walls.get("F") is True else 0.0
        fw_wall_l = 1.0 if obs.walls.get("L") is True else 0.0
        fw_wall_r = 1.0 if obs.walls.get("R") is True else 0.0

    # 10. since_age_s: Stationary sample window duration (seconds).
    since_age = getattr(obs, "since_age_s", None)
    since_age_s = float(since_age) if since_age is not None else 0.4

    # 11. front_samples: Total front range samples received in window.
    # 12. front_valid: Valid front range samples received in window.
    fs = getattr(obs, "front_samples", None)
    fv = getattr(obs, "front_valid", None)
    if fs is not None:
        front_samples = float(fs)
    else:
        front_samples = 0.0 if f_blind else 8.0

    if fv is not None:
        front_valid = float(fv)
    else:
        front_valid = 0.0 if f_blind else front_samples

    # 13. front_valid_ratio: Ratio of valid samples (front_valid / max(1, front_samples)).
    front_valid_ratio = float(front_valid) / max(1.0, front_samples)

    # 14. min_side_mm: Minimum side range (min(l_mm, r_mm)).
    min_side_mm = min(l_mm, r_mm)

    # 15. side_corridor: Lateral corridor indicator (1.0 if min_side_mm <= 150.0 else 0.0).
    side_corridor = 1.0 if min_side_mm <= 150.0 else 0.0

    # 16. side_diff_mm: Lateral differential (l_mm - r_mm) if both valid else 0.0.
    side_diff_mm = (l_mm - r_mm) if (not l_blind and not r_blind) else 0.0

    return [
        f_mm,
        l_mm,
        r_mm,
        f_blind,
        l_blind,
        r_blind,
        fw_wall_f,
        fw_wall_l,
        fw_wall_r,
        since_age_s,
        front_samples,
        front_valid,
        front_valid_ratio,
        min_side_mm,
        side_corridor,
        side_diff_mm,
    ]


class AcousticTreeEvaluator:
    """
    Evaluates an exported LightGBM multiclass decision tree ensemble in pure Python.
    Supports temperature scaling calibration.
    """

    def __init__(self, model_data: Union[str, Dict[str, Any]]):
        """
        Initialize with either a path to the model JSON file or a pre-loaded dict.
        """
        if isinstance(model_data, str):
            with open(model_data, "r") as f:
                self.model = json.load(f)
        else:
            self.model = model_data

        # Extract metadata
        self.metadata = self.model.get("metadata", {})
        self.feature_names: List[str] = self.metadata.get(
            "feature_names", self.model.get("feature_names", FEATURE_NAMES)
        )
        self.class_names: List[str] = self.metadata.get(
            "class_names", CLASS_NAMES
        )
        self.num_classes: int = self.model.get("num_class", len(self.class_names))

        # Extract calibration parameters
        calib = self.metadata.get("calibration", {})
        self.temperature: float = float(calib.get("temperature", 1.0))
        if self.temperature <= 0.0:
            self.temperature = 1.0

        # Tree structures
        self.trees: List[Dict[str, Any]] = self.model.get("tree_info", [])
        self.num_trees: int = len(self.trees)

    def _eval_tree_node(self, node: Dict[str, Any], features: List[Optional[float]]) -> float:
        """Recursively walk tree to leaf."""
        if "leaf_value" in node:
            return float(node["leaf_value"])

        feat_idx = node["split_feature"]
        val = features[feat_idx] if feat_idx < len(features) else None

        if val is None or math.isnan(val):
            # Missing value routing
            default_left = node.get("default_left", True)
            child = node["left_child"] if default_left else node["right_child"]
            return self._eval_tree_node(child, features)

        threshold = node["threshold"]
        if val <= threshold:
            return self._eval_tree_node(node["left_child"], features)
        else:
            return self._eval_tree_node(node["right_child"], features)

    def compute_logits(self, features: List[Optional[float]]) -> List[float]:
        """Compute raw additive model logits per class."""
        logits = [0.0] * self.num_classes
        for tree in self.trees:
            cls_idx = tree["tree_index"] % self.num_classes
            leaf_val = self._eval_tree_node(tree["tree_structure"], features)
            logits[cls_idx] += leaf_val
        return logits

    def _to_feature_list(self, x: Union[Dict[str, Any], List[Any]]) -> List[Optional[float]]:
        """Map input dict or list into the strict feature order."""
        if isinstance(x, dict):
            features = []
            for fname in self.feature_names:
                v = x.get(fname, None)
                features.append(float(v) if v is not None else None)
            return features
        elif isinstance(x, (list, tuple)):
            features = []
            for v in x:
                features.append(float(v) if v is not None else None)
            return features
        else:
            raise TypeError(f"Expected dict or list for features, got {type(x)}")

    def predict_logits(self, x: Union[Dict[str, Any], List[Any]]) -> List[float]:
        """Returns raw uncalibrated logits."""
        feat_list = self._to_feature_list(x)
        return self.compute_logits(feat_list)

    def predict_proba(
        self,
        x: Union[Dict[str, Any], List[Any]],
        use_calibration: bool = True
    ) -> Dict[str, float]:
        """
        Compute predicted class probabilities.
        Returns dict: {"WALL": p0, "OPEN": p1, "GRAZE": p2}.
        """
        feat_list = self._to_feature_list(x)
        logits = self.compute_logits(feat_list)

        temp = self.temperature if use_calibration else 1.0
        scaled_logits = [z / temp for z in logits]

        # Numerically stable softmax
        max_z = max(scaled_logits)
        exp_z = [math.exp(z - max_z) for z in scaled_logits]
        sum_exp = sum(exp_z)
        probs = [ez / sum_exp for ez in exp_z]

        return {self.class_names[i]: probs[i] for i in range(self.num_classes)}

    def predict_proba_list(
        self,
        x: Union[Dict[str, Any], List[Any]],
        use_calibration: bool = True
    ) -> List[float]:
        """Returns probabilities as a list ordered by class_names."""
        p_dict = self.predict_proba(x, use_calibration=use_calibration)
        return [p_dict[c] for c in self.class_names]

    def predict(self, x: Union[Dict[str, Any], List[Any]]) -> str:
        """Returns the most likely class name."""
        p_dict = self.predict_proba(x)
        return max(p_dict.keys(), key=lambda k: p_dict[k])
