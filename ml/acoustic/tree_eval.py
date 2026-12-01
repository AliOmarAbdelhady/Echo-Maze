#!/usr/bin/env python3
"""
EchoMaze ML Phase 1 - Pure Python Acoustic Tree Evaluator
Path: ml/acoustic/tree_eval.py

Dependency-free tree evaluator for LightGBM multiclass models exported via dump_model().
Requires ONLY standard library (math, json, os, sys).
Zero third-party dependencies (no numpy, no scipy, no lightgbm, no sklearn).

Designed for direct drop-in into ROS 2 echomaze_brain node (Stage 1b).
"""

import math
import json
import os
import sys
from typing import Dict, List, Optional, Tuple, Union, Any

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
            "feature_names", self.model.get("feature_names", [])
        )
        self.class_names: List[str] = self.metadata.get(
            "class_names", ["WALL", "OPEN", "GRAZE"]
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


def run_self_test(model_path: str):
    """Sanity test loading the model and evaluating a sample vector."""
    print(f"Loading {model_path} with AcousticTreeEvaluator...")
    evaluator = AcousticTreeEvaluator(model_path)
    print(f"Model loaded successfully:")
    print(f"  Classes: {evaluator.class_names}")
    print(f"  Features ({len(evaluator.feature_names)}): {evaluator.feature_names}")
    print(f"  Trees count: {evaluator.num_trees}")
    print(f"  Temperature: {evaluator.temperature:.4f}")

    dummy_input = {
        "f_mm": 61.0,
        "l_mm": 100.0,
        "r_mm": 100.0,
        "f_blind": 0.0,
        "l_blind": 0.0,
        "r_blind": 0.0,
        "fw_wall_f": 1.0,
        "fw_wall_l": 1.0,
        "fw_wall_r": 1.0,
        "since_age_s": 0.4,
        "front_samples": 8.0,
        "front_valid": 8.0,
        "front_valid_ratio": 1.0,
        "min_side_mm": 100.0,
        "side_corridor": 1.0,
        "side_diff_mm": 0.0,
    }
    p = evaluator.predict_proba(dummy_input)
    print(f"Sample prediction (head-on wall): {p} -> {evaluator.predict(dummy_input)}")
    return True


if __name__ == "__main__":
    if len(sys.argv) > 1:
        run_self_test(sys.argv[1])
    else:
        default_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", "acoustic_v1.json")
        if os.path.exists(default_path):
            run_self_test(default_path)
        else:
            print(f"Usage: python -I tree_eval.py <path_to_acoustic_v1.json>")
