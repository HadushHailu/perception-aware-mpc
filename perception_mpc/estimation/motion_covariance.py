"""Empirical tool-motion error second moments, fitted without object truth.

Tables are conditional on supported horizon and planned displacement magnitude.
Bias is retained in the second moment; this module does not correct the mean.
Calibration quantiles are descriptive, not finite-sample safety guarantees for
the correlated trajectory samples used by the diagnostic.
"""
import copy

import numpy as np
from scipy.stats import chi2

from perception_mpc.estimation.uncertainty import symmetric_psd


class MotionErrorCovariance:
    def __init__(self, tables, displacement_edges_m):
        self.tables = copy.deepcopy(tables)
        self.edges = np.asarray(displacement_edges_m, dtype=float)
        if (self.edges.ndim != 1 or not np.isfinite(self.edges).all()
                or np.any(self.edges <= 0) or np.any(np.diff(self.edges) <= 0)):
            raise ValueError("Displacement edges must be finite, positive and increasing")

    def bin_index(self, displacement_m):
        if not np.isfinite(displacement_m) or displacement_m < 0:
            raise ValueError("Displacement must be finite and nonnegative")
        return int(np.searchsorted(self.edges, displacement_m, side="right"))

    def table(self, horizon):
        for table in self.tables:
            if np.isclose(table["horizon_s"], horizon, atol=1e-9, rtol=0):
                return table
        raise ValueError(f"Unsupported motion covariance horizon: {horizon}")

    @classmethod
    def fit(cls, rows, horizons, edges, floor_std_m, min_samples):
        if not np.isfinite(floor_std_m) or floor_std_m <= 0 or min_samples < 1:
            raise ValueError("Positive covariance floor and sample count required")
        model = cls([], edges)
        for horizon in horizons:
            if not np.isfinite(horizon) or horizon <= 0:
                raise ValueError("Fitted horizons must be positive and finite")
            group = [r for r in rows if np.isclose(r["horizon_s"], horizon)]
            if len(group) < min_samples:
                raise ValueError("Insufficient horizon samples")
            def entry(samples):
                errors = np.asarray([r["error_local_m"] for r in samples])
                if errors.shape != (len(samples), 3) or not np.isfinite(errors).all():
                    raise ValueError("Motion errors must be finite three-vectors")
                second = errors.T @ errors / len(errors) + floor_std_m**2*np.eye(3)
                return {"second_moment_m2": symmetric_psd(second).tolist(),
                        "fit_samples": len(samples), "fit_bias_local_m": errors.mean(axis=0).tolist(),
                        "scale": 1., "calibration_samples": 0}
            pooled = entry(group)
            bins = []
            for index in range(len(model.edges)+1):
                selected = [r for r in group if model.bin_index(r["planned_displacement_m"]) == index]
                bins.append(entry(selected) if len(selected) >= min_samples else None)
            model.tables.append({"horizon_s": float(horizon), "pooled": pooled, "bins": bins})
        return model

    def calibrate(self, rows, coverage=.95, min_samples=40):
        """Use a separate calibration split; never call this on validation rows."""
        if not 0 < coverage < 1 or min_samples < 1:
            raise ValueError("Invalid calibration coverage or sample count")
        threshold = float(chi2.ppf(coverage, 3))
        for table in self.tables:
            group = [r for r in rows if np.isclose(r["horizon_s"], table["horizon_s"])]
            def scale(entry, samples):
                if len(samples) < min_samples:
                    raise ValueError("Insufficient calibration samples")
                matrix = np.asarray(entry["second_moment_m2"])
                scores = [np.asarray(r["error_local_m"]) @ np.linalg.solve(matrix, r["error_local_m"]) for r in samples]
                entry["scale"] = max(1., float(np.quantile(scores, coverage, method="higher"))/threshold)
                entry["calibration_samples"] = len(samples)
            scale(table["pooled"], group)
            for index, entry in enumerate(table["bins"]):
                if entry is None:
                    continue
                selected = [r for r in group if self.bin_index(r["planned_displacement_m"]) == index]
                if len(selected) < min_samples:
                    # Entire bin falls back to the independently calibrated
                    # pooled shape, rather than mixing an unrelated scale.
                    table["bins"][index] = None
                else:
                    scale(entry, selected)

    def covariance(self, horizon, planned_displacement_world, current_rotation):
        if not np.isfinite(horizon) or horizon < 0:
            raise ValueError("Horizon must be finite and nonnegative")
        if horizon == 0:
            return np.zeros((3, 3))
        table = self.table(horizon)
        index = self.bin_index(float(np.linalg.norm(planned_displacement_world)))
        entry = table["bins"][index] or table["pooled"]
        local = np.asarray(entry["second_moment_m2"])*entry["scale"]
        return symmetric_psd(current_rotation @ local @ current_rotation.T)

    def to_dict(self):
        return {"displacement_edges_m": self.edges.tolist(), "tables": copy.deepcopy(self.tables),
                "interpretation": "uncentered tool-position error second moment; empirical scale; no safety guarantee"}

    @classmethod
    def from_dict(cls, value):
        return cls(value["tables"], value["displacement_edges_m"])
