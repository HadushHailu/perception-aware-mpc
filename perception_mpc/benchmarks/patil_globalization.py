"""Bounded geometric sample memory and trust feedback for saved-stage repair.

Points are retained, not old objective gradients. Every model recomputes the
distance gradients and covariance sensitivities. No point outside the recorded
sampling radius can enter a stationarity certificate.
"""
import numpy as np


GLOBALIZATION_SETTINGS = {
    'maximum_points_per_future_pose': 8,
    'maximum_memory_radius_rad': 1e-3,
    'short_step_fraction_threshold': .25,
    'accepted_step_trust_multiplier': 2.,
    'memory_policy': 'nearest_point_per_feature_set_recompute_slopes_prune_on_refinement',
    'certificate_policy': 'all_used_points_inside_recorded_radius_final_radius_unchanged',
}


def trust_after_backtracking(radius, fraction, step_norm, minimum, settings=GLOBALIZATION_SETTINGS):
    if fraction <= settings['short_step_fraction_threshold']:
        return min(radius, max(minimum, settings['accepted_step_trust_multiplier'] * step_norm))
    return radius


class BranchPointMemory:
    """One nearest public predicted state per feature set and future pose."""
    def __init__(self, count, nu, settings=GLOBALIZATION_SETTINGS):
        self.nu = nu
        self.settings = dict(settings)
        self.points = [{} for _ in range(count)]

    def distance(self, first, second):
        return float(np.max(abs(np.asarray(first)[:self.nu] - np.asarray(second)[:self.nu])))

    def prune(self, centers, radius):
        for k, center in enumerate(centers):
            valid = [(key, state) for key, state in self.points[k].items()
                     if self.distance(state, center) <= radius + 1e-12]
            valid.sort(key=lambda pair: (self.distance(pair[1], center), repr(pair[0])))
            self.points[k] = dict(valid[:self.settings['maximum_points_per_future_pose']])

    def observe(self, states, features, centers, represented=None):
        added = 0
        for k, (state, key, center) in enumerate(zip(states, features, centers)):
            if represented is not None and key in represented[k]:
                continue
            distance = self.distance(state, center)
            if distance > self.settings['maximum_memory_radius_rad'] + 1e-12:
                continue
            old = self.points[k].get(key)
            if old is None or distance < self.distance(old, center):
                self.points[k][key] = np.asarray(state).copy()
                added += int(old is None)
        self.prune(centers, self.settings['maximum_memory_radius_rad'])
        return added

    def required_radius(self, centers):
        return max((self.distance(state, center) for center, points in zip(centers, self.points)
                    for state in points.values()), default=0.)

    def samples(self, index, center, radius):
        return [state for state in self.points[index].values()
                if self.distance(state, center) <= radius + 1e-12]
