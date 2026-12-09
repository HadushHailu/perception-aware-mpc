"""Opt-in acceptance using the same gripper separating planes as the optimizer.

The full convex envelope and 10 mm geometric margin are unchanged. A box plane
that separates every envelope vertex already certifies separation; selecting a
different normal through the hand origin can needlessly reject that certificate.
Legacy controllers and post-release SLSQP behavior remain unchanged.
"""
import numpy as np

from perception_mpc.controllers.joint_directional_mpc import JointDirectionalNMPC


class ConsistentEnvelopeNMPC(JointDirectionalNMPC):
    def gripper_constraints(self, q, mapping):
        if not self.held or not hasattr(self, 'selected_planes'):
            return super().gripper_constraints(q, mapping)
        covered_columns = int(np.count_nonzero(np.any(np.abs(mapping) > 0., axis=0)))
        stage = covered_columns // 7 - 1
        if covered_columns % 7 or not 0 <= stage < self.n:
            raise ValueError('Unsupported gripper integration mapping')
        points, jacobian = map(np.asarray, self.gripper_points_jacobian(q))
        jacobian = jacobian.reshape(points.shape[1], 3, 7)
        values, derivatives = [], []
        for index, obstacle in enumerate(self.scene['obstacles']):
            normal = self.selected_planes[8 * index + 4:8 * index + 7, stage]
            support = self.selected_planes[8 * index + 7, stage]
            center = np.r_[obstacle['position_xy'], self.scene['table']['height'] + obstacle['size'][2] / 2]
            exact_support = normal @ center + np.abs(normal) @ (np.asarray(obstacle['size']) / 2)
            if abs(np.linalg.norm(normal) - 1.) > 1e-8 or abs(exact_support - support) > 1e-10:
                raise ValueError('Invalid unit supporting-plane certificate')
            for vertex, derivative in zip(points.T, jacobian):
                values.append(normal @ vertex - support - self.settings['obstacle_margin_m'])
                derivatives.append(normal @ derivative @ mapping)
        for vertex, derivative in zip(points.T, jacobian):
            values.append(vertex[2] - self.scene['table']['height'] - self.settings['obstacle_margin_m'])
            derivatives.append(derivative[2] @ mapping)
        return values, derivatives
