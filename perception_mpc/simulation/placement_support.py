"""Known nominal support geometry; dynamic support truth is evaluator-only."""
import numpy as np


def support_height(scene):
    support = scene.get('placement_support')
    return scene['table']['height'] + (support['size'][2] if support else 0.)


def stack_score(model, data, scene, task):
    """Conservative final stack check, including real payload/support contact."""
    support = scene['placement_support']
    base, obj = model.body('placement_support').id, model.body('object').id
    rotation = data.xmat[base].reshape(3, 3)
    local = rotation.T @ (data.xpos[obj] - data.xpos[base])
    extent = np.abs(rotation.T @ data.xmat[obj].reshape(3, 3)) @ (np.array(scene['object']['size']) / 2)
    footprint = bool(np.all(np.abs(local[:2]) + extent[:2] <= np.array(support['size'][:2]) / 2))
    dz = abs(float(local[2] - support['size'][2] / 2 - extent[2]))
    displacement = float(np.linalg.norm(data.xpos[base][:2] - support['position_xy']))
    tilt = float(np.arccos(np.clip(rotation[2, 2], -1., 1.)))
    dof = model.jnt_dofadr[model.joint('placement_support_free').id]
    linear = float(np.linalg.norm(data.qvel[dof:dof + 3]))
    angular = float(np.linalg.norm(data.qvel[dof + 3:dof + 6]))
    contact = any({int(model.geom_bodyid[c.geom1]), int(model.geom_bodyid[c.geom2])} == {base, obj}
                  and c.dist <= .0005 for c in data.contact)
    obj_dof = model.jnt_dofadr[model.joint('object_free').id]
    payload_linear = float(np.linalg.norm(data.qvel[obj_dof:obj_dof+3]))
    payload_angular = float(np.linalg.norm(data.qvel[obj_dof+3:obj_dof+6]))
    passed = bool(payload_linear <= task['settled_linear_speed_m_s']
                  and payload_angular <= task['settled_angular_speed_rad_s'] and footprint and contact and dz <= task['placement_tolerance_z_m']
                  and displacement <= .005 and tilt <= np.deg2rad(3)
                  and linear <= task['settled_linear_speed_m_s']
                  and angular <= task['settled_angular_speed_rad_s'])
    return dict(passed=passed, footprint_inside_support=footprint, payload_support_contact=contact,
                support_relative_height_error_m=dz, base_displacement_xy_m=displacement,
                base_tilt_rad=tilt, base_linear_speed_m_s=linear, base_angular_speed_rad_s=angular)
