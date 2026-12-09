"""Differentiable nominal robot FK compiled from MuJoCo's public model tree."""
import casadi as ca
import mujoco
import numpy as np


def rotation(quaternion):
    matrix=np.empty(9);mujoco.mju_quat2Mat(matrix,np.asarray(quaternion))
    return ca.DM(matrix.reshape(3,3))


def symbolic_robot(model,q):
    poses={0:(ca.DM.zeros(3),ca.DM.eye(3))}
    for body in range(1,model.nbody):
        parent=int(model.body_parentid[body])
        if parent not in poses:continue
        ids=range(int(model.body_jntadr[body]),int(model.body_jntadr[body]+model.body_jntnum[body]))
        if any(model.jnt_type[j]==mujoco.mjtJoint.mjJNT_FREE for j in ids):continue
        pp,rp=poses[parent];local=ca.DM(model.body_pos[body]);r=rotation(model.body_quat[body])
        for joint in ids:
            address=int(model.jnt_qposadr[joint]);angle=q[address]-model.qpos0[address] if address<7 else -model.qpos0[address]
            axis=ca.DM(model.jnt_axis[joint]);anchor=ca.DM(model.jnt_pos[joint])
            if model.jnt_type[joint]==mujoco.mjtJoint.mjJNT_HINGE:
                a=ca.skew(axis);turn=ca.DM.eye(3)+ca.sin(angle)*a+(1-ca.cos(angle))*(a@a)
                local+=r@(anchor-turn@anchor);r=r@turn
            elif model.jnt_type[joint]==mujoco.mjtJoint.mjJNT_SLIDE:local+=r@axis*angle
            else:raise ValueError('Unsupported robot joint type')
        poses[body]=(pp+rp@local,rp@r)
    return poses


def make_kinematics(model):
    q=ca.SX.sym('q',7);poses=symbolic_robot(model,q)
    site=model.site('grasp_site').id;body=int(model.site_bodyid[site]);p,r=poses[body]
    point=p+r@ca.DM(model.site_pos[site]);orientation=r@rotation(model.site_quat[site])
    hand=poses[model.body('hand').id][0]
    cameras=[]
    for name in ['wrist_rgbd','overview']:
        camera=model.camera(name).id;cp,cr=poses[int(model.cam_bodyid[camera])]
        cameras.extend([cp+cr@ca.DM(model.cam_pos[camera]),cr@rotation(model.cam_quat[camera])])
    return ca.Function('nominal_robot_fk',[q],[point,orientation,hand,*cameras])


def box_distance(point,center,half):
    excess=ca.fabs(point-ca.DM(center))-ca.DM(half)
    outside=ca.fmax(excess,0)
    # Exact away from the norm's origin; a tiny floor avoids undefined AD there.
    return ca.if_else(ca.mmax(excess)>0,ca.sqrt(ca.sumsqr(outside)+1e-24),ca.mmax(excess))
