"""Public-model convex envelope of the hand and full prismatic finger travel."""
import itertools
import casadi as ca
import mujoco
import numpy as np
from scipy.spatial import ConvexHull
from perception_mpc.benchmarks.franka_kinematics import symbolic_robot


def gripper_vertices(model):
    """Enclose collision mesh/box geometry for every permitted finger position.

    Descendant joints must be prismatic. Their transforms are affine in slide
    position, so the convex hull of all range endpoints contains every interior
    position. Uses a private MjData and never modifies plant state or model.
    """
    hand=model.body('hand').id
    bodies=[]
    for body in range(model.nbody):
        ancestor=body
        while ancestor and ancestor!=hand:ancestor=int(model.body_parentid[ancestor])
        if ancestor==hand:bodies.append(body)
    joints=[j for j in range(model.njnt) if model.jnt_bodyid[j] in bodies]
    for j in joints:
        if model.jnt_type[j]!=mujoco.mjtJoint.mjJNT_SLIDE or not model.jnt_limited[j]:
            raise ValueError('Gripper envelope requires bounded prismatic descendants')
    geoms=[g for g in range(model.ngeom) if model.geom_bodyid[g] in bodies and (model.geom_contype[g] or model.geom_conaffinity[g])]
    data=mujoco.MjData(model);points=[]
    for endpoints in itertools.product([0,1],repeat=len(joints)):
        data.qpos[:]=model.qpos0
        for j,end in zip(joints,endpoints):data.qpos[model.jnt_qposadr[j]]=model.jnt_range[j,end]
        mujoco.mj_forward(model,data)
        for g in geoms:
            if model.geom_type[g]==mujoco.mjtGeom.mjGEOM_MESH:
                mid=model.geom_dataid[g];start=model.mesh_vertadr[mid]
                local=model.mesh_vert[start:start+model.mesh_vertnum[mid]]
            elif model.geom_type[g]==mujoco.mjtGeom.mjGEOM_BOX:
                local=np.array(list(itertools.product([-1,1],repeat=3)))*model.geom_size[g]
            else:raise ValueError('Unsupported gripper collision geometry')
            world=local@data.geom_xmat[g].reshape(3,3).T+data.geom_xpos[g]
            points.extend((world-data.xpos[hand])@data.xmat[hand].reshape(3,3))
    points=np.unique(np.round(points,12),axis=0)
    # Only convex hull vertices can be extreme along a supporting plane.
    return points[ConvexHull(points).vertices],geoms


def make_gripper_geometry(model):
    points,geoms=gripper_vertices(model)
    q=ca.SX.sym('gripper_q',7);p,r=symbolic_robot(model,q)[model.body('hand').id]
    world=ca.repmat(p,1,len(points))+r@ca.DM(points.T)
    return ca.Function('gripper_envelope',[q],[world]),dict(
        representation='convex hull of collision meshes/boxes over full bounded finger travel',
        geom_ids=geoms,vertices_hand_frame_m=points.tolist(),vertex_count=len(points))
