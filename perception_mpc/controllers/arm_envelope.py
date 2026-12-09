"""Convex collision-mesh support and fixed separating-plane constraints.

Uses nominal robot geometry and encoder FK only. Mesh support bounds and primitive enclosures give sufficient separating-plane
conditions, not a contact-distance oracle.
"""
import mujoco
import numpy as np


def separation_normal(center,rotation,half,obstacle_center,obstacle_half):
    axes=np.vstack([np.eye(3),rotation.T,np.cross(np.eye(3)[:,None,:],rotation.T[None,:,:]).reshape(-1,3)])
    lengths=np.linalg.norm(axes,axis=1);axes=axes[lengths>1e-8]/lengths[lengths>1e-8,None]
    delta=center-obstacle_center
    gaps=np.abs(axes@delta)-np.abs(axes@rotation)@half-np.abs(axes)@obstacle_half
    axis=axes[int(np.argmax(gaps))]
    return axis*(1. if axis@delta>=0 else -1.)


class ArmEnvelope:
    def __init__(self,policy,margin):
        if margin<0 or not np.isfinite(margin):raise ValueError('Arm margin must be finite and nonnegative')
        self.policy=policy;self.margin=margin;m=policy.model
        geoms=[];centers=[];halves=[];bodies=[];meshes=[]
        for g in range(m.ngeom):
            b=int(m.geom_bodyid[g]);ancestor=b
            while ancestor>0 and m.body(ancestor).name!='link0':ancestor=int(m.body_parentid[ancestor])
            if ancestor==0 or not (m.geom_contype[g] or m.geom_conaffinity[g]):continue
            kind=m.geom_type[g];size=m.geom_size[g];center=np.zeros(3);vertices=None
            if kind==mujoco.mjtGeom.mjGEOM_MESH:
                mesh=m.geom_dataid[g];start=m.mesh_vertadr[mesh];vertices=m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
                low,high=vertices.min(axis=0),vertices.max(axis=0);center=(low+high)/2;half=(high-low)/2
            elif kind==mujoco.mjtGeom.mjGEOM_BOX:half=size.copy()
            elif kind==mujoco.mjtGeom.mjGEOM_SPHERE:half=np.repeat(size[0],3)
            elif kind==mujoco.mjtGeom.mjGEOM_CAPSULE:half=np.array([size[0],size[0],size[1]+size[0]])
            elif kind==mujoco.mjtGeom.mjGEOM_CYLINDER:half=np.array([size[0],size[0],size[1]])
            else:raise ValueError('Unsupported robot collision geometry: '+str(kind))
            geoms.append(g);bodies.append(b);centers.append(center);halves.append(half);meshes.append(None if vertices is None else vertices-center)
        if not geoms:raise ValueError('No robot collision shapes')
        self.geoms=np.array(geoms);self.bodies=np.array(bodies);self.local_centers=np.array(centers);self.halves=np.array(halves);self.meshes=meshes
        scene=policy.scene
        self.obstacle_centers=np.array([np.r_[o['position_xy'],scene['table']['height']+o['size'][2]/2] for o in scene['obstacles']]+[[0,0,scene['table']['height']]])
        self.obstacle_halves=np.array([np.asarray(o['size'])/2 for o in scene['obstacles']]+[[0,0,0]])
        self.mask=np.ones((len(geoms),len(self.obstacle_centers)),dtype=bool)
        self.mask[:,-1]=np.array([m.body(b).name!='link0' for b in bodies])
        self.labels=[('arm_table' if o==len(self.obstacle_centers)-1 else 'arm_obstacle',m.body(b).name,
                      'table' if o==len(self.obstacle_centers)-1 else scene['obstacles'][o]['name'])
                     for b,mask in zip(bodies,self.mask) for o,enabled in enumerate(mask) if enabled]
        self.normals=None

    def geometry(self,with_jacobian=True):
        p=self.policy;m,d=p.model,p.data
        rotations=d.geom_xmat[self.geoms].reshape(-1,3,3).copy()
        centers=d.geom_xpos[self.geoms]+np.einsum('gij,gj->gi',rotations,self.local_centers)
        if not with_jacobian:return centers,rotations,None,None
        body_jacs={}
        for b in np.unique(self.bodies):
            mujoco.mj_jacBody(m,d,p.jp,p.jr,int(b));body_jacs[b]=(p.jp[:,:7].copy(),p.jr[:,:7].copy())
        jac=[];rotjac=[]
        for b,center in zip(self.bodies,centers):
            jp,jr=body_jacs[b];offset=center-d.xpos[b]
            jac.append(jp+np.cross(jr.T,offset).T);rotjac.append(jr)
        return centers,rotations,np.array(jac),np.array(rotjac)

    def choose_normals(self,centers,rotations):
        normals=np.empty((len(centers),len(self.obstacle_centers),3))
        for g,(center,rotation,half) in enumerate(zip(centers,rotations,self.halves)):
            for o,(obstacle,extent) in enumerate(zip(self.obstacle_centers,self.obstacle_halves)):
                normals[g,o]=[0,0,1] if o==len(self.obstacle_centers)-1 else separation_normal(center,rotation,half,obstacle,extent)
        return normals

    def prepare(self,q0,plan):
        normals=[]
        for q in q0+self.policy.dt*np.cumsum(plan,axis=0):
            self.policy.geometry(q);centers,rotations,_,_=self.geometry(False);normals.append(self.choose_normals(centers,rotations))
        self.normals=np.array(normals)

    def constraints(self,step=None,with_jacobian=True,frozen_normals=None):
        centers,rotations,jc,jr=self.geometry(with_jacobian)
        normals=(self.choose_normals(centers,rotations) if step is None else self.normals[step]) if frozen_normals is None else frozen_normals
        axes=rotations.transpose(0,2,1)
        projected=np.einsum('gai,goi->goa',axes,normals)
        smooth=np.sqrt(projected*projected+1e-8)
        support=np.sum(self.halves[:,None,:]*smooth,axis=2)
        support_gradient=None
        if with_jacobian:
            cross=np.cross(axes[:,None,:,:],normals[:,:,None,:])
            support_gradient=np.sum(self.halves[:,None,:,None]*(projected/smooth)[:,:,:,None]*cross,axis=2)
        for g,vertices in enumerate(self.meshes):
            if vertices is None:continue
            rotated=vertices@rotations[g].T
            projection=rotated@normals[g].T
            maximum=np.max(projection,axis=0)
            weights=np.exp((projection-maximum)/1e-5);total=weights.sum(axis=0)
            # Log-sum-exp is an upper bound on convex-hull support, with at
            # most 1e-5*log(vertex_count) meters added conservatism.
            support[g]=maximum+1e-5*np.log(total)
            if with_jacobian:
                support_point=(weights.T@rotated)/total[:,None]
                support_gradient[g]=np.cross(support_point,normals[g])
        distance=np.sum(normals*(centers[:,None,:]-self.obstacle_centers[None,:,:]),axis=2)
        wall_support=np.sum(np.abs(normals)*self.obstacle_halves[None,:,:],axis=2)
        values=distance-support-wall_support-self.margin
        if not with_jacobian:return values[self.mask],None
        jac=np.einsum('goi,gij->goj',normals,jc)-np.einsum('goi,gij->goj',support_gradient,jr)
        return values[self.mask],jac[self.mask]
