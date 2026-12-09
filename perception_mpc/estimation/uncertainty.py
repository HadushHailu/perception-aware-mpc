"""SO(3) error-state pose/velocity filtering and uncertainty diagnostics.

Position and velocities use world coordinates; orientation uses a left local
rotation error. This is a proposed engineering component, not PAS-MPC's filter.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


def symmetric_psd(matrix, floor=1e-12):
    values,vectors=np.linalg.eigh((matrix+matrix.T)/2)
    return (vectors*np.maximum(values,floor))@vectors.T


def spatial_variance_factor(position_world, settings, exp=np.exp):
    """Public synthetic lighting lane; multiplier of variance, not std.

    The same smooth map is used by the sensor, estimator and planner. It is
    an idealized task mechanism, not an occlusion or image-inference model.
    """
    lane=settings.get("spatial_quality_lane")
    if lane is None:
        return 1.
    axis=lane["axis"]
    center=lane["center_m"]
    width=lane["width_m"]
    poor=lane["poor_variance_multiplier"]
    if axis not in (0,1,2) or isinstance(axis,bool) or not np.isfinite(center) or not np.isfinite(width) or width<=0 or not np.isfinite(poor) or poor<1:
        raise ValueError("Invalid public spatial quality lane")
    offset=(position_world[axis]-center)/width
    return 1+(poor-1)*(1-exp(-.5*offset*offset))


def noise_shape(position_world, camera_position, camera_rotation, camera_speed, fovy, settings):
    """Predict geometric quality from a candidate pose and known camera motion."""
    relative=camera_rotation.T@(position_world-camera_position)
    distance=np.linalg.norm(relative)
    depth=max(-relative[2],1e-6)
    edge=np.linalg.norm(relative[:2])/max(depth*np.tan(np.deg2rad(fovy)/2),1e-6)
    factor=1+settings["distance_weight"]*(distance/settings["distance_reference_m"])**2+settings["speed_weight"]*camera_speed**2+settings["edge_weight"]*min(edge,5.)**2
    return np.diag([settings["position_std_m"]**2]*3+[settings["rotation_std_rad"]**2]*3)*factor*spatial_variance_factor(position_world,settings)


@dataclass(frozen=True)
class PoseObservation:
    camera: str
    position_camera: np.ndarray
    rotation_camera: np.ndarray
    camera_position_world: np.ndarray
    camera_rotation_world: np.ndarray
    camera_speed: float
    fovy: float
    capture_time_s: float | None = None

    def world_pose(self):
        return (self.camera_position_world+self.camera_rotation_world@self.position_camera,
                self.camera_rotation_world@self.rotation_camera)


class PoseSensor:
    """Evaluator-side ideal pose detector with noise and geometric availability.

    Truth and hidden regime settings live only here. It does not implement RGB-D
    image inference, occlusion tests, or correlated camera errors.
    """
    def __init__(self, settings, seed):
        self.settings=settings
        self.rng=np.random.default_rng(seed)

    def observe(self, elapsed, camera, position, rotation, camera_position, camera_rotation, speed, fovy, aspect):
        s=self.settings
        local=camera_rotation.T@(position-camera_position)
        depth=-local[2]
        tangent=np.tan(np.deg2rad(fovy)/2)
        visible=depth>.01 and abs(local[1])<depth*tangent and abs(local[0])<depth*tangent*aspect
        dropped=s["dropout_interval_s"][0]<=elapsed<s["dropout_interval_s"][1]
        # Draw each frame even during dropout: matched seeds use matched draws.
        standard=self.rng.standard_normal(6)
        if not visible or dropped:
            return None
        covariance=noise_shape(position,camera_position,camera_rotation,speed,fovy,s)
        multiplier=s["degradation_std_multiplier"] if s["degradation_interval_s"][0]<=elapsed<s["degradation_interval_s"][1] else 1.
        noise=standard*np.sqrt(np.diag(covariance))*multiplier
        return PoseObservation(camera,local+noise[:3],Rotation.from_rotvec(noise[3:]).as_matrix()@camera_rotation.T@rotation,
                               camera_position.copy(),camera_rotation.copy(),float(speed),float(fovy),float(elapsed))


class PoseFilter:
    MODES=("fixed","adaptive","predictive")

    def __init__(self, settings, mode):
        if mode not in self.MODES:
            raise ValueError(mode)
        # Whitelist public assumptions. Never retain the generator's hidden
        # degradation/dropout schedule, force seed, or true noise multiplier.
        keys=("position_std_m","rotation_std_rad","distance_reference_m","distance_weight","speed_weight","edge_weight",
              "acceleration_std_m_s2","angular_acceleration_std_rad_s2","adaptation_rate","adaptation_scale_bounds")
        self.settings={key:settings[key] for key in keys}
        self.mode=mode
        self.position=np.zeros(3)
        self.velocity=np.zeros(3)
        self.rotation=np.eye(3)
        self.omega=np.zeros(3)
        self.P=np.eye(12)
        self.initialized=False
        self.scales={}
        self.constant_R={}
        self.last_R={}
        self.H=np.zeros((6,12))
        self.H[:3,:3]=np.eye(3)
        self.H[3:,6:9]=np.eye(3)

    def transition(self, dt):
        f=np.eye(12)
        f[:3,3:6]=np.eye(3)*dt
        # Left rotation error propagated under world-frame angular velocity.
        f[6:9,6:9]=Rotation.from_rotvec(self.omega*dt).as_matrix()
        # Integral of rotating angular-velocity error, numerically quadratured.
        nodes=(np.arange(8)+.5)/8
        angular_integral=sum(Rotation.from_rotvec(self.omega*dt*a).as_matrix() for a in nodes)*dt/8
        f[6:9,9:12]=angular_integral
        g=np.zeros((12,6))
        g[:3,:3]=np.eye(3)*dt**2/2
        g[3:6,:3]=np.eye(3)*dt
        g[6:9,3:]=angular_integral*dt/2
        g[9:12,3:]=np.eye(3)*dt
        q=g@np.diag([self.settings["acceleration_std_m_s2"]**2]*3+[self.settings["angular_acceleration_std_rad_s2"]**2]*3)@g.T
        return f,q

    def predict(self,dt):
        if not self.initialized:
            return
        f,q=self.transition(dt)
        self.position+=self.velocity*dt
        self.rotation=Rotation.from_rotvec(self.omega*dt).as_matrix()@self.rotation
        self.P=symmetric_psd(f@self.P@f.T+q)

    def measurement_covariance(self,obs):
        shape=noise_shape(self.position,obs.camera_position_world,obs.camera_rotation_world,obs.camera_speed,obs.fovy,self.settings)
        if obs.camera not in self.constant_R:
            self.constant_R[obs.camera]=shape.copy()
        base=shape if self.mode=="predictive" else self.constant_R[obs.camera]
        scale=self.scales.get(obs.camera,np.ones(2)) if self.mode!="fixed" else np.ones(2)
        # Isotropic translational/orientation blocks are invariant to camera rotation.
        return base*np.repeat(scale,3)

    def update(self,obs):
        position,rotation=obs.world_pose()
        if not self.initialized:
            self.position=position.copy()
            self.rotation=rotation.copy()
            r=self.measurement_covariance(obs)
            self.P=np.diag([.01]*3+[.25]*3+[.01]*3+[.25]*3)
            self.P[:3,:3]=r[:3,:3]
            self.P[6:9,6:9]=r[3:,3:]
            self.last_R[obs.camera]=r
            self.initialized=True
            return None
        residual=np.r_[position-self.position,Rotation.from_matrix(rotation@self.rotation.T).as_rotvec()]
        r=self.measurement_covariance(obs)
        prior=self.H@self.P@self.H.T
        innovation_cov=prior+r
        nis=float(residual@np.linalg.solve(innovation_cov,residual))
        gain=np.linalg.solve(innovation_cov,self.H@self.P).T
        correction=gain@residual
        self.position+=correction[:3]
        self.velocity+=correction[3:6]
        self.rotation=Rotation.from_rotvec(correction[6:9]).as_matrix()@self.rotation
        self.omega+=correction[9:12]
        identity=np.eye(12)-gain@self.H
        self.P=identity@self.P@identity.T+gain@r@gain.T
        # Recenter the left rotation error after the injected correction.
        recenter=np.eye(12)
        phi=correction[6:9]
        theta=np.linalg.norm(phi)
        cross=np.array([[0,-phi[2],phi[1]],[phi[2],0,-phi[0]],[-phi[1],phi[0],0]])
        recenter[6:9,6:9]=np.eye(3)+((1-np.cos(theta))/theta**2 if theta>1e-7 else .5)*cross+((theta-np.sin(theta))/theta**3 if theta>1e-7 else 1/6)*cross@cross
        self.P=symmetric_psd(recenter@self.P@recenter.T)
        self.last_R[obs.camera]=r.copy()
        if self.mode!="fixed":
            # Innovation covariance matching identifies measurement scale only.
            # Q is held fixed; simultaneous unconstrained Q/R identification is
            # intentionally not inferred from one instantaneous innovation.
            base=noise_shape(position,obs.camera_position_world,obs.camera_rotation_world,obs.camera_speed,obs.fovy,self.settings) if self.mode=="predictive" else self.constant_R[obs.camera]
            raw=np.maximum(residual**2-np.diag(prior),0)/np.diag(base)
            proposal=np.array([np.mean(raw[:3]),np.mean(raw[3:])])
            old=self.scales.get(obs.camera,np.ones(2))
            rate=self.settings["adaptation_rate"]
            self.scales[obs.camera]=np.clip((1-rate)*old+rate*proposal,*self.settings["adaptation_scale_bounds"])
        return nis


def augmented_covariance_step(covariance,A,B,K,L,H,Q,R):
    """Propagate [tracking error; estimation error], including cross covariance.

    u = u_nominal - K*(x_hat-x_nominal), e=x-x_hat. L is the
    next measurement gain. No estimator covariance is substituted for tracking.
    """
    n=A.shape[0]
    closed=A-B@K
    correction=np.eye(n)-L@H
    transition=np.block([[closed,B@K],[np.zeros((n,n)),correction@A]])
    process=np.vstack([np.eye(n),correction])
    measurement=np.vstack([np.zeros((n,R.shape[0])),-L])
    return symmetric_psd(transition@covariance@transition.T+process@Q@process.T+measurement@R@measurement.T)


def forecast_output_feedback(initial_augmented,A,B,K,H,process_covariances,measurement_covariances):
    """Linearized output-feedback forecast with candidate-dependent future Q/R.

    Inputs are explicit model assumptions, not simulator truth. A None R denotes
    an anticipated missing observation. Unexpected dropouts cannot be foreknown.
    """
    if len(process_covariances)!=len(measurement_covariances):
        raise ValueError("Q/R horizon lengths differ")
    n=A.shape[0]
    covariance=initial_augmented.copy()
    history=[]
    for q,r in zip(process_covariances,measurement_covariances):
        prior=A@covariance[n:,n:]@A.T+q
        if r is None:
            gain=np.zeros((n,H.shape[0]))
            r=np.zeros((H.shape[0],H.shape[0]))
        else:
            gain=np.linalg.solve(H@prior@H.T+r,H@prior).T
        covariance=augmented_covariance_step(covariance,A,B,K,gain,H,q,r)
        history.append({"augmented":covariance.copy(),"tracking":covariance[:n,:n].copy(),
                        "estimation":covariance[n:,n:].copy(),"cross":covariance[:n,n:].copy(),"gain":gain.copy()})
    return history


def forecast_candidate_path(initial_augmented, nominal_positions, camera_path,
                            public_settings, process_covariance, dt, feedback_gain,
                            measurement_scales=None, frozen_camera_covariances=None, delivery_delay_steps=0):
    """Evaluate a candidate sensing path in a 3D position-feedback surrogate.

    camera_path[k] is a list of planned camera dictionaries (position, rotation,
    speed, fovy, aspect). All positions must be controller predictions. No future
    realized observations, true object paths, or hidden regime schedule is used.
    The random-walk position model here is a diagnostic, not manipulator dynamics.
    """
    if len(nominal_positions)!=len(camera_path) or dt<=0:
        raise ValueError("Invalid candidate horizon")
    scales=measurement_scales or {}
    covariances=[]
    for nominal,cameras in zip(nominal_positions,camera_path):
        information=np.zeros((3,3))
        available=False
        for camera in cameras:
            local=camera["rotation"].T@(nominal-camera["position"])
            depth=-local[2]
            tangent=np.tan(np.deg2rad(camera["fovy"])/2)
            if depth<=.01 or abs(local[1])>=depth*tangent or abs(local[0])>=depth*tangent*camera["aspect"]:
                continue
            shape=noise_shape(nominal,camera["position"],camera["rotation"],camera["speed"],camera["fovy"],public_settings)[:3,:3]
            if frozen_camera_covariances is not None:
                shape=frozen_camera_covariances.get(camera["name"],shape)
            scale=scales.get(camera["name"],1.)
            if scale<=0:
                raise ValueError("Measurement scale must be positive")
            information+=np.linalg.inv(shape*scale)
            available=True
        # Independent-view information fusion; camera correlation is not modeled.
        covariances.append(np.linalg.inv(information) if available else None)
    identity=np.eye(3)
    if delivery_delay_steps:
        from perception_mpc.estimation.delayed_covariance import DelayedCovarianceForecast
        forecast=DelayedCovarianceForecast(initial_augmented,dt,feedback_gain,delivery_delay_steps)
        return [forecast.step(process_covariance,0. if r is None else float(np.trace(np.linalg.inv(r))/3))
                for r in covariances]
    return forecast_output_feedback(initial_augmented,identity,dt*identity,feedback_gain*identity,identity,
                                    [process_covariance]*len(camera_path),covariances)
