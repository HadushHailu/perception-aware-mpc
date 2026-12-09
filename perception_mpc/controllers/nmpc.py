"""Deterministic kinematic NMPC, using nonlinear FK and a joint integrator.

The MuJoCo plant retains its full dynamics and position servos. This predictor is
an explicitly approximate outer-loop model, not a torque-level dynamics model.
"""
from perception_mpc.simulation.placement_support import support_height
import time

import mujoco
import numpy as np
from scipy.optimize import minimize


class KinematicNMPC:
    def __init__(self, model, scene, reference, control_period, settings):
        # Compile a private nominal model: no plant MjData, object state or contacts.
        import copy
        self.model = copy.copy(model)
        self.data = mujoco.MjData(self.model)
        self.scene, self.reference, self.settings = scene, reference, settings
        self.q, self.times = reference.q, reference.times
        self.period = control_period
        self.n = settings["horizon_steps"]
        self.dt = settings["prediction_step_s"]
        if self.n < 1 or self.dt <= 0:
            raise ValueError("NMPC horizon and prediction step must be positive")
        self.site = model.site("grasp_site").id
        # Private nominal kinematics must not retain an evaluator's hidden weld
        # displacement. FK only needs the robot tree, not the grasp equality.
        grasp = self.model.equality("transport_grasp").id
        self.model.eq_data[grasp, 3:6] = self.model.site_pos[self.site]
        self.model.eq_active0[grasp] = 0
        self.hand = model.body("hand").id
        self.jp = np.zeros((3,model.nv))
        self.jr = np.zeros_like(self.jp)
        self.plan = np.zeros((self.n,7))
        self.records = []
        # Rows map flattened velocity decisions to each predicted joint state.
        self.integrator = np.kron(np.tril(np.ones((self.n,self.n))), np.eye(7))*self.dt
        self.limits = model.jnt_range[:7].copy()
        self.object_offset = np.zeros(3)
        self.clearance_tightening = np.zeros(self.n)

    def geometry(self, q):
        self.data.qpos[:7] = q
        mujoco.mj_kinematics(self.model,self.data)
        mujoco.mj_comPos(self.model,self.data)
        mujoco.mj_jacSite(self.model,self.data,self.jp,self.jr,self.site)
        p = self.data.site_xpos[self.site].copy()
        r = self.data.site_xmat[self.site].reshape(3,3).copy()
        point_jac = self.jp[:,:7].copy()
        rotation_jac = self.jr[:,:7].copy()
        mujoco.mj_jacBody(self.model,self.data,self.jp,self.jr,self.hand)
        return p,r,point_jac,rotation_jac,self.data.xpos[self.hand].copy(),self.jp[:,:7].copy()

    @staticmethod
    def box_distance(point, center, half_size):
        delta = point-center
        excess = np.abs(delta)-half_size
        outside = np.maximum(excess,0)
        norm = np.linalg.norm(outside)
        if norm > 1e-12:
            return norm, outside*np.sign(delta)/norm
        axis = np.argmax(excess)
        grad = np.zeros(3)
        grad[axis] = 1 if delta[axis] >= 0 else -1
        return excess[axis],grad

    def object_center(self, position, rotation, position_jacobian, rotation_jacobian):
        """Object center and Jacobian; subclasses may estimate a local grasp."""
        return position+self.object_offset, position_jacobian

    def obstacle_tightening(self, step, point, center, half_size, direction):
        """Object clearance margin and its derivative with respect to point."""
        return self.clearance_tightening[step], np.zeros(3)

    def table_tightening(self, step):
        return self.clearance_tightening[step]

    def additional_constraints(self, step, q, mapping):
        return [], []

    def problem(self, elapsed, q0):
        s = self.settings
        refs = np.array([self.reference.command(elapsed+(k+1)*self.dt,
                         {"joint_position":q0,"joint_velocity":q0*0})[0][:7] for k in range(self.n)])
        ref_geometry = [self.geometry(q)[:2] for q in refs]
        uref = np.diff(np.vstack([self.reference.command(elapsed,
                      {"joint_position":q0,"joint_velocity":q0*0})[0][:7],refs]),axis=0)/self.dt
        cache = {}

        def evaluate(flat):
            if "x" in cache and np.array_equal(cache["x"],flat):
                return cache["value"]
            u = flat.reshape(self.n,7)
            qs = q0+self.dt*np.cumsum(u,axis=0)
            loss = s["velocity_reference_weight"]*np.sum((u-uref)**2)
            grad = 2*s["velocity_reference_weight"]*(u-uref).reshape(-1)
            values, jacobians = [], []
            for k,q in enumerate(qs):
                mapping = self.integrator[k*7:(k+1)*7]
                p,r,jp,jr,hand,jhand = self.geometry(q)
                p,jp = self.object_center(p,r,jp,jr)
                pr,rr = ref_geometry[k]
                ep,eq = p-pr,q-refs[k]
                ori = sum(np.cross(rr[:,i],r[:,i]) for i in range(3))
                loss += s["position_weight"]*(ep@ep)+s["joint_reference_weight"]*(eq@eq)+s["orientation_weight"]*(3-np.trace(rr.T@r))
                gq = 2*s["position_weight"]*ep@jp+2*s["joint_reference_weight"]*eq+s["orientation_weight"]*ori@jr
                grad += gq@mapping
                values.extend(q-self.limits[:,0]-.005)
                jacobians.extend(mapping)
                values.extend(self.limits[:,1]-.005-q)
                jacobians.extend(-mapping)
                # Conservative object sphere, hand sphere, against known boxes.
                for is_object,point,jpoint,base_radius in [(True,p,jp,np.linalg.norm(self.scene["object"]["size"])/2),(False,hand,jhand,.055)]:
                    if not is_object and not getattr(self,"use_hand_proxy",True):
                        continue
                    for obstacle in self.scene["obstacles"]:
                        center=np.r_[obstacle["position_xy"],self.scene["table"]["height"]+obstacle["size"][2]/2]
                        half_size=np.array(obstacle["size"])/2
                        distance,direction=self.box_distance(point,center,half_size)
                        margin,margin_gradient=self.obstacle_tightening(k,point,center,half_size,direction) if is_object else (0.,np.zeros(3))
                        radius=base_radius+margin
                        values.append(distance-radius-s["obstacle_margin_m"])
                        jacobians.append((direction-margin_gradient)@jpoint@mapping)
                values.append(p[2]-support_height(self.scene)-self.scene["object"]["size"][2]/2-self.table_tightening(k))
                jacobians.append(jp[2]@mapping)
                ceiling=self.scene.get("workspace",{}).get("object_center_max_z_m")
                if ceiling is not None:
                    values.append(ceiling-p[2])
                    jacobians.append(-jp[2]@mapping)
                extra,extra_jac=self.additional_constraints(k,q,mapping)
                values.extend(extra)
                jacobians.extend(extra_jac)
            result=(float(loss),grad,np.asarray(values),np.asarray(jacobians))
            cache["x"],cache["value"]=flat.copy(),result
            return result
        return evaluate,uref

    def initial_guess(self, evaluate, uref):
        limit=self.settings["joint_velocity_limit_rad_s"]
        return np.clip(.5*self.plan+.5*uref,-limit,limit).reshape(-1)

    def optimize(self, evaluate, guess):
        limit=self.settings["joint_velocity_limit_rad_s"]
        return minimize(lambda x:evaluate(x)[0],guess,jac=lambda x:evaluate(x)[1],
                        method="SLSQP",bounds=[(-limit,limit)]*(self.n*7),
                        constraints=[{"type":"ineq","fun":lambda x:evaluate(x)[2],"jac":lambda x:evaluate(x)[3]}],
                        options={"maxiter":self.settings["max_iterations"],"ftol":self.settings["ftol"]})

    def command(self, elapsed, observation):
        if set(observation) != {"joint_position","joint_velocity"}:
            raise ValueError("NMPC accepts encoder observations only")
        start=time.perf_counter()
        q0=observation["joint_position"]
        evaluate,uref=self.problem(elapsed,q0)
        limit=self.settings["joint_velocity_limit_rad_s"]
        # Recenter the previous horizon on the moving reference at every solve.
        guess=self.initial_guess(evaluate,uref)
        result=self.optimize(evaluate,guess)
        violation=max(0.,-float(np.min(evaluate(result.x)[2])))
        accepted=bool(result.success and np.isfinite(result.x).all() and violation<=self.settings["feasibility_tolerance"])
        if accepted:
            self.plan=result.x.reshape(self.n,7)
            target=q0+self.period*self.plan[0]
        else:
            # Explicitly logged hold fallback; never substitute the scripted policy.
            self.plan[:]=0
            target=q0.copy()
        _,phase=self.reference.command(elapsed,observation)
        self.records.append({"time_s":elapsed,"accepted":accepted,"status":int(result.status),
                             "message":str(result.message),"iterations":int(result.nit),
                             "constraint_violation":violation,"solve_s":time.perf_counter()-start,
                             "objective":float(result.fun)})
        return np.r_[target,255 if elapsed>=9 else 160],phase
