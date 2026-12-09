"""Differentiable joint motion/feedback belief prediction for a held object.

Linearized Gaussian output feedback follows the mechanism in Messerer et al.
(2023). Exact encoders remove joint estimation error. A fixed-lag error window
conditions future grasp measurements at their delivery time, not capture time.
This is an approximate prediction model, not a collision-probability guarantee.
"""
from perception_mpc.simulation.placement_support import support_height
import casadi as ca
import numpy as np
from perception_mpc.estimation.uncertainty import spatial_variance_factor


def pack(matrix):
    return matrix[matrix.sparsity().makeDense()[0].get_lower()]


def camera_information(policy):
    """Smooth geometric information; no evaluator fault schedule is available."""
    x=ca.SX.sym('camera_state',10);previous=ca.SX.sym('previous_capture_q',7)
    p,r,_,*cameras=policy.fk(x[:7]);_,_,_,*old=policy.fk(previous)
    obj=p+r@x[7:];settings=policy.joint_settings;noise=policy.public_noise
    aspect=policy.scene['camera']['width']/policy.scene['camera']['height'];total=0.;visibility=[]
    sigmoid=lambda value:.5+.5*ca.tanh(value/2)
    for i,name in enumerate(['wrist_rgbd','overview']):
        cp,cr=cameras[2*i:2*i+2];local=cr.T@(obj-cp);depth=-local[2]
        # Smooth positive denominator around the declared near depth.
        near=depth-.01;denom=.01+.5*(near+ca.sqrt(near*near+1e-8))
        tangent=np.tan(np.deg2rad(policy.model.cam_fovy[policy.model.camera(name).id])/2)
        sx=local[0]/(denom*tangent*aspect);sy=local[1]/(denom*tangent)
        gate=sigmoid(near/settings['near_transition_m'])*sigmoid((1-sx*sx)/settings['fov_transition_width'])*sigmoid((1-sy*sy)/settings['fov_transition_width'])
        speed=(cp-old[2*i])/policy.dt
        edge2=ca.fmin(ca.sumsqr(local[:2])/(denom*tangent)**2,25.)
        factor=1+noise['distance_weight']*ca.sumsqr(local)/noise['distance_reference_m']**2+noise['speed_weight']*ca.sumsqr(speed)+noise['edge_weight']*edge2
        total+=gate/(noise['position_std_m']**2*factor*spatial_variance_factor(obj,noise,ca.exp));visibility.append(gate)
    total*=settings['future_information_scale']
    return ca.Function('joint_camera_information',[x,previous],[total,ca.vertcat(*visibility)])


def joint_covariance_step(delay_steps,dt,diffusion):
    """One prior + optional delayed Joseph update on an augmented covariance.

    z=[physical joint deviation(7), physical grasp deviation(3), grasp errors
       at current and previous capture times(3*(delay+1))].
    Errors are relative to estimates conditioned on all delivered data. Control
    uses K*[delta_q, delta_b-error_current]. Exact current encoders are assumed.
    The physical covariance cannot shrink merely because a frame is delivered.
    """
    history=3*(delay_steps+1);size=10+history
    c=ca.MX.sym('augmented_covariance',size,size);k=ca.MX.sym('feedback_gain',7,10)
    root=ca.MX.sym('joint_process_root',7,7);multiplier=ca.MX.sym('process_multiplier')
    precision=ca.MX.sym('delivered_information')
    estimate=ca.horzcat(ca.MX.eye(10),-ca.vertcat(ca.MX.zeros(7,3),ca.MX.eye(3)),ca.MX.zeros(10,history-3))
    physical=ca.horzcat(ca.MX.eye(10),ca.MX.zeros(10,history))+ca.vertcat(dt*ca.MX.eye(7),ca.MX.zeros(3,7))@k@estimate
    errors=ca.horzcat(ca.MX.zeros(history,10),ca.vertcat(ca.horzcat(ca.MX.eye(3),ca.MX.zeros(3,history-3)),ca.horzcat(ca.MX.eye(history-3),ca.MX.zeros(history-3,3))))
    transition=ca.vertcat(physical,errors)
    grasp_noise=ca.vertcat(ca.MX.zeros(7,3),ca.MX.eye(3),ca.MX.eye(3),ca.MX.zeros(history-3,3))
    qnoise=ca.diagcat(multiplier*(root@root.T),ca.MX.zeros(size-7,size-7))
    process=qnoise+diffusion**2*dt*(grasp_noise@grasp_noise.T)
    prior=transition@c@transition.T+process;prior=(prior+prior.T)/2
    h=ca.MX.zeros(3,size);h[:,10+3*delay_steps:13+3*delay_steps]=ca.MX.eye(3)
    # Filter gain uses estimation-error covariance only. The physical rows of
    # the correction are zero: measurements update the estimate, not the plant.
    column=prior[10:,:]@h.T;innovation=ca.MX.eye(3)+precision*(h@prior@h.T)
    unit_gain=ca.solve(innovation.T,column.T).T
    embedded=ca.vertcat(ca.MX.zeros(10,3),unit_gain)
    correction=ca.MX.eye(size)-precision*embedded@h
    posterior=correction@prior@correction.T+precision*(embedded@embedded.T)
    posterior=(posterior+posterior.T)/2
    control_cov=k@estimate@c@estimate.T@k.T
    return ca.Function('joint_delayed_covariance_step',[c,k,root,multiplier,precision],[posterior,control_cov,prior,process])


def build_graph(policy,definitions,comparison_mode=None):
    """Single shooting with full joint gains or structured task-space gains.

    Task-space policy K=-Jq^+ G Jobject optimizes every entry of future 3x3
    matrices G. It is a restricted policy class, not a full 7x10-gain solve.
    """
    _,dynamics,_,stage,terminal,_,_,hard=definitions
    n=policy.n;dt=policy.dt;settings=policy.joint_settings;delay=policy.delivery_delay_steps
    comparison_mode=comparison_mode or settings.get('comparison_mode','joint')
    if comparison_mode not in ['joint','frozen_gaussian','deterministic']:
        raise ValueError('Unknown common-model comparison mode')
    mode=settings.get('feedback_parameterization','full_joint');gain_rows=9 if mode=='task_space' else 70
    u=ca.MX.sym('nominal_velocities',7,n);gains=ca.MX.sym('future_feedback',gain_rows,n-1)
    z=ca.veccat(u,gains);initial=ca.MX.sym('initial_mean',10);pbvec=ca.MX.sym('current_grasp_covariance',6)
    stage_parameters=ca.MX.sym('reference_and_process',63,n+1)
    planes=ca.MX.sym('separating_planes',8*len(policy.scene['obstacles']),n)
    parameters=ca.veccat(stage_parameters,initial,pbvec,planes)
    adaptive_noise=policy.predictor_settings.get('measurement_noise_adaptation',{}).get('enabled',False)
    noise_scale=ca.MX.sym('current_measurement_noise_variance_scale') if adaptive_noise else ca.MX(1.)
    if adaptive_noise:parameters=ca.vertcat(parameters,noise_scale)
    pb=ca.tril2symm(ca.MX(ca.Sparsity.lower(3),pbvec));history=3*(delay+1)
    size=10+history
    if comparison_mode=='frozen_gaussian':
        frozen_sigma=ca.MX.sym('frozen_sigma',size,size*(n+1))
        frozen_input=ca.MX.sym('frozen_input',7,7*n)
        frozen_object=ca.MX.sym('frozen_object',3,3*n)
        frozen_gain=ca.MX.sym('frozen_gain',70,n)
        frozen_info=ca.MX.sym('frozen_information',1,n)
        frozen_visibility=ca.MX.sym('frozen_visibility',2,n)
        parameters=ca.vertcat(parameters,ca.vec(frozen_sigma),ca.vec(frozen_input),ca.vec(frozen_object),ca.vec(frozen_gain),ca.vec(frozen_info),ca.vec(frozen_visibility))
    initial_map=ca.vertcat(ca.MX.zeros(7,3),ca.MX.eye(3),ca.repmat(ca.MX.eye(3),delay+1,1))
    covariances=[initial_map@pb@initial_map.T];means=[initial]
    if comparison_mode=='frozen_gaussian':covariances=[frozen_sigma[:,:size]]
    if comparison_mode=='deterministic':covariances=[ca.MX.zeros(size,size)]
    feedback=[];step=joint_covariance_step(delay,dt,policy.predictor_settings['offset_diffusion_m_sqrt_s'])
    information=camera_information(policy);infos=[];visibilities=[];delivered=[];control_covs=[]
    constraints=[];object_covariances=[];margins=[]
    objective=0.
    # Object Jacobians are differentiated; default supporting-plane normals are parameters.
    x=ca.SX.sym('object_state',10);point,rotation,*_=policy.fk(x[:7]);obj=point+rotation@x[7:]
    object_model=ca.Function('joint_object_geometry',[x],[obj,ca.jacobian(obj,x)])
    from perception_mpc.benchmarks.franka_kinematics import box_distance
    position=ca.SX.sym('constraint_point',3);normals=[];distances=[]
    for obstacle in policy.scene['obstacles']:
        center=np.r_[obstacle['position_xy'],policy.scene['table']['height']+obstacle['size'][2]/2]
        distance=box_distance(position,center,np.asarray(obstacle['size'])/2)
        distances.append(distance);normals.append(ca.gradient(distance,position))
    distance_model=ca.Function('joint_distances',[position],[ca.vertcat(*distances),ca.horzcat(*normals)])
    radius=float(np.linalg.norm(policy.scene['object']['size'])/2);limit=policy.settings['joint_velocity_limit_rad_s']
    for index in range(n):
        current=means[-1];par=stage_parameters[:,index]
        if index==0:gain=ca.MX.zeros(7,10)
        elif mode=='task_space':
            jacobian=object_model(current)[1];jq=jacobian[:,:7]
            inverse=jq.T@ca.solve(jq@jq.T+settings['jacobian_regularization']*ca.MX.eye(3),ca.MX.eye(3))
            gain=-inverse@ca.reshape(gains[:,index-1],3,3)@jacobian
        else:gain=ca.reshape(gains[:,index-1],7,10)
        if comparison_mode=='frozen_gaussian':gain=ca.reshape(frozen_gain[:,index],7,10)
        feedback.append(ca.vec(gain));objective+=settings['gain_regularization']*ca.sumsqr(gain)
        next_mean=dynamics(current,u[:,index],ca.MX.zeros(10),par);means.append(next_mean)
        info,visible=information(next_mean,current[:7])
        info=info/noise_scale
        if comparison_mode=='frozen_gaussian':info,visible=frozen_info[:,index],frozen_visibility[:,index]
        elif comparison_mode=='deterministic':info,visible=ca.MX(0.),ca.MX.zeros(2,1)
        infos.append(info);visibilities.append(visible)
        capture=index-delay
        arrived=infos[capture] if capture>=0 else ca.MX(0.)
        delivered.append(capture+1 if capture>=0 else -1)
        pnow=object_model(current)[0];pnext=object_model(next_mean)[0]
        multiplier=1+settings['process_speed_weight']*ca.sumsqr((pnext-pnow)/dt)
        sigma,ucov,_,_=step(covariances[-1],gain,ca.reshape(par[14:],7,7),multiplier,arrived)
        if comparison_mode=='frozen_gaussian':
            sigma=frozen_sigma[:,(index+1)*size:(index+2)*size]
            ucov=frozen_input[:,index*7:(index+1)*7]
        elif comparison_mode=='deterministic':
            sigma=ca.MX.zeros(size,size);ucov=ca.MX.zeros(7,7)
        control_covs.append(ucov);covariances.append(sigma)
        estimate=ca.horzcat(ca.MX.eye(10),-ca.vertcat(ca.MX.zeros(7,3),ca.MX.eye(3)),ca.MX.zeros(10,history-3))
        cross=covariances[index][:10,:]@estimate.T@gain.T
        joint=ca.blockcat([[covariances[index][:10,:10],cross],[cross.T,ucov]])
        objective+=stage(current,u[:,index],pack(joint),ca.MX.zeros(0),ca.MX.zeros(0),par)
        object_position,jacobian=object_model(next_mean)
        object_cov=jacobian@sigma[:10,:10]@jacobian.T;object_cov=(object_cov+object_cov.T)/2
        if comparison_mode=='frozen_gaussian':object_cov=frozen_object[:,3*index:3*(index+1)]
        object_covariances.append(object_cov)
        use_planes=settings.get('obstacle_representation','sdf')=='separating_planes'
        if use_planes:
            constraints.extend([policy.limits[:,0]+.005-next_mean[:7],next_mean[:7]-policy.limits[:,1]+.005])
            hand=policy.fk(next_mean[:7])[2]
            for j in range(len(policy.scene['obstacles'])):
                normal_hand=planes[8*j+4:8*j+7,index];support_hand=planes[8*j+7,index]
                if policy.gripper_geometry is not None:
                    support=ca.mmin(normal_hand.T@policy.gripper_geometry(next_mean[:7]))
                    constraints.append(policy.settings['obstacle_margin_m']+support_hand-support)
                else:constraints.append(.055+policy.settings['obstacle_margin_m']+support_hand-ca.dot(normal_hand,hand))
            ceiling=policy.scene.get('workspace',{}).get('object_center_max_z_m')
            if ceiling is not None:constraints.append(object_position[2]-ceiling)
        else:constraints.append(hard(next_mean,stage_parameters[:,index+1]))
        distances_,normal=distance_model(object_position);node_margins=[]
        for j in range(len(policy.scene['obstacles'])):
            normal_=planes[8*j:8*j+3,index] if use_planes else normal[:,j]
            distance_=ca.dot(normal_,object_position)-planes[8*j+3,index] if use_planes else distances_[j]
            variance=normal_.T@object_cov@normal_+settings['projection_variance_floor']
            margin=0. if comparison_mode=='deterministic' else policy.quantile*ca.sqrt(variance)
            node_margins.append(margin)
            constraints.append(radius+policy.settings['obstacle_margin_m']+margin-distance_)
        if policy.gripper_geometry is not None:
            constraints.append(policy.scene['table']['height']+policy.settings['obstacle_margin_m']-ca.mmin(policy.gripper_geometry(next_mean[:7])[2,:]))
        table_margin=0. if comparison_mode=='deterministic' else policy.quantile*ca.sqrt(object_cov[2,2]+settings['projection_variance_floor'])
        node_margins.append(table_margin)
        constraints.append(support_height(policy.scene)+policy.scene['object']['size'][2]/2+table_margin-object_position[2])
        margins.append(ca.vertcat(*node_margins))
        if index>0:
            backoff=0. if comparison_mode=='deterministic' else policy.input_quantile*ca.sqrt(ca.diag(ucov)+settings['input_variance_floor'])
            constraints.extend([u[:,index]+backoff-limit,-u[:,index]+backoff-limit])
    objective+=terminal(means[-1],pack(covariances[-1][:10,:10]),ca.MX.zeros(0),ca.MX.zeros(0),stage_parameters[:,-1])
    return {'z':z,'p':parameters,'f':objective,'g':ca.vertcat(*constraints),
            'means':ca.horzcat(*means),'covariances':ca.horzcat(*covariances),
            'object_covariances':ca.horzcat(*object_covariances),'control_covariances':ca.horzcat(*control_covs),
            'gains':ca.horzcat(*feedback),'feedback_parameters':gains,'gain_rows':gain_rows,'parameterization':mode,
            'information':ca.horzcat(*infos),'visibility':ca.horzcat(*visibilities),
            'delivered_capture_steps':delivered,'margins':ca.horzcat(*margins),'state_size':size,
            'comparison_mode':comparison_mode}
