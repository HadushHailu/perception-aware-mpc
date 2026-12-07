"""Reproduce a same-belief candidate comparison without running the plant."""

from perception_mpc.paths import CONFIG_DIR
import json

import numpy as np
from scipy.optimize import minimize

from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.controllers.joint_mpc import JointBeliefNMPC
from perception_mpc.simulation.simulation_sensors import SimulationSensors


def main():
    task=json.loads((CONFIG_DIR/"task_config.json").read_text());task["control_period"]=.1
    m,d,scene,reference,_=create_episode(task)
    noise=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
    settings=json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
    risk=json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
    joint=json.loads((CONFIG_DIR/"joint_mpc_config.json").read_text())
    observations=SimulationSensors(m,d,scene,noise,7).observations(m,d,0,.1)
    plans=[];rows=[]
    for frozen in [True,False]:
        p=JointBeliefNMPC(m,scene,reference,.1,settings,noise,risk,joint,freeze=frozen)
        for obs in observations:
            if obs is not None:p.filter.update(obs)
        p.object_offset=p.filter.position-p.geometry(d.qpos[:7])[0]
        evaluate,uref=p.problem(0,d.qpos[:7].copy())
        guess=np.clip(.5*uref,-1.5,1.5).reshape(-1)
        result=minimize(lambda v:evaluate(v)[0],guess,jac=lambda v:evaluate(v)[1],method="SLSQP",
                         bounds=[(-1.5,1.5)]*len(guess),
                         constraints=[{"type":"ineq","fun":lambda v:evaluate(v)[2],"jac":lambda v:evaluate(v)[3]}],
                         options={"ftol":1e-7,"maxiter":80})
        plans.append(result.x)
        history=p.rollout(result.x,d.qpos[:7].copy())
        rows.append({"frozen":frozen,"accepted":bool(result.success),
                     "predicted_tracking_trace_sum":float(sum(np.trace(s["tracking"]) for s in history)),
                     "predicted_estimation_trace_sum":float(sum(np.trace(s["estimation"]) for s in history)),
                     "first_velocity":result.x[:7].tolist(),"velocity_plan":result.x.reshape(p.n,7).tolist()})
    # Evaluate both candidates with the common coupled model, rather than compare
    # a frozen-cost value with a candidate-dependent-cost value.
    coupled,_=p.problem(0,d.qpos[:7].copy())
    for row,plan in zip(rows,plans):
        row["coupled_objective"]=float(coupled(plan)[0])
        row["coupled_minimum_constraint"]=float(np.min(coupled(plan)[2]))
    report={"candidate_comparison":rows,"first_command_difference_rad":float(.1*np.linalg.norm(plans[1][:7]-plans[0][:7])),
            "solver_options":{"ftol":1e-7,"maxiter":80},"joint_settings":joint,
            "description":"Same initial belief and observations; tighter solve tolerance for this offline mechanism check"}
    out=ROOT/"outputs/runs/joint_mpc_v1";out.mkdir(parents=True,exist_ok=True)
    (out/"same_belief_probe.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps({"first_command_difference_rad":report["first_command_difference_rad"],
                      "coupled_objectives":[r["coupled_objective"] for r in rows]},indent=2))


if __name__=="__main__":main()
