"""Passage geometry, true traversal, activity and width-separated accounting."""
import json
from pathlib import Path
import tempfile
import unittest

import mujoco
import numpy as np

from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC
from perception_mpc.experiments.compare_directional_constraints import projection_metrics
from perception_mpc.experiments.compare_grasp_mpc import episode_metrics
from perception_mpc.experiments.compare_passage_widths import activity_metrics, make_width_report, passage_metrics
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.simulation.experiment import create_episode, run
from perception_mpc.simulation.passage_evaluation import PassageEvaluation
from perception_mpc.simulation.passage_scene import passage_scene, passage_task, reset_wall_clearance


class PassageStudyChecks(unittest.TestCase):
    def setUp(self):
        load=lambda name:json.loads((CONFIG_DIR/name).read_text())
        self.settings=load("passage_study_config.json")
        self.base_scene=load("scene_config.json")
        self.task=passage_task(load("task_config.json"),self.settings)
        self.scene=passage_scene(self.base_scene,.22,self.settings)

    def episode(self):
        return create_episode(self.task,scene_config=self.scene)

    def test_width_geometry_and_nominal_reference_are_controlled(self):
        narrow=passage_scene(self.base_scene,.14,self.settings)
        for scene,width in ((self.scene,.22),(narrow,.14)):
            left,right=scene["obstacles"]
            inner_left=left["position_xy"][0]+left["size"][0]/2
            inner_right=right["position_xy"][0]-right["size"][0]/2
            self.assertAlmostEqual(inner_right-inner_left,width)
        _,_,_,first,_=self.episode()
        _,_,_,second,_=create_episode(self.task,scene_config=narrow)
        np.testing.assert_array_equal(first.q,second.q)
        self.assertEqual(len(first.q),9)
        self.assertEqual(first.command(9.,{"joint_position":np.zeros(7),"joint_velocity":np.zeros(7)})[1],"release")
        self.assertNotIn("passage",self.base_scene)

    def test_reset_fixture_is_clear_and_old_fixture_is_rejected(self):
        for width in self.settings["widths_m"]:
            scene=passage_scene(self.base_scene,width,self.settings)
            model,data,_,_,_=create_episode(self.task,scene_config=scene)
            check=reset_wall_clearance(model,data)
            self.assertGreaterEqual(check["minimum_robot_wall_distance_m"],.01)
            self.assertGreater(check["minimum_object_wall_distance_m"],0.)
        old=passage_scene(self.base_scene,.22,{**self.settings,"center_xy_m":[.27,.06]})
        model,data,_,_,_=create_episode(self.task,scene_config=old)
        self.assertLess(reset_wall_clearance(model,data)["minimum_robot_wall_distance_m"],0.)

    def test_exact_oriented_geometry_distance_is_evaluator_only(self):
        model,data,scene,_,_=self.episode()
        evaluator=PassageEvaluation(model,data,scene)
        address=model.jnt_qposadr[model.joint("object_free").id]
        data.qpos[address:address+3]=[self.settings["center_xy_m"][0],.06,1.07]
        data.qpos[address+3:address+7]=[1,0,0,0]
        data.eq_active[model.equality("transport_grasp").id]=0
        mujoco.mj_forward(model,data)
        evaluator.update(model,data)
        self.assertAlmostEqual(evaluator.minimum_distance,.22/2-.05/2,places=8)

    def scorer(self):
        model,data,scene,_,_=self.episode()
        return PassageEvaluation(model,data,scene)

    def test_valid_passage_requires_entry_exit_and_full_footprint(self):
        score=self.scorer()
        for index,y in enumerate([-.08,.02,.12,.20]):
            score.update_pose(np.array([self.settings["center_xy_m"][0],y,1.07]),np.eye(3),index*.1,.085)
        self.assertTrue(score.report()["valid_traversal"])
        self.assertFalse(score.report()["bypass_detected"])
        incomplete=self.scorer()
        incomplete.update_pose(np.array([self.settings["center_xy_m"][0],.02,1.07]),np.eye(3),.1,.085)
        self.assertFalse(incomplete.report()["valid_traversal"])

    def test_around_wall_and_over_wall_routes_are_not_passages(self):
        for x,z in ((.7,1.07),(self.settings["center_xy_m"][0],1.25)):
            score=self.scorer()
            for index,y in enumerate([-.08,.02,.12,.20]):
                score.update_pose(np.array([x,y,z]),np.eye(3),index*.1,.05)
            self.assertFalse(score.report()["valid_traversal"])
            self.assertTrue(score.report()["bypass_detected"])

    def test_ceiling_derivative_and_slack_audit_match_constraints(self):
        load=lambda name:json.loads((CONFIG_DIR/name).read_text())
        model,data,scene,reference,_=self.episode()
        policy=GraspMotionNMPC(model,scene,reference,.1,load("nmpc_config.json"),load("uncertainty_config.json"),
                               load("belief_mpc_config.json"),load("grasp_prediction_config.json"),"calibrated",
                               json.loads((ROOT/self.settings["motion_covariance_model"]).read_text()))
        q0=data.qpos[:7].copy()
        policy.update_estimate(0.,{"joint_position":q0,"joint_velocity":np.zeros(7),"camera_observations":[]})
        policy.grasp_filter.x[:]=[.01,-.008,.002]
        evaluate,_=policy.problem(.5,q0)
        zero=np.zeros(policy.n*7);constraints=evaluate(zero)[2];jacobian=evaluate(zero)[3]
        numeric=np.zeros_like(jacobian)
        for i in range(len(zero)):
            delta=np.eye(len(zero))[i]*1e-6
            numeric[:,i]=(evaluate(zero+delta)[2]-evaluate(zero-delta)[2])/2e-6
        np.testing.assert_allclose(jacobian,numeric,atol=4e-7,rtol=3e-5)
        policy.audit_constraint_margins(q0)
        slacks=policy.last_constraint_audit
        per_node=14+2*len(scene["obstacles"])+2
        for k in range(policy.n):
            start=k*per_node+14
            expected=[*slacks["object_obstacle"][k],*slacks["hand_obstacle"][k],slacks["table"][k],slacks["ceiling"][k]]
            np.testing.assert_allclose(constraints[start:start+6],expected,atol=1e-12)

    def test_activity_excludes_rejected_hold_plans(self):
        base={"held":True,"constraint_slack_m":{"object_obstacle":[[0.,.02]],"hand_obstacle":[[.01,.02]],"table":[.001],"ceiling":[.1]}}
        rows=[{**base,"candidate_accepted":True},{**base,"candidate_accepted":False}]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory);(path/"belief.json").write_text(json.dumps(rows))
            metrics=activity_metrics(path,.001)
            self.assertEqual(metrics["accepted_held_updates"],1)
            self.assertEqual(metrics["rejected_held_updates"],1)
            self.assertEqual(metrics["object_obstacle_eligible_nodes"],2)
            self.assertEqual(metrics["object_obstacle_active_fraction"],.5)

    def test_widths_and_numerical_failures_are_not_pooled(self):
        rows=[]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory);failed={"numerical_failure":True}
            for width in [.22,.14]:
                for method in self.settings["methods"]:
                    row=episode_metrics(failed,path,{"width_m":width,"scenario":"nominal","controller":method,"grasp_seed":901})
                    row.update(projection_metrics(path,failed));row.update(passage_metrics(failed));row.update(activity_metrics(path,.001))
                    rows.append(row)
        report=make_width_report(rows)
        self.assertEqual(len(report["summary"]),4)
        self.assertEqual(len(report["paired_differences"]),2)
        for summary in report["summary"]:
            self.assertEqual(summary["runs"],1)
            self.assertEqual(summary["unknown_passage_outcomes"],1)
            self.assertEqual(summary["numerical_failures"],1)

    def test_short_run_reports_uncompleted_passage_and_activity(self):
        task={**self.task,"timeout_seconds":.2}
        sensor=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
        sensor.update(process_force_std_n=0.,dropout_interval_s=[0,0])
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)
            result=run(task,path,controller="belief-grasp-directional",uncertainty_settings=sensor,scene_config=self.scene)
            self.assertFalse(result["passage"]["valid_traversal"])
            self.assertIsNotNone(result["passage"]["minimum_object_wall_distance_m"])
            self.assertFalse(result["success"])
            self.assertGreater(activity_metrics(path,.001)["accepted_held_updates"],0)


if __name__=="__main__":unittest.main()
