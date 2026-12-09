"""Envelope enclosure, collision rejection and numerical derivative checks."""
import itertools
import unittest
import numpy as np
import mujoco
from scipy.spatial import ConvexHull
from tests import test_joint_directional_mpc as checks
from perception_mpc.controllers.gripper_geometry import make_gripper_geometry


class GripperGeometryChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        checks.JointDirectionalChecks.setUpClass()
        cls.model=checks.JointDirectionalChecks.model
        cls.function,cls.metadata=make_gripper_geometry(cls.model)

    def test_encloses_actual_collision_geometries_across_joints_and_finger_ranges(self):
        m=self.model;d=mujoco.MjData(m);rng=np.random.default_rng(781)
        for _ in range(12):
            q=checks.JointDirectionalChecks.q+rng.uniform(-.3,.3,7)
            d.qpos[:7]=q;d.qpos[7:9]=rng.uniform(0,.04,2);mujoco.mj_forward(m,d)
            hull=ConvexHull(np.asarray(self.function(q)).T)
            for g in self.metadata['geom_ids']:
                if m.geom_type[g]==mujoco.mjtGeom.mjGEOM_MESH:
                    mid=m.geom_dataid[g];start=m.mesh_vertadr[mid]
                    local=m.mesh_vert[start:start+m.mesh_vertnum[mid]]
                else:local=np.array(list(itertools.product([-1,1],repeat=3)))*m.geom_size[g]
                world=local@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g]
                self.assertLessEqual(float(np.max(world@hull.equations[:,:3].T+hull.equations[:,3])),2e-10)

    def policy(self):
        p,*_=checks.JointDirectionalChecks().make(delay=.3,horizon=6,mode='task_space')
        p.gripper_geometry,p.gripper_geometry_metadata=make_gripper_geometry(p.model)
        import casadi as ca
        q=ca.SX.sym('q_envelope',7);points=p.gripper_geometry(q)
        p.gripper_points_jacobian=ca.Function('points_derivative',[q],[points,ca.jacobian(ca.vec(points),q)])
        return p

    def test_constraint_derivatives_and_existing_constraint_layout(self):
        p=self.policy();q=p.reference.q[0]
        values,jac=p.gripper_constraints(q,np.eye(7));jac=np.asarray(jac)
        for k in range(7):
            shift=np.eye(7)[k]*1e-6
            a=np.array(p.gripper_constraints(q+shift,np.eye(7))[0]);b=np.array(p.gripper_constraints(q-shift,np.eye(7))[0])
            np.testing.assert_allclose(jac[:,k],(a-b)/2e-6,rtol=3e-4,atol=1e-6)
        p.held=True;p.prediction_covariances=[np.eye(3)*1e-6 for _ in range(p.n)]
        evaluate,_=p.problem(0,q);value=evaluate(np.zeros(42))
        self.assertEqual(len(value[2]),value[3].shape[0])
        self.assertEqual(value[3].shape[1],42)
        self.assertTrue(np.isfinite(value[3]).all())

    def test_symbolic_envelope_rejects_a_plane_the_old_sphere_allows(self):
        import casadi as ca
        from perception_mpc.controllers.joint_directional_model import build_graph
        p=self.policy();q=p.reference.q[0]
        geometry=p.geometry(q);hand=geometry[4]
        # A public plane 8 cm from the hand origin: the old 5.5 cm sphere
        # leaves 1.5 cm slack, but the actual long hand mesh reaches past it.
        normal=p.data.xmat[p.model.body('hand').id].reshape(3,3)[:,1]
        guess=np.zeros(42);pars,*_=p.policy_parameters(q,0.,guess)
        pars=np.asarray(pars).ravel();offset=63*(p.n+1)+16
        pars[offset+4:offset+7]=normal;pars[offset+7]=normal@hand-.08
        graph=build_graph(p,p.definitions(),comparison_mode='deterministic')
        f=ca.Function('bounded_hand',[graph['z'],graph['p']],[graph['g']])
        z=np.zeros(int(graph['z'].numel()))
        self.assertGreater(float(f(z,pars)[14]),.01)
        p.gripper_geometry=None
        old=build_graph(p,p.definitions(),comparison_mode='deterministic')
        g=ca.Function('old_hand',[old['z'],old['p']],[old['g']])
        self.assertAlmostEqual(float(g(z,pars)[14]),-.015,places=8)


if __name__=='__main__':unittest.main()
