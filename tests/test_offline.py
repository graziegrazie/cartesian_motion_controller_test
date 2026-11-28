#!/usr/bin/env python3
import csv
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np

spec = importlib.util.spec_from_file_location('motion', Path(__file__).resolve().parents[1] / 'scripts/fzi_csv_trajectory.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

class TestOffline(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.urdf = self.root/'source.urdf'
        self.urdf.write_text('<robot name="test"><joint name="world_joint" type="fixed"><parent link="world"/><child link="panda_1_link0"/><origin xyz="0 -0.02 1.0835" rpy="1.5707963267948966 0 0"/></joint></robot>')
        self.csv = self.root/'optimized_trajectory.csv'
        self.columns = ['index','distance_m','x','y','z','tool_qx','tool_qy','tool_qz','tool_qw']+['q_%d'%i for i in range(1,8)]
        self.j = [-1.5,.1,.4,-2.,.7,.7,.6]
        self.rows = [[0,0,.25,-.46,.75,0,0,math.sqrt(.5),math.sqrt(.5),*self.j], [1,.05,.30,-.46,.75,0,0,-math.sqrt(.5),-math.sqrt(.5),*self.j]]
        self.write()
        self.t,self.q=m.fixed_world_from_base(str(self.urdf),'world','panda_1_link0')
    def tearDown(self): self.tmp.cleanup()
    def write(self):
        with self.csv.open('w',newline='') as f:
            w=csv.writer(f);w.writerow(self.columns);w.writerows(self.rows)
    def load(self,offset=.05): return m.read_path(str(self.csv),self.t,self.q,offset,.1,.35)
    def test_named_start_pose_order(self):
        names = ['panda_joint%d'%i for i in range(1,8)]
        mapping = dict(reversed(list(zip(names,self.j))))
        np.testing.assert_allclose(m.named_start_pose(names,mapping),self.j)
    def test_named_start_pose_missing_or_extra(self):
        names = ['panda_joint%d'%i for i in range(1,8)]
        mapping = dict(zip(names,self.j))
        mapping['extra'] = 0
        with self.assertRaises(m.GuardError): m.named_start_pose(names,mapping)
        del mapping['extra']; del mapping[names[0]]
        with self.assertRaises(m.GuardError): m.named_start_pose(names,mapping)
    def test_named_start_pose_nan(self):
        names = ['panda_joint%d'%i for i in range(1,8)]
        mapping = dict(zip(names,self.j)); mapping[names[0]]=float('nan')
        with self.assertRaises(m.GuardError): m.named_start_pose(names,mapping)
    def test_transform_and_offset(self):
        rows=self.load()
        np.testing.assert_allclose(rows[0][2][0],[.25,-.2835,.44],atol=1e-10)
        p,q=rows[0][2]
        np.testing.assert_allclose(m.rotate(self.q,p)+self.t,[.25,-.46,.8],atol=1e-10)
        np.testing.assert_allclose(m.qmul(self.q,q),self.rows[0][5:9],atol=1e-10)
        np.testing.assert_allclose(self.load(0)[0][2][0],[.25,-.3335,.44],atol=1e-10)
    def test_sign_and_speed(self):
        a,b=[r[2] for r in self.load()]
        self.assertAlmostEqual(m.angle(a[1],b[1]),0,places=6)
        p,q=m.interpolate(a,b,.5);np.testing.assert_allclose(p,[.275,-.2835,.44])
        self.assertAlmostEqual(m.angle(a[1],q),0,places=6)
        self.assertAlmostEqual(m.duration(a,b,.01,.1,50),9.375)
        self.assertAlmostEqual(m.smooth(0),0);self.assertAlmostEqual(m.smooth(1),1)
    def test_bad_step(self):
        self.rows[1][2]=1.0;self.write()
        with self.assertRaises(m.GuardError): self.load()
    def test_bad_quaternion(self):
        self.rows[1][8]=0;self.write()
        with self.assertRaises(m.GuardError): self.load()
    def test_missing_col(self):
        self.columns[-1]='bad';self.write()
        with self.assertRaises(m.GuardError): self.load()
    def test_nan(self):
        self.rows[1][2]=float('nan');self.write()
        with self.assertRaises(m.GuardError): self.load()
    def test_nonfixed(self):
        self.urdf.write_text(self.urdf.read_text().replace('type="fixed"','type="revolute"'))
        with self.assertRaises(m.GuardError): m.fixed_world_from_base(str(self.urdf),'world','panda_1_link0')
    def test_xml_source_matches_file(self):
        t,q=m.resolve_source_transform('',self.urdf.read_text(),'world','panda_1_link0',False)
        np.testing.assert_allclose(t,self.t)
        np.testing.assert_allclose(q,self.q)
    def test_file_source_takes_priority(self):
        t,q=m.resolve_source_transform(str(self.urdf),'invalid','world','panda_1_link0',True)
        np.testing.assert_allclose(t,self.t)
        np.testing.assert_allclose(q,self.q)
    def test_auto_source_refused_for_execution(self):
        with self.assertRaises(m.GuardError):
            m.resolve_source_transform('',self.urdf.read_text(),'world','panda_1_link0',True)
    def test_missing_or_wrong_source(self):
        with self.assertRaises(m.GuardError):
            m.resolve_source_transform('','','world','panda_1_link0',False)
        with self.assertRaises(m.GuardError):
            m.resolve_source_transform('',self.urdf.read_text(),'world','missing',False)
        with self.assertRaises(m.GuardError):
            m.resolve_source_transform(str(self.root/'missing.urdf'),self.urdf.read_text(),'world','panda_1_link0',False)
    def test_preview(self):
        rows=self.load();p=self.root/'preview.csv';m.write_preview(str(p),rows)
        with p.open() as f: self.assertEqual(len(list(csv.DictReader(f))),2)

class TestJointStart(unittest.TestCase):
    def setUp(self):
        self.r = m.Runner.__new__(m.Runner)
        r = self.r
        r.fjt, r.motion, r.handle = 'fjt', 'motion', 'handle'
        r.joints = ['panda_joint%d'%i for i in range(1,8)]
        r.controller_ns = ''
        r.get = {'/fjt/type':'position_controllers/JointTrajectoryController', '/fjt/joints':r.joints}.__getitem__
        r.low = np.full(7,-3.); r.high = np.full(7,3.)
        r.settle_speed = .02
        r.state = Mock(return_value=(np.zeros(7),np.zeros(7)))
        r.r = Mock()
        class Request:
            STRICT = 2
        r.SwitchRequest = Request
        self.cs = {n:SimpleNamespace(state='stopped', claimed_resources=[]) for n in (r.fjt,r.motion,r.handle)}
        r.controllers = Mock(return_value=self.cs)
        def switch(req):
            self.cs[r.fjt].state = 'running'
            return SimpleNamespace(ok=True)
        r.switch_srv = Mock(side_effect=switch)

    def test_start_from_stopped(self):
        self.r.prepare_joint_controller()
        req = self.r.switch_srv.call_args.args[0]
        self.assertEqual(req.start_controllers,['fjt'])
        self.assertEqual(req.stop_controllers,[])
        self.assertEqual(req.strictness,2)
        self.assertEqual(self.cs['fjt'].state,'running')

    def test_running_reused(self):
        self.cs['fjt'].state = 'running'
        self.r.prepare_joint_controller()
        self.r.switch_srv.assert_not_called()

    def test_motion_conflict(self):
        self.cs['motion'].state = 'running'
        with self.assertRaises(m.GuardError): self.r.prepare_joint_controller()
        self.r.switch_srv.assert_not_called()

    def test_unknown_joint_conflict(self):
        claim = SimpleNamespace(hardware_interface='hardware_interface::PositionJointInterface', resources=self.r.joints)
        self.cs['other'] = SimpleNamespace(state='running', claimed_resources=[claim])
        with self.assertRaises(m.GuardError): self.r.prepare_joint_controller()
        self.r.switch_srv.assert_not_called()

    def test_missing_fjt(self):
        del self.cs['fjt']
        with self.assertRaises(m.GuardError): self.r.prepare_joint_controller()
        self.r.switch_srv.assert_not_called()


# Read-only dual display tests
p = Path(__file__).resolve().parents[1] / 'scripts' / 'dual_display_joint_state_bridge.py'
spec = importlib.util.spec_from_file_location('bridge', p)
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


def model():
    return '<robot name="dual">' + ''.join(
        '<joint name="panda_%d_joint%d" type="revolute"><limit lower="-3" upper="3"/></joint>' % (a, i)
        for a in (1, 2) for i in range(1, 8)) + '</robot>'


class TestBridge(unittest.TestCase):
    def test_merge(self):
        defaults = bridge.display_positions(model(), [0.5]*7)
        result = bridge.merge_positions(defaults, ['panda_joint%d'%i for i in range(1, 8)], [0.2]*7)
        self.assertEqual(result['panda_1_joint1'], 0.2)
        self.assertEqual(result['panda_2_joint1'], 0.5)
        self.assertEqual(defaults['panda_1_joint1'], 0)

    def test_missing_state(self):
        with self.assertRaises(ValueError):
            bridge.merge_positions(bridge.display_positions(model(), [0]*7), ['panda_joint1'], [0])

    def test_missing_model_joints(self):
        with self.assertRaises(ValueError):
            bridge.display_positions('<robot name="bad"/>', [0]*7)

    def test_invalid_value(self):
        with self.assertRaises(ValueError):
            bridge.merge_positions(bridge.display_positions(model(), [0]*7), ['panda_joint%d'%i for i in range(1, 8)], [float('nan')]*7)


class TestPathDisplay(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / 'path.csv'

    def write(self, data):
        self.path.write_text(data)

    def test_world_offset_and_order(self):
        self.write('index,x,y,z\n0,.25,-.46,.75\n2,.5,-.46,.75\n')
        np.testing.assert_allclose(bridge.read_world_path(str(self.path), .05), [[.25,-.46,.8],[.5,-.46,.8]])
        np.testing.assert_allclose(bridge.read_world_path(str(self.path), 0), [[.25,-.46,.75],[.5,-.46,.75]])

    def test_bad_csv(self):
        for data in ['index,x,y\n0,1,2\n', 'index,x,y,z\n0,1,2,3\n',
                     'index,x,y,z\n0,1,2,3\n0,2,3,4\n',
                     'index,x,y,z\n0,1,2,3\n1,nan,3,4\n']:
            self.write(data)
            with self.assertRaises(ValueError): bridge.read_world_path(str(self.path), 0)

    def test_nonfinite_offset(self):
        with self.assertRaises(ValueError): bridge.read_world_path(str(self.path), float('inf'))

    def test_static_pose(self):
        defaults = bridge.display_positions(model(), [.5]*7)
        pose = {'panda_joint%d'%i: .1*i for i in range(1,8)}
        result = bridge.static_preview_positions(defaults, pose, 'panda')
        self.assertAlmostEqual(result['panda_1_joint7'], .7)
        self.assertEqual(result['panda_2_joint7'], .5)
        self.assertEqual(defaults['panda_1_joint7'], 0.)
        with self.assertRaises(ValueError): bridge.static_preview_positions(defaults, {}, 'panda')


if __name__ == "__main__":
    unittest.main()
