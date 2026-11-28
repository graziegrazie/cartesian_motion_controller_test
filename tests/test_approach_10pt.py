import csv
import importlib.util
from pathlib import Path
import unittest
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('approach',ROOT/'scripts/fzi_gazebo_approach_10pt.py')
m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m)

class Tests(unittest.TestCase):
    def test_indices(self):
        self.assertEqual(m.select_indices(3190),[0,354,709,1063,1417,1772,2126,2480,2835,3189])
        self.assertEqual(m.select_indices(10),list(range(10)))
        with self.assertRaises(ValueError): m.select_indices(9)

    def test_packaged_csv(self):
        p=ROOT/'config/approach_waypoints_10pt.csv'
        rows=m.read_poses(str(p))
        self.assertEqual([r[0] for r in rows],m.select_indices(3190))
        self.assertEqual(rows[0][1],0)
        self.assertEqual(rows[-1][1],63.78)
        with p.open() as f:
            self.assertEqual([float(r['publish_time_s']) for r in csv.DictReader(f)],list(range(0,30,3)))

    def graph(self):
        return ([('/clock',['/gazebo'])],[(m.TARGET,['/gazebo'])],
                [(s,['/gazebo']) for s in ('/gazebo/get_world_properties','/gazebo/get_model_state',m.MANAGER+'/list_controllers',m.MANAGER+'/switch_controller')])

    def test_gazebo_isolation(self):
        uri='http://127.0.0.1:11321'
        m.verify_graph(uri,True,self.graph())
        for bad in ['http://127.0.0.1:11311','http://192.168.1.1:11321']:
            with self.assertRaises(RuntimeError): m.verify_graph(bad,True,self.graph())
        with self.assertRaises(RuntimeError): m.verify_graph(uri,False,self.graph())
        g=self.graph();g[2][-1]=(m.MANAGER+'/switch_controller',['/franka_control'])
        with self.assertRaises(RuntimeError): m.verify_graph(uri,True,g)
        g=self.graph();g[0].append((m.TARGET,['/external']))
        with self.assertRaises(RuntimeError): m.verify_graph(uri,True,g)
        g=self.graph();g[0].append((m.TARGET,['/replay']))
        m.verify_graph(uri,True,g,'/replay')
        g=self.graph();g[1].clear()
        with self.assertRaises(RuntimeError): m.verify_graph(uri,True,g)

    def test_controllers(self):
        a=NS(name=m.FJT,type='position_controllers/JointTrajectoryController',state='running',claimed_resources=[])
        b=NS(name=m.FZI,type='position_controllers/CartesianMotionController',state='initialized',claimed_resources=[])
        m.require_controller_state([a,b],True)
        a.state='stopped';b.state='running'
        m.require_controller_state([a,b],False)
        with self.assertRaises(RuntimeError): m.require_controller_state([a,b],True)
        c=NS(name='my_motion_control_handle',state='initialized',claimed_resources=[])
        with self.assertRaises(RuntimeError): m.require_controller_state([a,b,c],False)

    def test_launch_defaults(self):
        tree=ET.parse(ROOT/'launch/test_approach_10pt_gazebo.launch')
        args={e.attrib['name']:e.attrib['default'] for e in tree.findall('arg')}
        self.assertEqual(args['execute'],'false');self.assertEqual(args['interval_s'],'3.0')

if __name__=='__main__': unittest.main()
