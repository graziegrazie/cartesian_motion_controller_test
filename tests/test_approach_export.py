#!/usr/bin/env python3
"""Offline tests: no ROS, no motion commands."""
import csv
import importlib.util
import math
import os
from pathlib import Path
import tempfile
import unittest
import numpy as np


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


root = Path(__file__).resolve().parents[1]
replay = load(root / 'scripts/fzi_gazebo_replay.py', 'replay')
base = load(os.environ.get('FZI_BASE_SCRIPT', str(root / 'scripts/fzi_csv_trajectory.py')), 'base')


class ExportTest(unittest.TestCase):
    def setUp(self):
        self.a = (np.array([.272, -.384, .560]), base.unit([-.365, .601, -.185, .687]))
        self.b = (np.array([.25, -.28385371, .44405981]), base.unit([-.49980088, .49980088, .50019904, .50019904]))
        self.v, self.w, self.rate = .005, .1, 50.

    def test_same_samples_as_existing_segment(self):
        rows = list(replay.approach_samples(base, self.a, [self.b], self.v, self.w, self.rate))
        n = math.ceil(base.duration(self.a, self.b, self.v, self.w, self.rate)*self.rate)
        self.assertEqual(len(rows), n+1)
        for k, (_, _, t, pose) in enumerate(rows):
            expected = base.interpolate(self.a, self.b, base.smooth(k/n))
            np.testing.assert_allclose(pose[0], expected[0], atol=1e-12)
            self.assertLess(base.angle(pose[1], expected[1]), 1e-7)
            self.assertAlmostEqual(t, k/self.rate)
        for a,b in zip(rows, rows[1:]):
            dp, da = base.errors(a[3],b[3])
            self.assertLessEqual(dp*self.rate, self.v+1e-8)
            self.assertLessEqual(da*self.rate, self.w+1e-8)

    def test_csv_output(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'nested'/'out.csv'
            count = replay.write_approach_csv(str(path), base, self.a, [self.b], self.v, self.w, self.rate, 'panda_link0', 1.25)
            with path.open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), count)
            self.assertEqual(rows[0]['index'], '0')
            self.assertEqual(rows[-1]['frame_id'], 'panda_link0')
            self.assertAlmostEqual(float(rows[0]['start_tf_stamp_s']), 1.25)
            for row, pose in [(rows[0], self.a),(rows[-1],self.b)]:
                np.testing.assert_allclose([float(row['base_'+axis+'_m']) for axis in 'xyz'], pose[0], atol=1e-10)
                q = np.array([float(row['base_q'+axis]) for axis in 'xyzw'])
                self.assertLess(base.angle(q,pose[1]), 1e-5)

    def test_multi_segment(self):
        mid = base.interpolate(self.a, self.b, .4)
        rows = list(replay.approach_samples(base,self.a,[mid,self.b],self.v,self.w,self.rate))
        n1 = math.ceil(base.duration(self.a,mid,self.v,self.w,self.rate)*self.rate)
        self.assertEqual(rows[n1][1],1)
        self.assertEqual(rows[n1+1][1],2)
        np.testing.assert_allclose(rows[n1][3][0],mid[0])
        np.testing.assert_allclose(rows[-1][3][0],self.b[0])

    def test_identical_poses(self):
        rows = list(replay.approach_samples(base,self.a,[self.a],self.v,self.w,self.rate))
        self.assertEqual(len(rows),3)
        for _,_,_,p in rows:
            np.testing.assert_allclose(p[0],self.a[0])


if __name__ == '__main__':
    unittest.main()
