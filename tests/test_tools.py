"""A few checks for calibration, the development viewer and live profile decoding."""
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from mag_calibration import fit,correct,metrics,load
from imu_model import Attitude,Sample
from imu_viewer import Session
from profile_analysis import analyse


class ToolChecks(unittest.TestCase):
    def test_ellipsoid_and_preserved_calibration(self):
        import numpy as np
        rng=np.random.default_rng(7)
        directions=rng.normal(size=(600,3))
        directions/=np.linalg.norm(directions,axis=1)[:,None]
        # Known symmetric distortion includes terms diagonal scaling cannot fix.
        matrix=np.array([[1.1,.12,0],[.12,.95,.04],[0,.04,1.]])
        matrix/=np.linalg.det(matrix)**(1/3)
        raw=(50*directions @ np.linalg.inv(matrix).T+[10,-5,3]).tolist()
        c=fit(raw)
        np.testing.assert_allclose(c['offset_uT'],[10,-5,3],atol=1e-8)
        np.testing.assert_allclose(c['matrix'],matrix,atol=1e-8)
        validation=(50*directions[::-1] @ np.linalg.inv(matrix).T+[10,-5,3]).tolist()
        self.assertTrue(metrics(validation,c)['accepted'])
        self.assertAlmostEqual(sum(x*x for x in correct(raw,c)[0]),2500)
        disturbed=[list(v) for v in validation]
        for v in disturbed[:200]: v[2]+=40
        self.assertFalse(metrics(disturbed,c)['accepted'])
        original=load(Path(__file__).resolve().parents[1]/'calibration/mag.json')
        self.assertEqual(original['sensor'],'QMC5883P')

    def test_development_viewer_and_bias_reuse(self):
        m=Attitude(); m.reference()
        for i in range(125): m.update(Sample(i*20,i,0,(0,0,1),(.1,.2,.3)))
        self.assertTrue(m.ready); bias=m.bias
        m.reference(); m.update(Sample(3000,125,1,(0,0,1),(0,0,20)))
        self.assertTrue(m.ready); self.assertEqual(m.bias,bias)
        args=SimpleNamespace(accel_cal=None,axes='y,-x,z',gyro_only=False,no_bias=False,
              demo=False,log=None,port=None,replay=None,compass=True,mag_axes='y,x,-z')
        s=Session(args); s.consume('# SENSOR v8'); s.consume('# BIAS sensor_mdps=100,200,300; retained until reset')
        self.assertEqual(s.model.bias,(.2,-.1,.3))
        s.consume('FUSE,3000,TRACKING,0,1000,500,0,1,2000')
        s.consume('PROFILE,A,hz=80000000,elapsed_ms=10000,imu_calls=600,imu_cycles=800000,mag_calls=0,mag_cycles=0')
        self.assertEqual(s.bad,0)
        s.consume('# SENSOR v8'); self.assertFalse(s.model.bias_valid)

    def test_live_profile(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'capture.txt'
            path.write_text('# SENSOR v7\nPROFILE,B,hz=80000000,elapsed_ms=10002,imu_calls=600,imu_cycles=800000,mag_calls=500,mag_cycles=1600000\n')
            result=analyse(path)
            self.assertEqual(result['algorithm'],'B')
            self.assertEqual(result['total_processing_ms'],30)
            self.assertAlmostEqual(result['imu']['mean_cycles'],800000/600)
            path.write_text(path.read_text()+'# SENSOR v7\n')
            with self.assertRaises(ValueError): analyse(path)
