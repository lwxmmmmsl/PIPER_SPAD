import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'perception/src'))
from piper_spad_perception.geometry import mask_points,leaf_plane,transform_pose
class GeometryTests(unittest.TestCase):
    def test_plane_reprojection(self):
        K=np.array([[200.,0,10],[0,200,10],[0,0,1]])
        d=np.full((20,20),.4);m=np.ones(d.shape,bool)
        points=mask_points(m,d,K)
        self.assertTrue(np.allclose(points[210],[0,0,.4]))
        result=leaf_plane(points)
        self.assertLess(result['rms_residual_m'],1e-10)
        self.assertTrue(np.allclose(result['normal'],[0,0,-1]))
    def test_bad_depth_filtered(self):
        d=np.array([[np.nan,0],[np.inf,.4]])
        self.assertEqual(len(mask_points(np.ones((2,2)),d,np.eye(3))),1)
    def test_degenerate_plane_rejected(self):
        with self.assertRaises(ValueError):leaf_plane(np.zeros((100,3)))
    def test_transform(self):
        T=np.eye(4);T[:3,3]=[1,2,3]
        p,R=transform_pose([0,0,1],np.eye(3),T)
        self.assertTrue(np.allclose(p,[1,2,4]))
        T[0,0]=2
        with self.assertRaises(ValueError):transform_pose([0,0,1],np.eye(3),T)
