"""Run explicitly in the perception environment (requires OpenCV)."""
import json
from pathlib import Path
import sys
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'perception/src'))
from piper_spad_perception.leaf_targets import candidate,associate,project_normal_base_xz,approach_from_positive_x
class Tests(unittest.TestCase):
    def setUp(self):
        self.config=json.loads((ROOT/'config/perception/vision.json').read_text())
        self.mask=np.zeros((60,60),bool);self.mask[10:50,10:50]=True
        self.depth=np.full((60,60),.5);self.K=np.array([[100,0,30],[0,100,30],[0,0,1.]])
    def test_point_on_surface_and_transform(self):
        T=np.eye(4);T[:3,3]=[.1,.2,.3]
        c=candidate(self.mask,self.depth,self.K,T,self.config)
        self.assertTrue(np.allclose(np.array(c['position_camera_m'])+T[:3,3],c['position_base_m']))
        self.assertAlmostEqual(c['position_base_m'][2],.8)
        self.assertTrue(np.allclose(c['normal_base'],[0,0,-1]))
        x,y=c['pixel_xy'];self.assertTrue(self.mask[y,x])
    def test_exact_three_centimetre_inset(self):
        c=candidate(self.mask,self.depth,self.K,np.eye(4),self.config)
        edge=np.array(c['edge_position_camera_m']);point=np.array(c['position_camera_m'])
        self.assertAlmostEqual(np.linalg.norm(point-edge),.03,places=10)
        self.assertLess(point[0],edge[0])
        self.assertEqual(c['edge_pixel_xy'][0],49)
    def test_right_half_normal_ignores_left_depth(self):
        depth=self.depth.copy();depth[:,:30]=.8
        c=candidate(self.mask,depth,self.K,np.eye(4),self.config)
        self.assertTrue(np.allclose(c['normal_camera'],[0,0,-1]))
    def test_tilted_leaf_offset_is_metric(self):
        _,x=np.indices(self.depth.shape)
        depth=.5/(1-.3*(x-30)/100)
        c=candidate(self.mask,depth,self.K,np.eye(4),self.config)
        self.assertAlmostEqual(c['actual_edge_distance_m'],.03,places=10)
        self.assertTrue(np.allclose(c['normal_camera'],np.array([.3,0,-1])/np.sqrt(1.09),atol=1e-6))
    def test_local_normal_ignores_distant_right_half_curvature(self):
        depth=self.depth.copy()
        depth[10:18,30:50]=.56
        depth[42:50,30:50]=.44
        c=candidate(self.mask,depth,self.K,np.eye(4),self.config)
        self.assertEqual(c['normal_region'],'target_local_patch_in_image_right_half')
        self.assertTrue(np.allclose(c['normal_camera'],[0,0,-1]))
        self.assertAlmostEqual(c['actual_edge_distance_m'],.03,places=10)
    def test_leaf_too_small_for_three_cm(self):
        K=self.K.copy();K[0,0]=K[1,1]=1000
        with self.assertRaisesRegex(ValueError,'shorter'):candidate(self.mask,self.depth,K,np.eye(4),self.config)
    def test_segment_cannot_cross_mask_hole(self):
        self.mask[:,45]=False
        with self.assertRaisesRegex(ValueError,'segment'):candidate(self.mask,self.depth,self.K,np.eye(4),self.config)
    def test_project_normal_into_base_xz(self):
        self.assertTrue(np.allclose(project_normal_base_xz([3,8,4]),[.6,0,.8]))
        self.assertTrue(np.allclose(project_normal_base_xz([-3,8,-4]),[-.6,0,-.8]))
    def test_degenerate_projection_rejected(self):
        with self.assertRaises(ValueError):project_normal_base_xz([0,1,0])
    def test_transform_then_project_not_camera_projection(self):
        angle=np.pi/4
        T=np.eye(4);T[:3,:3]=[[1,0,0],[0,np.cos(angle),-np.sin(angle)],[0,np.sin(angle),np.cos(angle)]]
        c=candidate(self.mask,self.depth,self.K,T,self.config)
        self.assertTrue(np.allclose(c['normal_base_raw'],[0,np.sin(angle),-np.cos(angle)]))
        self.assertTrue(np.allclose(c['normal_base'],[0,0,-1]))
    def test_positive_x_approach_and_negative_x_insertion(self):
        point=np.array([.2,.4,.3]);pre=approach_from_positive_x(point,.03)
        self.assertTrue(np.allclose(pre,[.23,.4,.3]))
        self.assertTrue(np.allclose(point-pre,[-.03,0,0]))
    def test_nan_depth_rejected(self):
        with self.assertRaises(ValueError):candidate(self.mask,np.full((60,60),np.nan),self.K,np.eye(4),self.config)
    def test_small_mask_rejected(self):
        with self.assertRaises(ValueError):candidate(np.eye(60,dtype=bool),self.depth,self.K,np.eye(4),self.config)
    def test_invalid_transform_rejected(self):
        T=np.eye(4);T[0,0]=2
        with self.assertRaises(ValueError):candidate(self.mask,self.depth,self.K,T,self.config)
    def test_association_survives_detection_order_change(self):
        m,a=associate({'a':[0,0,0],'b':[1,0,0]},[[1.001,0,0],[.001,0,0]],.02)
        self.assertEqual(m,{0:'b',1:'a'});self.assertFalse(a)
    def test_ambiguous_split_rejected(self):
        m,a=associate({'a':[0,0,0]},[[.001,0,0],[.002,0,0]],.02)
        self.assertEqual(m,{});self.assertEqual(a,{0,1})
    def test_ambiguous_merge_rejected(self):
        m,a=associate({'a':[0,0,0],'b':[.01,0,0]},[[.005,0,0]],.02)
        self.assertEqual(m,{});self.assertEqual(a,{0})
if __name__=='__main__':unittest.main()
