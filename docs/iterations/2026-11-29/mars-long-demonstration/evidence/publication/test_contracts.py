"""Source-only poster sampling and view-control contracts, zero dynamics."""
from pathlib import Path
import unittest
import numpy as np
import render
from layout import camera_azimuth,landmarks_for_line

class PosterContracts(unittest.TestCase):
    def test_full_sampling_keeps_actual_terminal_once(self):
        for terminal in [3,40,42189,267893]:
            rows,speed,fps=render.frame_indices(terminal,'full',{})
            self.assertEqual(rows[0],0)
            self.assertEqual(rows[-1],terminal)
            self.assertEqual(np.count_nonzero(rows==terminal),1)
            self.assertTrue(np.all(np.diff(rows)>0))
            self.assertTrue(np.all(np.diff(rows)<=40))
            self.assertEqual((speed,fps),(2.,10))
    def test_goal_window_is_full_ten_seconds_at_twenty_fps(self):
        end=1339.465
        rows,speed,fps=render.frame_indices(500,'goal',{'physical_end_s':end})
        self.assertEqual(rows[-1],round(end/.005))
        self.assertEqual(rows[-1]-rows[0],2000)
        self.assertEqual(len(rows),201)
        self.assertEqual((speed,fps),(1.,20))
        # Unavailable windows stay requested; renderer must produce an explicit card.
        self.assertTrue(np.all(rows>500))
    def test_view_camera_unwraps_and_rate_limits_geometry_jump(self):
        angle=np.radians([179.,-179.,-90.,0.])
        edge=np.column_stack([np.cos(angle),np.sin(angle)])
        line=np.vstack([[0.,0.],np.cumsum(edge,axis=0)])
        segments=np.repeat(np.arange(4),1000)
        yaw=camera_azimuth(line,segments,offset_deg=0.,tau_s=2.,max_rate_deg_s=15.)
        self.assertTrue(np.isfinite(yaw).all())
        self.assertLessEqual(np.max(abs(np.diff(yaw))),.075+1e-12)
        self.assertGreater(yaw[1500],179.)
        self.assertLess(yaw.max()-yaw.min(),200.)
    def test_scenic_landmark_bearing_matches_mujoco_view_direction(self):
        import mujoco
        line=np.array([[0.,0.],[1.,0.]])
        poses=np.tile([0.,0.],(8,1))
        landmarks=np.tile([0.,5.],(2,1))
        yaw=camera_azimuth(line,np.zeros(8,int),actual_xy=poses,landmark_by_vertex=landmarks)
        np.testing.assert_allclose(yaw,90.,atol=1e-12,rtol=0)
        model=mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom type="sphere" size=".1"/></worldbody></mujoco>')
        data=mujoco.MjData(model);scene=mujoco.MjvScene(model,maxgeom=10)
        camera=mujoco.MjvCamera();camera.type=mujoco.mjtCamera.mjCAMERA_FREE;camera.lookat[:]=[0,0,0];camera.azimuth=yaw[0];camera.elevation=-25;camera.distance=3
        mujoco.mjv_updateScene(model,data,mujoco.MjvOption(),None,camera,mujoco.mjtCatBit.mjCAT_ALL,scene)
        forward=np.mean([scene.camera[0].forward,scene.camera[1].forward],axis=0)[:2]
        self.assertGreater(np.dot(forward/np.linalg.norm(forward),[0.,1.]),1.-1e-12)
    def test_landmark_regions_use_nearest_actual_segment(self):
        line=np.array([[0.,0.],[2.,0.],[2.,2.]])
        regions=[dict(start_arc_m=0.,world_xy_m=[10.,0.]),dict(start_arc_m=2.,world_xy_m=[0.,10.])]
        landmarks=landmarks_for_line(line,regions)
        np.testing.assert_array_equal(landmarks,[[10.,0.],[0.,10.],[0.,10.]])
        # Actual location on the first segment selects its landmark regardless of nominal clock.
        yaw=camera_azimuth(line,np.array([0]),actual_xy=np.array([[1.,0.]]),landmark_by_vertex=landmarks)
        np.testing.assert_allclose(yaw,[0.],atol=1e-12,rtol=0)

if __name__=='__main__':unittest.main()
