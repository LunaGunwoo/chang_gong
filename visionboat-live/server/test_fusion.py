import unittest

from server.fusion import PoseFusion


def pose(x=0, y=0, yaw=0):
    return {'x_m': x, 'y_m': y, 'yaw_deg': yaw}


class PoseFusionTests(unittest.TestCase):
    def test_camera_initializes_even_without_imu_and_imu_cannot_initialize(self):
        fusion = PoseFusion()
        fusion.observe_imu(90, 1000)
        self.assertEqual(fusion.snapshot(1000)['source'], 'waiting')
        self.assertIsNone(fusion.snapshot(1000)['pose'])
        fusion.observe_vision(pose(.25, -.1, 30), None, 1250, 1270)
        state = fusion.snapshot(1270)
        self.assertEqual(state['source'], 'camera')
        self.assertEqual(state['pose'], {**pose(.25, -.1, 30), 'speed_mps': None, 'yaw_rate_dps': None})
        self.assertEqual(state['vision_age_ms'], 20)

    def test_gyro_sign_and_circular_heading_correction_at_camera_time(self):
        fusion = PoseFusion(gyro_z_sign=-1)
        fusion.observe_imu(-20, 1000)
        fusion.observe_vision(pose(yaw=179), None, 1000, 1010)
        fusion.observe_imu(-20, 1100)
        fusion.observe_vision(pose(.02, yaw=-178), None, 1100, 1120)
        fusion.observe_imu(-20, 1200)
        state = fusion.snapshot(1200)
        self.assertEqual(state['source'], 'fused')
        self.assertAlmostEqual(state['yaw_residual_deg'], 1)
        self.assertAlmostEqual(state['pose']['yaw_deg'], -176.45)
        self.assertAlmostEqual(state['pose']['speed_mps'], .2)
        self.assertAlmostEqual(state['pose']['yaw_rate_dps'], 20)
        self.assertEqual(state['skew_ms'], 0)

    def test_integral_interpolates_irregular_samples_and_caps_prediction(self):
        fusion = PoseFusion()
        fusion.observe_vision(pose(), None, 1000, 1000)
        fusion.observe_imu(0, 990)
        fusion.observe_imu(120, 1110)
        # 10°/s at 1000ms; 120°/s at 1110ms; held through 1120ms.
        state = fusion.snapshot(1120)
        self.assertEqual(state['source'], 'predicted')
        self.assertAlmostEqual(state['pose']['yaw_deg'], 8.35)
        self.assertEqual(fusion.snapshot(1250)['source'], 'stale')
        self.assertIsNone(fusion.snapshot(1250)['raw_pose'])
        self.assertIsNone(fusion.snapshot(1250)['pose'])

    def test_loss_latches_and_target_is_independent(self):
        fusion = PoseFusion()
        fusion.observe_vision(pose(.1), {'x_m': .2, 'y_m': .3}, 1000, 1000)
        fusion.observe_vision(None, {'x_m': .21, 'y_m': .31}, 1080, 1090)
        fusion.observe_imu(10, 1090)
        self.assertFalse(fusion.observe_vision(pose(.12), None, 1040, 1100))
        self.assertFalse(fusion.observe_vision(pose(.2), None, 1080, 1101))
        self.assertFalse(fusion.observe_imu(5, 1080))
        state = fusion.snapshot(1101)
        self.assertIsNone(state['pose'])
        self.assertEqual(state['target'], {'x_m': .21, 'y_m': .31})
        self.assertIsNone(fusion.snapshot(2080)['target'])

    def test_one_outlier_leaves_pose_anchored_and_next_good_fix_recovers(self):
        fusion = PoseFusion()
        fusion.observe_vision(pose(), None, 1000, 1010)
        fusion.observe_vision(pose(.6), None, 1090, 1100)
        state = fusion.snapshot(1100)
        self.assertEqual(state['pose']['x_m'], 0)
        self.assertEqual(state['position_residual_m'], .6)
        fusion.observe_vision(pose(.03), None, 1150, 1160)
        self.assertAlmostEqual(fusion.snapshot(1160)['pose']['x_m'], .0246)

    def test_late_fix_and_gyro_gap_do_not_drive_prediction(self):
        fusion = PoseFusion()
        fusion.observe_vision(pose(yaw=45), None, 1000, 1300)
        self.assertIsNone(fusion.snapshot(1300)['pose'])
        fusion.observe_imu(180, 1120)
        fusion.observe_vision(pose(yaw=30), None, 1300, 1300)
        state = fusion.snapshot(1300)
        self.assertEqual(state['source'], 'camera')
        self.assertEqual(state['pose']['yaw_deg'], 30)
        self.assertIsNone(state['pose']['yaw_rate_dps'])

    def test_imu_fallback_integrates_pose_when_apriltag_lost_and_reanchors_on_recovery(self):
        fusion = PoseFusion(imu_fallback_ms=4000)
        fusion.observe_vision(pose(0.0, 0.0, 0.0), None, 1000, 1010)
        # Boat AprilTag disappears on the next frame, IMU continues streaming forward accel + slight turn
        fusion.observe_vision(None, {'x_m': 0.3, 'y_m': 0.2}, 1100, 1110)
        for step in range(1, 11):
            t_ms = 1100 + step * 100
            fusion.observe_imu(10.0, t_ms, accel_xy_mps2=(0.8, 0.0))
        snap = fusion.snapshot(2100)
        self.assertEqual(snap['source'], 'imu_fallback')
        self.assertIsNotNone(snap['pose'])
        self.assertGreater(snap['pose']['x_m'], 0.05)
        self.assertGreater(snap['pose']['yaw_deg'], 5.0)
        self.assertEqual(snap['target'], None)  # target expired after 1000 ms

        # Past imu_fallback_ms window -> expires cleanly to stale
        self.assertEqual(fusion.snapshot(6500)['source'], 'stale')
        self.assertIsNone(fusion.snapshot(6500)['pose'])

        # When AprilTag #0 is seen again, re-anchors immediately to measured camera pose
        fusion.observe_vision(pose(0.25, -0.10, 15.0), None, 6600, 6610)
        recovered = fusion.snapshot(6610)
        self.assertEqual(recovered['source'], 'camera')
        self.assertAlmostEqual(recovered['pose']['x_m'], 0.25)
        self.assertAlmostEqual(recovered['pose']['yaw_deg'], 15.0)

    def test_kinematic_hold_predicts_boat_and_target_without_imu_until_reobserved(self):
        fusion = PoseFusion(imu_fallback_ms=0, target_hold_ms=30000, kinematic_hold_ms=30000)
        fusion.observe_vision(pose(0.0, 0.0, 0.0), {'x_m': 0.10, 'y_m': 0.20}, 1000, 1005)
        fusion.observe_vision(pose(0.05, 0.0, 10.0), {'x_m': 0.12, 'y_m': 0.20}, 1100, 1105)
        fusion.observe_vision(pose(0.12, 0.0, 22.0), {'x_m': 0.15, 'y_m': 0.20}, 1200, 1205)

        # Camera loses both boat and target with no IMU streaming -> retains velocity+accel prediction
        fusion.observe_vision(None, None, 1300, 1305)
        pred = fusion.snapshot(1700)
        self.assertEqual(pred['source'], 'imu_fallback')
        self.assertIsNotNone(pred['pose'])
        self.assertGreater(pred['pose']['x_m'], 0.12)
        self.assertGreater(pred['pose']['yaw_deg'], 22.0)
        self.assertIsNotNone(pred['target'])
        self.assertGreater(pred['target']['x_m'], 0.15)

        # Next real observation re-anchors cleanly
        fusion.observe_vision(pose(-0.08, 0.14, -30.0), {'x_m': -0.20, 'y_m': 0.05}, 1800, 1805)
        reobs = fusion.snapshot(1805)
        self.assertEqual(reobs['source'], 'camera')
        self.assertAlmostEqual(reobs['pose']['x_m'], -0.08)
        self.assertAlmostEqual(reobs['pose']['yaw_deg'], -30.0)
        self.assertAlmostEqual(reobs['target']['x_m'], -0.20)

    def test_hydrodynamic_drag_converges_without_runaway_and_static_target_holds(self):
        fusion = PoseFusion(
            imu_fallback_ms=0,
            target_hold_ms=30000,
            kinematic_hold_ms=30000,
            drag_tau_s=0.55,
            static_target=True,
        )
        fusion.observe_vision(pose(0.0, 0.0, 0.0), {'x_m': 0.25, 'y_m': -0.10}, 1000, 1005)
        fusion.observe_vision(pose(0.04, 0.0, 0.0), {'x_m': 0.26, 'y_m': -0.10}, 1100, 1105)
        fusion.observe_vision(pose(0.08, 0.0, 0.0), {'x_m': 0.25, 'y_m': -0.10}, 1200, 1205)
        snap_obs = fusion.snapshot(1205)
        self.assertIsNotNone(snap_obs['velocity_xy_mps'])
        self.assertAlmostEqual(snap_obs['pos_sigma_m'], 0.015)

        # Lose camera while coasting -> exponential drag brings speed to 0 and converges to finite x (< 0.45m)
        fusion.observe_vision(None, None, 1300, 1305)
        snap_later = fusion.snapshot(11200)
        self.assertEqual(snap_later['source'], 'imu_fallback')
        self.assertLess(snap_later['pose']['speed_mps'], 0.01)
        self.assertLess(snap_later['pose']['x_m'], 0.45)
        self.assertGreater(snap_later['pos_sigma_m'], 0.08)
        self.assertAlmostEqual(snap_later['target']['x_m'], 0.2525, delta=0.01)
        self.assertAlmostEqual(snap_later['target']['y_m'], -0.10, delta=0.01)

    def test_live_boat_outside_pool_is_clamped_inward_and_wild_outlier_rejected(self):
        fusion = PoseFusion(target_hold_ms=30000, kinematic_hold_ms=30000)
        fusion.observe_vision(pose(0.68, 0.0, 0.0), {'x_m': 0.66, 'y_m': 0.0}, 1000, 1005)
        snap = fusion.snapshot(1005)
        self.assertAlmostEqual(snap['pose']['x_m'], 0.58, delta=1e-4)
        self.assertAlmostEqual(snap['target']['x_m'], 0.58, delta=1e-4)

        fusion.observe_vision(pose(1.25, 0.0, 0.0), {'x_m': 1.30, 'y_m': 0.0}, 1080, 1085)
        snap2 = fusion.snapshot(1085)
        self.assertAlmostEqual(snap2['pose']['x_m'], 0.58, delta=1e-4)
        self.assertAlmostEqual(snap2['target']['x_m'], 0.58, delta=1e-4)


if __name__ == '__main__':
    unittest.main()
