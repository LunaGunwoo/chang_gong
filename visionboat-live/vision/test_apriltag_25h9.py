import math
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from boat_vision import BoatVision, Calibration
from generate_tags import (
    TAG_FAMILY,
    build_a4_pages,
    build_cardinal_layout,
    flat_tag_corners,
    render_checkerboard_a4,
    render_tag_card,
    write_grayscale_pdf,
)
from laptop_demo import annotate_tags, build_detector, build_parser
from publish import observe


def _detector_25h9():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary, params)


def _camera_look_at(eye, target, up=(0.0, 0.0, 1.0)):
    eye_v = np.asarray(eye, dtype=np.float64)
    target_v = np.asarray(target, dtype=np.float64)
    up_v = np.asarray(up, dtype=np.float64)
    z_cam = target_v - eye_v
    z_cam /= np.linalg.norm(z_cam)
    x_cam = np.cross(z_cam, up_v)
    x_cam /= np.linalg.norm(x_cam)
    y_cam = np.cross(z_cam, x_cam)
    world_from_cam = np.column_stack((x_cam, y_cam, z_cam))
    cam_from_world = world_from_cam.T
    tvec = -cam_from_world @ eye_v
    rvec, _ = cv2.Rodrigues(cam_from_world)
    return rvec, tvec


def _warp_marker_onto_frame(frame, dictionary, marker_id, world_corners, camera_matrix, rvec, tvec, *, scale=4):
    side = 280  # divisible by 7 for 25h9's 7x7 grid
    pad = 70
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, side)
    tile = np.full((side + 2 * pad, side + 2 * pad), 255, dtype=np.uint8)
    tile[pad : pad + side, pad : pad + side] = marker
    tile_bgr = cv2.cvtColor(tile, cv2.COLOR_GRAY2BGR)

    hi_matrix = camera_matrix.copy()
    hi_matrix[:2, :2] *= scale
    hi_matrix[:2, 2] = camera_matrix[:2, 2] * scale + (scale - 1) / 2.0
    pts_3d = np.asarray(world_corners, dtype=np.float64)
    projected_tag, _ = cv2.projectPoints(pts_3d, rvec, tvec, hi_matrix, np.zeros(4))
    dst_tag = projected_tag.reshape(4, 2).astype(np.float32)
    src_tag = np.array(
        [
            [pad - 0.5, pad - 0.5],
            [pad + side - 0.5, pad - 0.5],
            [pad + side - 0.5, pad + side - 0.5],
            [pad - 0.5, pad + side - 0.5],
        ],
        dtype=np.float32,
    )
    homography = cv2.getPerspectiveTransform(src_tag, dst_tag)
    hi_w, hi_h = frame.shape[1] * scale, frame.shape[0] * scale
    warped_hi = cv2.warpPerspective(
        tile_bgr,
        homography,
        (hi_w, hi_h),
        flags=cv2.INTER_AREA,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(220, 220, 220),
    )
    warped = cv2.resize(warped_hi, (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_AREA)
    outer_src = np.array(
        [[[0.0, 0.0], [tile.shape[1] - 1.0, 0.0], [tile.shape[1] - 1.0, tile.shape[0] - 1.0], [0.0, tile.shape[0] - 1.0]]],
        dtype=np.float32,
    )
    dst_pts = (cv2.perspectiveTransform(outer_src, homography).reshape(4, 2) - (scale - 1) / 2.0) / scale
    mask = np.zeros((frame.shape[0], frame.shape[1]), dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.round(dst_pts).astype(np.int32), 255)
    frame[mask == 255] = warped[mask == 255]


class AprilTag25h9Test(unittest.TestCase):
    def test_calibration_defaults_to_25h9_and_validates_id_range(self):
        data = {
            "frame_size_px": [1280, 720],
            "camera_matrix": [[900.0, 0.0, 640.0], [0.0, 900.0, 360.0], [0.0, 0.0, 1.0]],
            "dist_coeffs": [],
            "world_tags": {
                "1": flat_tag_corners((0.6, 0.0, 0.08), 0.08),
                "2": flat_tag_corners((-0.6, 0.0, 0.08), 0.08),
                "3": flat_tag_corners((0.0, -0.6, 0.08), 0.08),
                "4": flat_tag_corners((0.0, 0.6, 0.08), 0.08),
            },
            "boat": {"id": 0, "tag_size_m": 0.06},
        }
        cal = Calibration.from_dict(data)
        self.assertEqual(cal.tag_family, TAG_FAMILY)
        self.assertEqual(sorted(cal.world_tags.keys()), [1, 2, 3, 4])
        self.assertEqual(cal.boat_id, 0)

        bad_id = {**data, "boat": {"id": 35, "tag_size_m": 0.06}}
        with self.assertRaisesRegex(ValueError, "valid for the tag family"):
            Calibration.from_dict(bad_id)

    def test_rendered_tag_cards_decode_exact_id_and_bbox(self):
        detector = _detector_25h9()
        cases = [
            (0, 60.0, "BOAT PRIMARY", True),
            (0, 50.0, "BOAT COMPACT", True),
            (1, 80.0, "EAST (+X)", False),
            (2, 80.0, "WEST (-X)", False),
            (3, 80.0, "SOUTH (-Y)", False),
            (4, 80.0, "NORTH (+Y)", False),
            (20, 60.0, "TARGET (OPTIONAL)", False),
        ]
        for tag_id, size_mm, title, is_boat in cases:
            with self.subTest(tag_id=tag_id, size_mm=size_mm):
                card, (x0, y0, x1, y1) = render_tag_card(tag_id, size_mm, title, is_boat=is_boat)
                corners, ids, _ = detector.detectMarkers(card)
                self.assertIsNotNone(ids)
                self.assertEqual(ids.flatten().tolist(), [tag_id])
                expected = np.array(
                    [[x0, y0], [x1 - 1, y0], [x1 - 1, y1 - 1], [x0, y1 - 1]],
                    dtype=np.float64,
                )
                detected = corners[0].reshape(4, 2)
                max_err = float(np.max(np.abs(detected - expected)))
                self.assertLess(max_err, 1.5)

    def test_a4_pages_decode_and_pdf_writes_valid_stream(self):
        pages = build_a4_pages()
        self.assertEqual(len(pages), 3)
        detector = _detector_25h9()

        _, ids1, _ = detector.detectMarkers(pages[0])
        _, ids2, _ = detector.detectMarkers(pages[1])
        _, ids3, _ = detector.detectMarkers(pages[2])
        self.assertEqual(sorted(ids1.flatten().tolist()), [1, 2])
        self.assertEqual(sorted(ids2.flatten().tolist()), [3, 4])
        self.assertEqual(sorted(ids3.flatten().tolist()), [0, 0, 20])

        with tempfile.TemporaryDirectory() as tmp:
            pdf_path = Path(tmp) / "tags.pdf"
            write_grayscale_pdf(pages, pdf_path)
            raw = pdf_path.read_bytes()
            self.assertTrue(raw.startswith(b"%PDF-1.4\n"))
            self.assertTrue(raw.endswith(b"%%EOF\n"))
            self.assertIn(b"/Count 3", raw)

    def test_flat_tag_corners_order_and_rotation(self):
        corners_0 = flat_tag_corners((1.0, 2.0, 0.5), 0.08, 0.0)
        self.assertEqual(
            corners_0,
            [
                [0.96, 2.04, 0.5],
                [1.04, 2.04, 0.5],
                [1.04, 1.96, 0.5],
                [0.96, 1.96, 0.5],
            ],
        )
        corners_90 = flat_tag_corners((1.0, 2.0, 0.5), 0.08, 90.0)
        self.assertEqual(
            corners_90,
            [
                [0.96, 1.96, 0.5],
                [0.96, 2.04, 0.5],
                [1.04, 2.04, 0.5],
                [1.04, 1.96, 0.5],
            ],
        )

    def test_end_to_end_synthetic_cardinal_25h9_observation(self):
        layout = build_cardinal_layout(
            east_xyz=(0.60, 0.0, 0.08),
            west_xyz=(-0.60, 0.0, 0.08),
            south_xyz=(0.0, -0.60, 0.08),
            north_xyz=(0.0, 0.60, 0.08),
            fixed_mm=80.0,
            boat_mm=60.0,
            water_z_m=0.0,
        )
        camera_matrix = np.array([[900.0, 0.0, 640.0], [0.0, 900.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        cal = Calibration.from_dict(
            {
                **layout,
                "frame_size_px": [1280, 720],
                "camera_matrix": camera_matrix.tolist(),
                "dist_coeffs": [],
            }
        )
        geometry = BoatVision(cal)

        rvec, tvec = _camera_look_at((0.0, -1.15, 1.35), (0.0, 0.0, 0.0))
        frame = np.full((720, 1280, 3), 215, dtype=np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9)

        for marker_id, world_corners in cal.world_tags.items():
            _warp_marker_onto_frame(frame, dictionary, marker_id, world_corners, camera_matrix, rvec, tvec)

        boat_gt = (0.15, -0.10, 35.0)
        target_gt = (-0.20, 0.25)
        boat_corners = flat_tag_corners((boat_gt[0], boat_gt[1], 0.0), 0.06, boat_gt[2])
        target_corners = flat_tag_corners((target_gt[0], target_gt[1], 0.0), 0.06, 0.0)
        _warp_marker_onto_frame(frame, dictionary, 0, boat_corners, camera_matrix, rvec, tvec)
        _warp_marker_onto_frame(frame, dictionary, 20, target_corners, camera_matrix, rvec, tvec)

        boat, target = observe(frame, geometry, target_tag=20, tag_height=0.0, battery=None, min_fixed_tags=2)
        self.assertIsNotNone(boat)
        self.assertIsNotNone(target)
        self.assertLess(math.hypot(boat["x_m"] - boat_gt[0], boat["y_m"] - boat_gt[1]), 0.015)
        yaw_err = ((boat["yaw_deg"] - boat_gt[2] + 180) % 360) - 180
        self.assertLess(abs(yaw_err), 1.0)
        self.assertLess(math.hypot(target["x_m"] - target_gt[0], target["y_m"] - target_gt[1]), 0.005)

    def test_checkerboard_a4_detects_all_inner_corners(self):
        board = render_checkerboard_a4(cols=9, rows=6, square_mm=25.0)
        found, corners = cv2.findChessboardCornersSB(board, (9, 6), cv2.CALIB_CB_NORMALIZE_IMAGE)
        self.assertTrue(found)
        self.assertEqual(corners.reshape(-1, 2).shape, (54, 2))
        with tempfile.TemporaryDirectory() as tmp:
            pdf_path = Path(tmp) / "checkerboard.pdf"
            write_grayscale_pdf([board], pdf_path, landscape=True)
            raw = pdf_path.read_bytes()
            self.assertTrue(raw.startswith(b"%PDF-1.4\n"))
            self.assertTrue(raw.endswith(b"%%EOF\n"))
            self.assertIn(b"841.8898 595.2756", raw)

    def test_laptop_demo_helpers_without_gui(self):
        parser = build_parser()
        cap_args = parser.parse_args(["capture", "--camera", "0", "--cols", "9", "--rows", "6"])
        self.assertEqual(cap_args.command, "capture")
        self.assertEqual(cap_args.cols, 9)
        prev_args = parser.parse_args(["preview", "--camera", "0", "--model", "vision/models/yolo11n.pt"])
        self.assertEqual(prev_args.command, "preview")

        detector = build_detector("DICT_APRILTAG_25h9")
        card, _ = render_tag_card(0, 60.0, "BOAT PRIMARY", is_boat=True)
        bgr = cv2.cvtColor(card, cv2.COLOR_GRAY2BGR)
        corners, ids, _ = detector.detectMarkers(card)
        detected = annotate_tags(bgr, corners, ids)
        self.assertEqual(detected, [0])

    def test_periodic_cardinal_calibration_retains_pose_on_anchor_occlusion(self):
        from vision.boat_vision import default_cardinal_calibration, BoatVision

        cal = default_cardinal_calibration(frame_size_px=(640, 480))
        vision = BoatVision(cal, recalibrate_interval_s=2.0)

        # Simulate overhead camera looking down at water/floor from z = 1.6m
        rvec, _ = cv2.Rodrigues(np.diag([1.0, -1.0, -1.0]))
        tvec = np.array([0.0, 0.0, 1.6], dtype=np.float64)

        def proj(pts):
            out, _ = cv2.projectPoints(np.asarray(pts, dtype=np.float64), rvec, tvec, cal.camera_matrix, cal.dist_coeffs)
            return out.reshape(4, 2)

        boat_half = cal.boat_tag_size_m / 2
        boat_world = np.array([
            [0.10 - boat_half, -0.05 + boat_half, 0.0],
            [0.10 + boat_half, -0.05 + boat_half, 0.0],
            [0.10 + boat_half, -0.05 - boat_half, 0.0],
            [0.10 - boat_half, -0.05 - boat_half, 0.0],
        ])
        all_anchors = {tid: proj(corners) for tid, corners in cal.world_tags.items()}
        frame1 = {**all_anchors, 0: proj(boat_world)}
        est1 = vision.estimate_frame(frame1, now_s=10.0)
        self.assertTrue(est1["calibration"]["calibrated"])
        self.assertEqual(est1["calibration"]["count"], 1)
        self.assertEqual(est1["calibration"]["anchor_tags"], [1, 2, 3, 4])
        self.assertAlmostEqual(est1["boat"]["x_m"], 0.10, delta=0.015)

        # Anchors obscured between periodic ticks -> cached camera extrinsics still locate boat!
        frame2 = {0: proj(boat_world)}
        est2 = vision.estimate_frame(frame2, now_s=10.5)
        self.assertTrue(est2["calibration"]["calibrated"])
        self.assertEqual(est2["calibration"]["count"], 1)
        self.assertAlmostEqual(est2["boat"]["x_m"], 0.10, delta=0.015)

        # Within interval (11.0s < 12.0s) -> does not recalibrate yet
        vision.estimate_frame(frame1, now_s=11.0)
        self.assertEqual(vision.calibration_count, 1)

        # After interval (12.1s >= 12.0s) -> periodically recalibrates from bottom anchors
        est3 = vision.estimate_frame(frame1, now_s=12.1)
        self.assertEqual(est3["calibration"]["count"], 2)
        self.assertEqual(est3["calibration"]["placement_status"], "ok")
        self.assertIsNotNone(est3["calibration"]["camera_pose"])
        self.assertAlmostEqual(est3["calibration"]["camera_pose"]["z_m"], 1.6, delta=0.05)

    def test_dynamic_camera_pose_and_placement_status(self):
        from vision.boat_vision import default_cardinal_calibration, BoatVision

        cal = default_cardinal_calibration(frame_size_px=(640, 480))
        self.assertAlmostEqual(cal.boat_tag_size_m, 0.08)
        tag1_centroid = cal.world_tags[1].mean(axis=0)
        self.assertAlmostEqual(float(tag1_centroid[0]), 0.5203, delta=1e-4)
        self.assertAlmostEqual(float(tag1_centroid[1]), 0.0, delta=1e-4)
        self.assertAlmostEqual(float(tag1_centroid[2]), -0.21, delta=1e-4)
        vision = BoatVision(cal, recalibrate_interval_s=0.25)

        # Uncalibrated with zero tags -> placement_status='error'
        est_empty = vision.estimate_frame({}, now_s=1.0)
        self.assertEqual(est_empty["calibration"]["placement_status"], "error")
        self.assertEqual(est_empty["calibration"]["missing_anchor_tags"], [1, 2, 3, 4])
        self.assertIsNone(est_empty["calibration"]["camera_pose"])

        # Oblique camera located at (-0.6, -0.6, 1.3) looking at (0, 0, -0.1)
        cam_pos = np.array([-0.6, -0.6, 1.3], dtype=np.float64)
        fwd = np.array([0.0, 0.0, -0.1]) - cam_pos
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
        right /= np.linalg.norm(right)
        down = np.cross(fwd, right)
        R_world_from_cam = np.column_stack([right, down, fwd])
        R = R_world_from_cam.T
        tvec = -R @ cam_pos
        rvec, _ = cv2.Rodrigues(R)

        def proj(pts):
            out, _ = cv2.projectPoints(np.asarray(pts, dtype=np.float64), rvec, tvec, cal.camera_matrix, cal.dist_coeffs)
            return out.reshape(4, 2)

        all_anchors = {tid: proj(corners) for tid, corners in cal.world_tags.items()}
        est_full = vision.estimate_frame(all_anchors, now_s=2.0)
        self.assertEqual(est_full["calibration"]["placement_status"], "ok")
        cp = est_full["calibration"]["camera_pose"]
        self.assertAlmostEqual(cp["x_m"], -0.6, delta=0.05)
        self.assertAlmostEqual(cp["y_m"], -0.6, delta=0.05)
        self.assertAlmostEqual(cp["z_m"], 1.3, delta=0.05)
        self.assertAlmostEqual(cp["pan_deg"], 45.0, delta=3.0)
        self.assertLess(cp["tilt_deg"], -30.0)

        # Only 2 tags visible -> placement_status='partial' and lists missing tags
        est_partial = vision.estimate_frame({1: all_anchors[1], 3: all_anchors[3]}, now_s=2.1)
        self.assertEqual(est_partial["calibration"]["placement_status"], "partial")
        self.assertEqual(est_partial["calibration"]["missing_anchor_tags"], [2, 4])

    def test_orientation_invariant_floor_tags_calibrate_multi_tag_pose(self):
        from vision.boat_vision import BoatVision, _rot_corners_z, default_cardinal_calibration

        cal = default_cardinal_calibration(frame_size_px=(640, 480))
        vision = BoatVision(cal, recalibrate_interval_s=0.25)

        cam_pos = np.array([0.65, -0.20, 0.55], dtype=np.float64)
        fwd = np.array([0.0, 0.0, -0.20]) - cam_pos
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
        right /= np.linalg.norm(right)
        down = np.cross(fwd, right)
        r_world_from_cam = np.column_stack([right, down, fwd])
        r = r_world_from_cam.T
        tvec = -r @ cam_pos
        rvec, _ = cv2.Rodrigues(r)

        def proj(pts):
            out, _ = cv2.projectPoints(np.asarray(pts, dtype=np.float64), rvec, tvec, cal.camera_matrix, cal.dist_coeffs)
            return out.reshape(4, 2)

        pts1_rot = _rot_corners_z(cal.world_tags[1], math.radians(80.0))
        pts2_rot = _rot_corners_z(cal.world_tags[2], math.radians(-12.0))
        est = vision.estimate_frame({1: proj(pts1_rot), 2: proj(pts2_rot)}, now_s=1.0)

        cal_out = est["calibration"]
        self.assertTrue(cal_out["calibrated"])
        self.assertEqual(cal_out["anchor_tags"], [1, 2])
        self.assertEqual(cal_out["placement_status"], "partial")
        self.assertEqual(cal_out["missing_anchor_tags"], [3, 4])
        cp = cal_out["camera_pose"]
        self.assertIsNotNone(cp)
        self.assertAlmostEqual(cp["x_m"], 0.65, delta=0.05)
        self.assertAlmostEqual(cp["y_m"], -0.20, delta=0.05)
        self.assertAlmostEqual(cp["z_m"], 0.55, delta=0.05)
        expected_pan = math.degrees(math.atan2(fwd[1], fwd[0]))
        expected_tilt = math.degrees(math.asin(fwd[2]))
        pan_diff = ((cp["pan_deg"] - expected_pan + 180.0) % 360.0) - 180.0
        self.assertLess(abs(pan_diff), 3.0)
        self.assertAlmostEqual(cp["tilt_deg"], expected_tilt, delta=3.0)

    def test_pantilt_tracking_step_deadband_polarity_and_limits(self):
        from camera_stream import (
            DEFAULT_PAN_SIGN,
            DEFAULT_SWAP_AXES,
            DEFAULT_TILT_SIGN,
            compute_pantilt_step,
        )

        limits = {"pan_min_deg": 45.0, "pan_max_deg": 135.0, "tilt_min_deg": 0.0, "tilt_max_deg": 180.0}

        # Inside deadband around center -> stays stationary
        pan, tilt, err_px, _ = compute_pantilt_step(
            target_px=(325.0, 244.0),
            frame_size=(640, 480),
            current_pan_deg=90.0,
            current_tilt_deg=90.0,
            limits=limits,
        )
        self.assertEqual(pan, 90.0)
        self.assertEqual(tilt, 90.0)
        self.assertEqual(err_px, (5.0, 4.0))

        # Target to right (+x) and lower (+y) with swap_axes=False
        pan, tilt, _, _ = compute_pantilt_step(
            target_px=(480.0, 360.0),
            frame_size=(640, 480),
            current_pan_deg=90.0,
            current_tilt_deg=90.0,
            limits=limits,
            swap_axes=False,
        )
        self.assertEqual(pan > 90.0, DEFAULT_PAN_SIGN > 0)
        self.assertEqual(tilt > 90.0, DEFAULT_TILT_SIGN > 0)
        self.assertLessEqual(abs(pan - 90.0), 0.5)
        self.assertLessEqual(abs(tilt - 90.0), 0.5)

        # Invert flags flip signs
        pan_inv, tilt_inv, _, _ = compute_pantilt_step(
            target_px=(480.0, 360.0),
            frame_size=(640, 480),
            current_pan_deg=90.0,
            current_tilt_deg=90.0,
            limits=limits,
            invert_pan=True,
            invert_tilt=True,
            swap_axes=False,
        )
        self.assertEqual(pan_inv < 90.0, DEFAULT_PAN_SIGN > 0)
        self.assertEqual(tilt_inv < 90.0, DEFAULT_TILT_SIGN > 0)

        # Swapped 90-deg mode routes image Y error to Pan and X error to Tilt
        pan_swap, tilt_swap, _, _ = compute_pantilt_step(
            target_px=(480.0, 240.0),
            frame_size=(640, 480),
            current_pan_deg=90.0,
            current_tilt_deg=90.0,
            limits=limits,
            swap_axes=True,
        )
        self.assertEqual(pan_swap, 90.0)
        self.assertNotEqual(tilt_swap, 90.0)

        # Extreme offset near upper/lower servo bounds clamps strictly inside limits
        pan_edge = 134.8 if DEFAULT_PAN_SIGN > 0 else 45.2
        tilt_edge = 179.8 if DEFAULT_TILT_SIGN > 0 else 0.2
        pan_clamped, tilt_clamped, _, _ = compute_pantilt_step(
            target_px=(640.0, 480.0),
            frame_size=(640, 480),
            current_pan_deg=pan_edge,
            current_tilt_deg=tilt_edge,
            limits=limits,
            swap_axes=False,
        )
        self.assertEqual(pan_clamped, 135.0 if DEFAULT_PAN_SIGN > 0 else 45.0)
        self.assertEqual(tilt_clamped, 180.0 if DEFAULT_TILT_SIGN > 0 else 0.0)

    def test_pantilt_tracker_chases_id0_over_bridge(self):
        import json
        import threading
        import time
        from urllib.request import ProxyHandler, build_opener

        from camera_stream import (
            DEFAULT_PAN_SIGN,
            DEFAULT_TILT_SIGN,
            _PanTiltTracker,
        )
        from server.bridge import Application, make_server

        app = Application({"PANTILT_MODE": "mock"})
        httpd = make_server(app, port=0)
        port = httpd.server_address[1]
        server_thread = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        server_thread.start()
        tracker = _PanTiltTracker(api_url=f"http://127.0.0.1:{port}/api/vision", target_id=0, enabled=True)
        opener = build_opener(ProxyHandler({}))
        try:
            deadline = time.monotonic() + 3.0
            snap = tracker.snapshot()
            while time.monotonic() < deadline:
                tracker.update_observation(time.monotonic(), (520.0, 380.0), (640, 480))
                time.sleep(0.14)
                snap = tracker.snapshot()
                if snap["commands_sent"] >= 1 and snap["locked"]:
                    break

            self.assertTrue(snap["connected"])
            self.assertTrue(snap["locked"])
            self.assertGreaterEqual(snap["commands_sent"], 1)
            self.assertEqual(snap["pan_deg"] > 90.0, DEFAULT_PAN_SIGN > 0)
            self.assertEqual(snap["tilt_deg"] > 90.0, DEFAULT_TILT_SIGN > 0)

            with opener.open(f"http://127.0.0.1:{port}/api/pantilt/status", timeout=1.0) as resp:
                bridge_pt = json.loads(resp.read().decode("utf-8"))
            self.assertTrue(bridge_pt["connected"])
            self.assertAlmostEqual(bridge_pt["pan_deg"], snap["pan_deg"], places=1)
            self.assertAlmostEqual(bridge_pt["tilt_deg"], snap["tilt_deg"], places=1)

            # Disabling releases PWM session cleanly
            tracker.configure(enabled=False)
            release_deadline = time.monotonic() + 1.5
            while time.monotonic() < release_deadline:
                if not tracker.snapshot()["connected"]:
                    break
                time.sleep(0.05)
            self.assertFalse(tracker.snapshot()["connected"])
        finally:
            tracker.stop()
            httpd.shutdown()
            httpd.server_close()
            app.close()

    def test_smooth_gimbal_ease_in_accel_limit_and_deceleration(self):
        from camera_stream import SPEED_PRESETS, compute_smooth_gimbal_step

        limits = {"pan_min_deg": 45.0, "pan_max_deg": 135.0, "tilt_min_deg": 0.0, "tilt_max_deg": 180.0}

        # Inside 2 deg deadband around center (~8 px -> ~1 deg) -> no acceleration or motion
        p, t, vp, vt, err_px, _ = compute_smooth_gimbal_step(
            target_px=(328.0, 246.0),
            frame_size=(640, 480),
            current_pan_deg=90.0,
            current_tilt_deg=90.0,
            vel_pan_dps=0.0,
            vel_tilt_dps=0.0,
            dt_s=0.05,
            limits=limits,
        )
        self.assertEqual((p, t, vp, vt), (90.0, 90.0, 0.0, 0.0))
        self.assertEqual(err_px, (8.0, 6.0))

        # Acceleration on first 50 ms step is bounded strictly by max_accel * dt (zero snap!)
        p1, t1, vp1, vt1, _, _ = compute_smooth_gimbal_step(
            target_px=(560.0, 400.0),
            frame_size=(640, 480),
            current_pan_deg=90.0,
            current_tilt_deg=90.0,
            vel_pan_dps=0.0,
            vel_tilt_dps=0.0,
            dt_s=0.05,
            limits=limits,
            speed="normal",
        )
        max_dv = SPEED_PRESETS["normal"]["max_accel"] * 0.05
        self.assertGreater(vp1, 0.0)
        self.assertLessEqual(vp1, max_dv + 1e-6)
        self.assertGreater(p1, 90.0)
        self.assertLess(p1 - 90.0, 0.25)

        # After 10 smooth ticks, fast preset cruises faster than slow preset
        def cruise_speed(mode: str) -> float:
            pan_c, tilt_c, vp_c, vt_c = 90.0, 90.0, 0.0, 0.0
            for _ in range(10):
                pan_c, tilt_c, vp_c, vt_c, _, _ = compute_smooth_gimbal_step(
                    target_px=(580.0, 240.0),
                    frame_size=(640, 480),
                    current_pan_deg=pan_c,
                    current_tilt_deg=tilt_c,
                    vel_pan_dps=vp_c,
                    vel_tilt_dps=vt_c,
                    dt_s=0.05,
                    limits=limits,
                    speed=mode,
                )
            return abs(vp_c)

        self.assertGreater(cruise_speed("fast"), cruise_speed("slow") * 1.8)

        # Losing target (target_px=None) smoothly decelerates velocity toward zero rather than stopping abruptly
        _, _, vp_dec, vt_dec, _, _ = compute_smooth_gimbal_step(
            target_px=None,
            frame_size=(640, 480),
            current_pan_deg=95.0,
            current_tilt_deg=95.0,
            vel_pan_dps=20.0,
            vel_tilt_dps=-15.0,
            dt_s=0.05,
            limits=limits,
            speed="normal",
        )
        self.assertGreater(vp_dec, 10.0)
        self.assertLess(vp_dec, 20.0)
        self.assertGreater(vt_dec, -15.0)
        self.assertLess(vt_dec, 0.0)

        # Clamping at servo limit zeroes velocity (no integrator windup)
        p_lim, _, vp_lim, _, _, _ = compute_smooth_gimbal_step(
            target_px=(640.0, 240.0),
            frame_size=(640, 480),
            current_pan_deg=134.9,
            current_tilt_deg=90.0,
            vel_pan_dps=25.0,
            vel_tilt_dps=0.0,
            dt_s=0.05,
            limits=limits,
        )
        self.assertEqual(p_lim, 135.0)
        self.assertEqual(vp_lim, 0.0)

    def test_calibration_lock_freezes_camera_pose_while_tracking_boat_and_target(self):
        from vision.boat_vision import BoatVision, default_cardinal_calibration

        cal = default_cardinal_calibration(frame_size_px=(640, 480))
        vision = BoatVision(cal, recalibrate_interval_s=0.25)

        def make_cam(pos_xyz):
            cam_pos = np.asarray(pos_xyz, dtype=np.float64)
            fwd = np.array([0.0, 0.0, -0.21]) - cam_pos
            fwd /= np.linalg.norm(fwd)
            right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
            right /= np.linalg.norm(right)
            down = np.cross(fwd, right)
            r = np.column_stack([right, down, fwd]).T
            tvec = -r @ cam_pos
            rvec, _ = cv2.Rodrigues(r)
            return rvec, tvec

        def proj(pts, rvec, tvec):
            out, _ = cv2.projectPoints(np.asarray(pts, dtype=np.float64), rvec, tvec, cal.camera_matrix, cal.dist_coeffs)
            return out.reshape(4, 2)

        rv_a, tv_a = make_cam([0.45, -0.15, 0.68])
        anchors_a = {tid: proj(corners, rv_a, tv_a) for tid, corners in cal.world_tags.items()}
        est_a = vision.estimate_frame(anchors_a, now_s=1.0)
        pose_a = dict(est_a["calibration"]["camera_pose"])
        count_a = est_a["calibration"]["count"]

        vision.set_calibration_locked(True)

        # Move camera B anchors + move boat & target under pose A -> camera pose must remain frozen at A!
        rv_b, tv_b = make_cam([-0.40, 0.20, 0.72])
        anchors_b = {1: proj(cal.world_tags[1], rv_b, tv_b)}  # single corrupted tag on floor
        half = cal.boat_tag_size_m / 2
        boat_world = np.array([
            [0.12 - half, 0.08 + half, 0.0],
            [0.12 + half, 0.08 + half, 0.0],
            [0.12 + half, 0.08 - half, 0.0],
            [0.12 - half, 0.08 - half, 0.0],
        ])
        target_px_arr, _ = cv2.projectPoints(
            np.array([[-0.18, 0.22, 0.0]], dtype=np.float64),
            rv_a,
            tv_a,
            cal.camera_matrix,
            cal.dist_coeffs,
        )
        tpx = tuple(float(v) for v in target_px_arr.reshape(2))
        est_locked = vision.estimate_frame({**anchors_b, 0: proj(boat_world, rv_a, tv_a)}, tpx, now_s=2.0)

        self.assertTrue(est_locked["calibration"]["locked"])
        self.assertEqual(est_locked["calibration"]["placement_status"], "ok")
        self.assertEqual(est_locked["calibration"]["count"], count_a)
        self.assertEqual(est_locked["calibration"]["camera_pose"], pose_a)
        self.assertIsNotNone(est_locked["boat"])
        self.assertAlmostEqual(est_locked["boat"]["x_m"], 0.12, delta=0.02)
        self.assertAlmostEqual(est_locked["boat"]["y_m"], 0.08, delta=0.02)
        self.assertIsNotNone(est_locked["target"])
        self.assertAlmostEqual(est_locked["target"]["x_m"], -0.18, delta=0.02)
        self.assertAlmostEqual(est_locked["target"]["y_m"], 0.22, delta=0.02)

        # Pan-Tilt servo motion while locked keeps mount (x, y, z) fixed and rotates pan/tilt cleanly
        vision.set_calibration_locked(True, servo_pan_deg=90.0, servo_tilt_deg=90.0)
        vision.update_locked_servo_angles(100.0, 95.0)
        est_panned = vision.estimate_frame({}, now_s=2.2)
        panned_pose = est_panned["calibration"]["camera_pose"]
        self.assertAlmostEqual(panned_pose["x_m"], pose_a["x_m"], places=5)
        self.assertAlmostEqual(panned_pose["y_m"], pose_a["y_m"], places=5)
        self.assertAlmostEqual(panned_pose["z_m"], pose_a["z_m"], places=5)
        self.assertGreater(abs(panned_pose["pan_deg"] - pose_a["pan_deg"]), 5.0)
        self.assertGreater(abs(panned_pose["tilt_deg"] - pose_a["tilt_deg"]), 2.0)

        # Explicit force_recalibrate=True updates even while locked
        anchors_b_full = {tid: proj(corners, rv_b, tv_b) for tid, corners in cal.world_tags.items()}
        est_forced = vision.estimate_frame(anchors_b_full, now_s=2.5, force_recalibrate=True)
        self.assertTrue(est_forced["calibration"]["locked"])
        self.assertEqual(est_forced["calibration"]["count"], count_a + 1)
        self.assertAlmostEqual(est_forced["calibration"]["camera_pose"]["x_m"], -0.40, delta=0.05)

    def test_pink_rule_detector_and_target_pixel_ignores_tag_interior(self):
        from vision.camera_stream import _extract_target_pixel, available_models
        from vision.detect_pink import PinkDetector

        models = available_models()
        self.assertTrue(any(m["key"] == "pink-rule" for m in models))

        # Synthetic water frame (dark blue-teal) + white glare + bright pink victim blob
        frame = np.full((480, 640, 3), (75, 55, 25), dtype=np.uint8)
        cv2.circle(frame, (120, 120), 25, (245, 245, 245), -1)  # pure white glare
        cv2.ellipse(frame, (360, 260), (26, 22), 0, 0, 360, (175, 65, 235), -1)  # pink victim (BGR)

        detector = PinkDetector()
        box = detector.detect(frame)
        self.assertIsNotNone(box)
        x1, y1, x2, y2 = box
        self.assertGreater(x2, 330)
        self.assertLess(x1, 390)

        px = _extract_target_pixel(None, {}, rule_box=box)
        self.assertIsNotNone(px)
        self.assertAlmostEqual(px[0], (x1 + x2) / 2.0, places=3)
        self.assertAlmostEqual(px[1], float(y2), places=3)

        # If box center falls inside a detected AprilTag polygon, ignore it
        covering_tag = {
            1: np.array([[x1 - 20, y1 - 20], [x2 + 20, y1 - 20], [x2 + 20, y2 + 20], [x1 - 20, y2 + 20]], dtype=np.float32)
        }
        self.assertIsNone(_extract_target_pixel(None, covering_tag, rule_box=box))

    def test_vision_session_recorder_writes_raw_pngs_and_frame_json(self):
        import json
        import tempfile
        from pathlib import Path
        from vision.detect_pink import PinkDetector
        from vision.session_recorder import VisionSessionRecorder

        with tempfile.TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            recorder = VisionSessionRecorder(
                root,
                width=640,
                height=480,
                detector="pink-rule",
                camera=3,
                write_labels=True,
                session_name="unit_pink_session",
            )
            detector = PinkDetector()
            raw_frames: list[np.ndarray] = []

            for idx in range(5):
                frame = np.full((480, 640, 3), (70, 52, 24), dtype=np.uint8)
                # Put distinct pixel marker per frame so bit-exact raw verification catches any mixup
                frame[0, idx] = (10 + idx, 20 + idx, 30 + idx)
                if idx in (0, 1, 2, 4):
                    cv2.ellipse(frame, (260 + idx * 15, 250), (24, 20), 0, 0, 360, (175, 65, 235), -1)
                raw_frames.append(frame.copy())
                box = detector.detect(frame)
                ignored = idx == 4
                recorder.record_frame(
                    frame,
                    detector="pink-rule",
                    bbox_xyxy=box,
                    water_contact_px=((box[0] + box[2]) / 2.0, float(box[3])) if (box and not ignored) else None,
                    ignored_inside_tag=ignored,
                    tags=[1, 2] if idx == 4 else [1],
                    t_mono_s=idx * 0.04,
                )

            summary = recorder.stop()
            sdir = Path(summary["session_dir"])
            self.assertEqual(summary["frames_saved"], 5)
            self.assertEqual(summary["frames_detected"], 3)
            self.assertEqual(summary["dropped"], 0)
            self.assertTrue((sdir / "data.yaml").is_file())

            for idx, expected in enumerate(raw_frames):
                img_path = sdir / "images" / f"{idx}.png"
                self.assertTrue(img_path.is_file())
                loaded = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
                self.assertTrue(np.array_equal(loaded, expected), f"raw PNG {idx}.png must match source frame bit-for-bit")
                lbl_text = (sdir / "labels" / f"{idx}.txt").read_text(encoding="utf-8")
                if idx in (0, 1, 2):
                    self.assertTrue(lbl_text.startswith("0 "))
                else:
                    self.assertEqual(lbl_text, "")

            payload = json.loads((sdir / "detections.json").read_text(encoding="utf-8"))
            self.assertEqual(len(payload["frames"]), 5)
            for idx, rec in enumerate(payload["frames"]):
                self.assertEqual(rec["frame_idx"], idx)
                self.assertEqual(rec["image"], f"images/{idx}.png")
            self.assertTrue(payload["frames"][0]["detected"])
            self.assertIsNotNone(payload["frames"][0]["bbox_xyxy"])
            self.assertIsNotNone(payload["frames"][0]["bbox_yolo_norm"])
            self.assertFalse(payload["frames"][3]["detected"])
            self.assertIsNone(payload["frames"][3]["bbox_xyxy"])
            self.assertTrue(payload["frames"][4]["ignored_inside_tag"])

    def test_export_pink_session_from_synthetic_video(self):
        import json
        import tempfile
        from pathlib import Path
        from vision.export_pink_session import export_video_to_session

        with tempfile.TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            vid_path = root / "sample.mp4"
            out_dir = root / "exported_session"
            writer = cv2.VideoWriter(str(vid_path), cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (640, 480))
            self.assertTrue(writer.isOpened())
            try:
                for i in range(6):
                    frame = np.full((480, 640, 3), (75, 55, 25), dtype=np.uint8)
                    if i < 4:
                        cv2.ellipse(frame, (300 + i * 10, 260), (26, 22), 0, 0, 360, (175, 65, 235), -1)
                    writer.write(frame)
            finally:
                writer.release()

            summary = export_video_to_session(vid_path, out_dir, preview=True, write_labels=True)
            self.assertEqual(summary["frames_saved"], 6)
            self.assertGreaterEqual(summary["frames_detected"], 4)
            self.assertTrue((out_dir / "preview.mp4").is_file())
            self.assertTrue((out_dir / "images" / "0.png").is_file())
            self.assertTrue((out_dir / "images" / "5.png").is_file())
            data = json.loads((out_dir / "detections.json").read_text(encoding="utf-8"))
            self.assertEqual(len(data["frames"]), 6)

    def test_rescue_yolo_catalog_and_optional_ncnn_inference(self):
        from pathlib import Path
        from vision.camera_stream import available_models
        from vision.detect_yolo import YoloDetector, ncnn as ncnn_mod

        models = available_models()
        self.assertTrue(any(m["key"] == "rescue-yolo" for m in models))
        if ncnn_mod is None:
            return

        det = YoloDetector()
        blank = np.full((480, 640, 3), 25, dtype=np.uint8)
        self.assertIsNone(det.predict(blank))

        sample_img = Path(__file__).resolve().parent.parent / "logs" / "vision_sessions" / "session_20261208_010500_67719d" / "images" / "0.png"
        if sample_img.is_file():
            frame = cv2.imread(str(sample_img), cv2.IMREAD_COLOR)
            self.assertIsNotNone(frame)
            pred = det.predict(frame)
            if pred is not None:
                x1, y1, x2, y2 = pred.box
                h, w = frame.shape[:2]
                self.assertTrue(0 <= x1 < x2 <= w)
                self.assertTrue(0 <= y1 < y2 <= h)
                self.assertGreater(pred.confidence, 0.0)
                self.assertLessEqual(pred.confidence, 1.0)

    def test_rotate_frame_unrotate_point_and_portrait_calibration(self):
        from vision.boat_vision import BoatVision, default_cardinal_calibration, scale_calibration
        from vision.camera_stream import _extract_target_pixel, _rotate_frame, _unrotate_point

        raw = np.zeros((480, 640, 3), dtype=np.uint8)
        raw[120, 410] = (11, 222, 33)
        rot90 = _rotate_frame(raw, 90)
        self.assertEqual(rot90.shape, (640, 480, 3))
        ys, xs = np.where((rot90[:, :, 0] == 11) & (rot90[:, :, 1] == 222) & (rot90[:, :, 2] == 33))
        self.assertEqual(len(xs), 1)
        ux, uy = _unrotate_point((float(xs[0]), float(ys[0])), (640, 480), 90)
        self.assertEqual((ux, uy), (410.0, 120.0))

        for deg in (0, 90, 180, 270):
            marker = np.zeros((480, 640, 3), dtype=np.uint8)
            marker[180, 275] = (5, 250, 9)
            r = _rotate_frame(marker, deg)
            ry, rx = np.where(r[:, :, 1] == 250)
            self.assertEqual(_unrotate_point((float(rx[0]), float(ry[0])), (640, 480), deg), (275.0, 180.0))

        base_cal = default_cardinal_calibration(frame_size_px=(640, 480))
        portrait_cal = scale_calibration(base_cal, (480, 640))
        self.assertEqual(portrait_cal.frame_size_px, (480, 640))
        self.assertAlmostEqual(float(portrait_cal.camera_matrix[0, 0]), float(portrait_cal.camera_matrix[1, 1]), places=5)
        self.assertAlmostEqual(float(portrait_cal.camera_matrix[0, 2]), 240.0, places=5)
        self.assertAlmostEqual(float(portrait_cal.camera_matrix[1, 2]), 320.0, places=5)

        px = _extract_target_pixel(None, {}, rule_box=(100, 580, 140, 640), frame_size=(480, 640))
        self.assertEqual(px, (120.0, 639.0))
        vision = BoatVision(portrait_cal)
        self.assertEqual(vision.calibration.frame_size_px, (480, 640))

    def test_safe_read_frame_catches_opencv_empty_mjpg_error(self):
        from vision.camera_stream import _safe_read_frame

        class BadCap:
            def read(self):
                raise cv2.error("OpenCV: (-215:Assertion failed) !buf.empty() in function 'imdecode_'")

        ok, frame, err = _safe_read_frame(BadCap())
        self.assertFalse(ok)
        self.assertIsNone(frame)
        self.assertIsNotNone(err)
        self.assertIn("MJPG", err)

        valid = np.zeros((10, 10, 3), dtype=np.uint8)

        class GoodCap:
            def read(self):
                return True, valid

        ok2, frame2, err2 = _safe_read_frame(GoodCap())
        self.assertTrue(ok2)
        self.assertIs(frame2, valid)
        self.assertIsNone(err2)

    def test_global_world_map_kinematic_prediction_retains_velocity_and_accel_and_resets_on_observation(self):
        from vision.world_map import GlobalWorldMap

        wmap = GlobalWorldMap(
            tank_radius_m=0.60,
            anchor_world_xy={1: (0.65, 0.0), 2: (-0.65, 0.0), 3: (0.0, -0.65), 4: (0.0, 0.65)},
        )

        # Accelerating boat + moving target observed over 3 frames (constant accel a_x = +0.4 m/s^2)
        # x(0)=0.0, x(0.5)=0.05 -> v~0.10, x(1.0)=0.20 -> v~0.30, a_x > 0
        wmap.update(
            0.0,
            visible_anchors=[1, 4],
            boat_obs={"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0},
            target_obs={"x_m": 0.20, "y_m": 0.10},
            target_conf=0.82,
            projection_valid=True,
        )
        wmap.update(
            0.5,
            visible_anchors=[1, 4],
            boat_obs={"x_m": 0.05, "y_m": 0.0, "yaw_deg": 5.0},
            target_obs={"x_m": 0.25, "y_m": 0.10},
            target_conf=0.84,
            projection_valid=True,
        )
        snap_obs = wmap.update(
            1.0,
            visible_anchors=[2, 3],
            boat_obs={"x_m": 0.20, "y_m": 0.0, "yaw_deg": 15.0},
            target_obs={"x_m": 0.32, "y_m": 0.10},
            target_conf=0.86,
            projection_valid=True,
        )
        self.assertEqual(snap_obs["coverage_pct"], 100)
        self.assertEqual(snap_obs["mapped_anchors"], [1, 2, 3, 4])
        self.assertTrue(snap_obs["boat"]["observed"])
        self.assertEqual(snap_obs["boat"]["x_m"], 0.20)
        self.assertGreater(snap_obs["boat"]["vx_mps"], 0.15)
        self.assertGreater(snap_obs["boat"]["ax_mps2"], 0.05)
        self.assertGreater(snap_obs["target"]["vx_mps"], 0.05)

        retained_ax = snap_obs["boat"]["last_obs_ax_mps2"]
        retained_vx = snap_obs["boat"]["last_obs_vx_mps"]

        # Sweep camera away (nothing observed) -> predicted via p + v*dt + 0.5*a*dt^2, retaining acceleration
        snap_pred1 = wmap.update(
            1.4,
            visible_anchors=[],
            boat_obs=None,
            target_obs=None,
            projection_valid=False,
        )
        self.assertFalse(snap_pred1["boat"]["observed"])
        self.assertEqual(snap_pred1["boat"]["source"], "predicted")
        self.assertEqual(snap_pred1["boat"]["last_obs_ax_mps2"], retained_ax)
        self.assertEqual(snap_pred1["boat"]["last_obs_vx_mps"], retained_vx)
        self.assertGreater(snap_pred1["boat"]["x_m"], 0.20)
        self.assertGreater(snap_pred1["boat"]["yaw_deg"], 15.0)
        self.assertFalse(snap_pred1["target"]["observed"])
        self.assertGreater(snap_pred1["target"]["x_m"], 0.32)

        # Continued prediction clamps cleanly to circular tank wall (r <= 0.60 m)
        snap_wall = snap_pred1
        for k in range(1, 12):
            snap_wall = wmap.update(
                1.4 + k * 0.4,
                visible_anchors=[],
                boat_obs=None,
                target_obs=None,
                projection_valid=False,
            )
        self.assertLessEqual(
            math.hypot(snap_wall["boat"]["x_m"], snap_wall["boat"]["y_m"]),
            0.6001,
        )

        # Next real observation snaps immediately back to measured world coordinate
        snap_reobs = wmap.update(
            6.5,
            visible_anchors=[1],
            boat_obs={"x_m": -0.15, "y_m": 0.22, "yaw_deg": -45.0},
            target_obs={"x_m": 0.11, "y_m": -0.18},
            target_conf=0.90,
            projection_valid=True,
        )
        self.assertTrue(snap_reobs["boat"]["observed"])
        self.assertEqual(snap_reobs["boat"]["x_m"], -0.15)
        self.assertEqual(snap_reobs["boat"]["y_m"], 0.22)
        self.assertEqual(snap_reobs["boat"]["yaw_deg"], -45.0)
        self.assertTrue(snap_reobs["target"]["observed"])
        self.assertEqual(snap_reobs["target"]["x_m"], 0.11)

    def test_pantilt_patrol_sweeps_cardinal_waypoints_within_pan_min_65(self):
        import threading
        import time

        from camera_stream import _PanTiltTracker
        from server.bridge import Application, make_server

        app = Application({"PANTILT_MODE": "mock"})
        httpd = make_server(app, port=0)
        port = httpd.server_address[1]
        server_thread = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        server_thread.start()
        tracker = _PanTiltTracker(
            api_url=f"http://127.0.0.1:{port}/api/vision",
            target_id=0,
            enabled=False,
            patrol_enabled=True,
            patrol_dwell_s=0.05,
        )
        try:
            seen_poses: set[tuple[float, float]] = set()
            seen_sectors: set[str] = set()
            deadline = time.monotonic() + 5.0
            snap = tracker.snapshot()
            while time.monotonic() < deadline:
                snap = tracker.snapshot()
                self.assertGreaterEqual(snap["pan_deg"], 65.0)
                if snap["connected"] and snap["commands_sent"] >= 1:
                    seen_poses.add((snap["pan_deg"], snap["tilt_deg"]))
                    if snap.get("patrol_sector"):
                        seen_sectors.add(str(snap["patrol_sector"]))
                if len(seen_sectors) >= 2 and len(seen_poses) >= 3:
                    break
                time.sleep(0.08)

            self.assertTrue(snap["patrol_enabled"])
            self.assertEqual(snap["state"], "patrolling")
            self.assertGreaterEqual(len(seen_sectors), 2)
            self.assertGreaterEqual(len(seen_poses), 3)
            self.assertGreaterEqual(min(p for p, _ in seen_poses), 65.0)

            # Switching to single-tag chase cleanly disables patrol
            chase_snap = tracker.configure(enabled=True)
            self.assertFalse(chase_snap["patrol_enabled"])
            self.assertTrue(chase_snap["enabled"])
        finally:
            tracker.stop()
            httpd.shutdown()
            httpd.server_close()
            app.close()

    def test_static_mount_fixes_camera_xyz_across_single_tag_pan_tilt_sweeps(self):
        from vision.boat_vision import BoatVision, _rot_corners_z, default_cardinal_calibration

        cal = default_cardinal_calibration(frame_size_px=(640, 480))
        vision = BoatVision(cal, recalibrate_interval_s=0.25, static_mount=True)
        cam_pos = np.array([0.55, -0.35, 0.70], dtype=np.float64)

        def make_view(look_at: np.ndarray):
            fwd = look_at - cam_pos
            fwd /= np.linalg.norm(fwd)
            right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
            right /= np.linalg.norm(right)
            down = np.cross(fwd, right)
            r = np.column_stack([right, down, fwd]).T
            t = -r @ cam_pos
            rv, _ = cv2.Rodrigues(r)
            return rv, t

        def proj(pts, rv, t):
            out, _ = cv2.projectPoints(np.asarray(pts, dtype=np.float64), rv, t, cal.camera_matrix, cal.dist_coeffs)
            return out.reshape(4, 2)

        rotated_tags = {
            1: _rot_corners_z(cal.world_tags[1], math.radians(35.0)),
            2: _rot_corners_z(cal.world_tags[2], math.radians(-70.0)),
            3: _rot_corners_z(cal.world_tags[3], math.radians(115.0)),
            4: _rot_corners_z(cal.world_tags[4], math.radians(-22.0)),
        }

        # 1. Multi-tag initial acquisition looking near center
        rv0, tv0 = make_view(np.array([0.0, 0.0, -0.21]))
        all_px = {tid: proj(pts, rv0, tv0) for tid, pts in rotated_tags.items()}
        est0 = vision.estimate_frame(all_px, now_s=1.0)
        cal0 = est0["calibration"]
        self.assertTrue(cal0["mount_fixed"])
        c0 = cal0["cam_xyz"]
        self.assertAlmostEqual(c0[0], 0.55, delta=0.04)
        self.assertAlmostEqual(c0[1], -0.35, delta=0.04)
        self.assertAlmostEqual(c0[2], 0.70, delta=0.04)
        pan0 = cal0["camera_pose"]["pan_deg"]

        # 2. Rotate camera around the SAME static mount to look at ONLY Tag 1 + moving boat
        rv1, tv1 = make_view(cal.world_tags[1].mean(axis=0))
        half = cal.boat_tag_size_m / 2
        boat_world = np.array([
            [0.14 - half, -0.06 + half, 0.0],
            [0.14 + half, -0.06 + half, 0.0],
            [0.14 + half, -0.06 - half, 0.0],
            [0.14 - half, -0.06 - half, 0.0],
        ])
        est1 = vision.estimate_frame(
            {1: proj(rotated_tags[1], rv1, tv1), 0: proj(boat_world, rv1, tv1)},
            now_s=1.5,
            refresh_rotation=True,
        )
        cal1 = est1["calibration"]
        self.assertTrue(cal1["mount_fixed"])
        self.assertAlmostEqual(cal1["camera_pose"]["x_m"], cal0["camera_pose"]["x_m"], delta=1e-4)
        self.assertAlmostEqual(cal1["camera_pose"]["y_m"], cal0["camera_pose"]["y_m"], delta=1e-4)
        self.assertAlmostEqual(cal1["camera_pose"]["z_m"], cal0["camera_pose"]["z_m"], delta=1e-4)
        self.assertGreater(abs(cal1["camera_pose"]["pan_deg"] - pan0), 5.0)
        self.assertIsNotNone(est1["boat"])
        self.assertAlmostEqual(est1["boat"]["x_m"], 0.14, delta=0.02)
        self.assertAlmostEqual(est1["boat"]["y_m"], -0.06, delta=0.02)

        # 3. Sweep to ONLY Tag 4 -> cam_xyz MUST remain identical to c0, pan updates cleanly
        rv4, tv4 = make_view(cal.world_tags[4].mean(axis=0))
        est4 = vision.estimate_frame(
            {4: proj(rotated_tags[4], rv4, tv4)},
            now_s=2.0,
            refresh_rotation=True,
        )
        cal4 = est4["calibration"]
        self.assertAlmostEqual(cal4["camera_pose"]["x_m"], cal0["camera_pose"]["x_m"], delta=1e-4)
        self.assertAlmostEqual(cal4["camera_pose"]["y_m"], cal0["camera_pose"]["y_m"], delta=1e-4)
        self.assertAlmostEqual(cal4["camera_pose"]["z_m"], cal0["camera_pose"]["z_m"], delta=1e-4)
        self.assertGreater(abs(cal4["camera_pose"]["pan_deg"] - cal1["camera_pose"]["pan_deg"]), 5.0)

    def test_pose_graph_recovers_asymmetric_inward_tags_fixed_mount_and_servo_kinematics(self):
        from vision.boat_vision import BoatVision, default_cardinal_calibration
        from vision.pose_graph import ScanFrame, StaticMapBuilder, tag_corners_from_pose

        cal = default_cardinal_calibration(frame_size_px=(640, 480), fixed_tag_size_m=0.08, boat_tag_size_m=0.06)
        # Asymmetric inward placement (NOT at default 0.5203m, each tag rotated arbitrarily)
        gt_centers = {
            1: (0.44, 0.00, math.radians(32.0)),
            2: (-0.42, 0.00, math.radians(-68.0)),
            3: (0.00, -0.41, math.radians(115.0)),
            4: (0.00, 0.45, math.radians(-18.0)),
        }
        gt_tags = {
            tid: tag_corners_from_pose(cx, cy, yaw, 0.08, -0.21)
            for tid, (cx, cy, yaw) in gt_centers.items()
        }
        cam_pos = np.array([0.55, -0.35, 0.78], dtype=np.float64)
        victim_world = np.array([0.18, -0.14, 0.0], dtype=np.float64)

        # Base orientation looking toward center (pan=90, tilt=90)
        fwd0 = np.array([0.0, 0.0, -0.21]) - cam_pos
        fwd0 /= np.linalg.norm(fwd0)
        right0 = np.cross(fwd0, np.array([0.0, 0.0, 1.0]))
        right0 /= np.linalg.norm(right0)
        down0 = np.cross(fwd0, right0)
        base_wfc = np.column_stack([right0, down0, fwd0])

        def wfc_for_gimbal(pan_deg: float, tilt_deg: float) -> np.ndarray:
            rz, _ = cv2.Rodrigues(np.array([0.0, 0.0, math.radians(pan_deg - 90.0)], dtype=np.float64))
            rx, _ = cv2.Rodrigues(np.array([math.radians(tilt_deg - 90.0), 0.0, 0.0], dtype=np.float64))
            return rz @ base_wfc @ rx

        def proj_pts(pts3: np.ndarray, wfc: np.ndarray) -> np.ndarray:
            r_c_w = wfc.T
            t_c_w = -r_c_w @ cam_pos
            rv, _ = cv2.Rodrigues(r_c_w)
            out, _ = cv2.projectPoints(np.asarray(pts3, dtype=np.float64), rv, t_c_w, cal.camera_matrix, cal.dist_coeffs)
            return out.reshape(-1, 2)

        def visible_subset(wfc: np.ndarray) -> tuple[dict[int, np.ndarray], tuple[float, float] | None]:
            tags_seen: dict[int, np.ndarray] = {}
            for tid, pts in gt_tags.items():
                uv = proj_pts(pts, wfc)
                if np.all((uv[:, 0] >= 5) & (uv[:, 0] <= 635) & (uv[:, 1] >= 5) & (uv[:, 1] <= 475)):
                    tags_seen[tid] = uv
            v_uv = proj_pts(victim_world.reshape(1, 3), wfc).reshape(2)
            t_px = (float(v_uv[0]), float(v_uv[1])) if (5 <= v_uv[0] <= 635 and 5 <= v_uv[1] <= 475) else None
            return tags_seen, t_px

        builder = StaticMapBuilder(
            cal.camera_matrix,
            cal.dist_coeffs,
            fixed_tag_size_m=0.08,
            water_z_m=0.0,
            floor_z_m=-0.21,
            expected_tag_ids=(1, 2, 3, 4),
            tank_radius_m=0.60,
        )
        # Sweep gimbal across pan [70..120] and tilt [76..108] to collect co-visible & victim frames.
        gimbal_sweep = [
            (72.0, 82.0), (76.0, 90.0), (80.0, 98.0), (86.0, 84.0),
            (90.0, 90.0), (94.0, 96.0), (100.0, 82.0), (104.0, 90.0),
            (108.0, 98.0), (112.0, 88.0), (90.0, 78.0), (90.0, 102.0),
            (84.0, 92.0), (96.0, 88.0),
        ]
        for pan_d, tilt_d in gimbal_sweep:
            wfc = wfc_for_gimbal(pan_d, tilt_d)
            tags_seen, t_px = visible_subset(wfc)
            builder.add_frame(ScanFrame(pan_deg=pan_d, tilt_deg=tilt_d, tag_corners=tags_seen, target_px=t_px))

        frozen = builder.build()
        self.assertIsNotNone(frozen)
        assert frozen is not None
        self.assertLess(frozen.rms_px, 1.5)
        self.assertEqual(sorted(frozen.mapped_ids), [1, 2, 3, 4])
        self.assertLess(float(np.linalg.norm(frozen.mount_center - cam_pos)), 0.03)
        for tid, (gx, gy, _gyaw) in gt_centers.items():
            rx, ry = frozen.tag_centers_xy[tid]
            self.assertLess(math.hypot(rx - gx, ry - gy), 0.025, f"tag {tid} error too large")

        self.assertIsNotNone(frozen.target_xy)
        assert frozen.target_xy is not None
        self.assertLess(math.hypot(frozen.target_xy[0] - 0.18, frozen.target_xy[1] - (-0.14)), 0.02)

        self.assertIsNotNone(frozen.servo_kinematics)
        assert frozen.servo_kinematics is not None
        wfc_unseen_gt = wfc_for_gimbal(98.5, 93.5)
        wfc_unseen_pred = frozen.servo_kinematics.predict_wfc(98.5, 93.5)
        rot_err_deg = BoatVision._rotation_angle_deg(wfc_unseen_gt, wfc_unseen_pred)
        self.assertLess(rot_err_deg, 1.0)

        # Freeze BoatVision and verify immutable mount/tags + 0-anchor boat tracking via ServoKinematics
        vision = BoatVision(cal, recalibrate_interval_s=0.25, static_mount=True)
        vision.apply_frozen_map(frozen)
        half_b = cal.boat_tag_size_m / 2
        boat_world = np.array([
            [-0.12 - half_b, 0.15 + half_b, 0.0],
            [-0.12 + half_b, 0.15 + half_b, 0.0],
            [-0.12 + half_b, 0.15 - half_b, 0.0],
            [-0.12 - half_b, 0.15 - half_b, 0.0],
        ])
        boat_px = proj_pts(boat_world, wfc_unseen_gt)
        # 0 floor tags visible! Only boat ID 0 visible + servo gimbal angles
        est = vision.estimate_frame({0: boat_px}, now_s=5.0, servo_pan_deg=98.5, servo_tilt_deg=93.5)
        self.assertTrue(est["calibration"]["map_frozen"])
        self.assertEqual(est["calibration"]["update_mode"], "servo_kinematics")
        self.assertIsNotNone(est["boat"])
        self.assertAlmostEqual(est["boat"]["x_m"], -0.12, delta=0.025)
        self.assertAlmostEqual(est["boat"]["y_m"], 0.15, delta=0.025)
        self.assertEqual(est["calibration"]["cam_xyz"], [round(float(v), 3) for v in frozen.mount_center])

    def test_stale_projection_rejected_when_visible_anchor_fails_calibration(self):
        from vision.camera_stream import compute_projection_valid

        stale_cal = {
            "calibrated": True,
            "mount_fixed": True,
            "map_frozen": False,
            "update_mode": "stale",
            "reproj_px": 7.2,  # old RMS from previous anchor
        }
        # Anchor #2 is visible, servo moved 42 deg, but calibration failed (count did not increment) -> MUST REJECT!
        self.assertFalse(
            compute_projection_valid(
                stale_cal,
                visible_anchor_ids=[2],
                cal_updated_this_frame=False,
                servo_delta_deg=42.0,
                servo_moving=False,
            )
        )
        # When frozen servo kinematics is active and servo stopped moving -> ALLOW!
        frozen_kin_cal = {
            "calibrated": True,
            "mount_fixed": True,
            "map_frozen": True,
            "update_mode": "servo_kinematics",
            "reproj_px": None,
        }
        self.assertTrue(
            compute_projection_valid(
                frozen_kin_cal,
                visible_anchor_ids=[],
                cal_updated_this_frame=False,
                servo_delta_deg=15.0,
                servo_moving=False,
            )
        )

    def test_world_map_drag_damping_and_static_victim(self):
        from vision.world_map import GlobalWorldMap

        wmap = GlobalWorldMap(tank_radius_m=0.60, drag_tau_s=0.55, target_static=True)
        wmap.update(0.0, visible_anchors=[1, 3], boat_obs={"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}, target_obs={"x_m": 0.25, "y_m": 0.10})
        wmap.update(0.2, visible_anchors=[1, 3], boat_obs={"x_m": 0.08, "y_m": 0.0, "yaw_deg": 0.0}, target_obs={"x_m": 0.26, "y_m": 0.10})
        # Outlier victim jump (+0.25m in 1 frame) should be rejected when target_static=True
        snap_outlier = wmap.update(0.4, visible_anchors=[1, 3], boat_obs={"x_m": 0.16, "y_m": 0.0, "yaw_deg": 0.0}, target_obs={"x_m": 0.50, "y_m": 0.10})
        self.assertLess(snap_outlier["target"]["x_m"], 0.30)

        # Predict 6 seconds with no observations -> velocity damps to 0, position stays bounded well before wall
        snap = snap_outlier
        for k in range(1, 15):
            snap = wmap.update(0.4 + k * 0.4, visible_anchors=[], boat_obs=None, target_obs=None, projection_valid=False)
        self.assertLess(snap["boat"]["speed_mps"], 0.01)
        self.assertLess(snap["boat"]["x_m"], 0.50)
        self.assertEqual(snap["target"]["vx_mps"], 0.0)

    def test_pose_graph_registers_isolated_never_covisible_tag_and_roundtrips_json(self):
        from vision.boat_vision import BoatVision, default_cardinal_calibration
        from vision.pose_graph import ScanFrame, StaticMapBuilder, load_frozen_map, save_frozen_map, tag_corners_from_pose

        cal = default_cardinal_calibration(frame_size_px=(640, 480), fixed_tag_size_m=0.08, boat_tag_size_m=0.06)
        gt_centers = {
            1: (0.44, 0.00, math.radians(20.0)),
            2: (-0.43, 0.04, math.radians(-45.0)),
            3: (0.00, -0.42, math.radians(105.0)),
            4: (0.02, 0.44, math.radians(-12.0)),
        }
        gt_tags = {
            tid: tag_corners_from_pose(cx, cy, yaw, 0.08, -0.21)
            for tid, (cx, cy, yaw) in gt_centers.items()
        }
        cam_pos = np.array([0.48, -0.32, 0.76], dtype=np.float64)

        fwd0 = np.array([0.0, 0.0, -0.21]) - cam_pos
        fwd0 /= np.linalg.norm(fwd0)
        right0 = np.cross(fwd0, np.array([0.0, 0.0, 1.0]))
        right0 /= np.linalg.norm(right0)
        down0 = np.cross(fwd0, right0)
        base_wfc = np.column_stack([right0, down0, fwd0])

        def wfc_for_gimbal(pan_deg: float, tilt_deg: float) -> np.ndarray:
            rz, _ = cv2.Rodrigues(np.array([0.0, 0.0, math.radians(pan_deg - 90.0)], dtype=np.float64))
            rx, _ = cv2.Rodrigues(np.array([math.radians(tilt_deg - 90.0), 0.0, 0.0], dtype=np.float64))
            return rz @ base_wfc @ rx

        def proj_pts(pts3: np.ndarray, wfc: np.ndarray) -> np.ndarray:
            r_c_w = wfc.T
            t_c_w = -r_c_w @ cam_pos
            rv, _ = cv2.Rodrigues(r_c_w)
            out, _ = cv2.projectPoints(np.asarray(pts3, dtype=np.float64), rv, t_c_w, cal.camera_matrix, cal.dist_coeffs)
            return out.reshape(-1, 2)

        def look_at_gimbal(target_xyz: np.ndarray) -> tuple[float, float, np.ndarray]:
            best = (90.0, 90.0, 999.0)
            for pan_d in np.linspace(45.0, 135.0, 91):
                for tilt_d in np.linspace(55.0, 125.0, 71):
                    wfc = wfc_for_gimbal(float(pan_d), float(tilt_d))
                    uv = proj_pts(target_xyz.reshape(1, 3), wfc).reshape(2)
                    err = math.hypot(float(uv[0]) - 320.0, float(uv[1]) - 240.0)
                    if err < best[2]:
                        best = (float(pan_d), float(tilt_d), err)
            return best[0], best[1], wfc_for_gimbal(best[0], best[1])

        builder = StaticMapBuilder(
            cal.camera_matrix,
            cal.dist_coeffs,
            fixed_tag_size_m=0.08,
            water_z_m=0.0,
            floor_z_m=-0.21,
            expected_tag_ids=(1, 2, 3, 4),
            tank_radius_m=0.60,
        )

        # Connect {1, 3, 4} via co-visible views, explicitly withholding Tag 2 from every multi-tag view
        for pan_d, tilt_d in [
            (72.0, 82.0), (76.0, 90.0), (80.0, 98.0), (86.0, 84.0),
            (90.0, 90.0), (94.0, 96.0), (100.0, 82.0), (104.0, 90.0),
            (108.0, 98.0), (90.0, 78.0), (90.0, 102.0),
        ]:
            wfc = wfc_for_gimbal(pan_d, tilt_d)
            seen = {}
            for tid in (1, 3, 4):
                uv = proj_pts(gt_tags[tid], wfc)
                if np.all((uv[:, 0] >= 5) & (uv[:, 0] <= 635) & (uv[:, 1] >= 5) & (uv[:, 1] <= 475)):
                    seen[tid] = uv
            if seen:
                builder.add_frame(ScanFrame(pan_deg=pan_d, tilt_deg=tilt_d, tag_corners=seen, target_px=None))

        # Feed 3 views where ONLY isolated Tag 2 is observed (never co-visible with 1, 3, or 4)
        p2, t2, _ = look_at_gimbal(gt_tags[2].mean(axis=0))
        for dp, dt in ((0.0, 0.0), (-2.0, 1.5), (2.0, -1.5)):
            wfc = wfc_for_gimbal(p2 + dp, t2 + dt)
            uv2 = proj_pts(gt_tags[2], wfc)
            self.assertTrue(np.all((uv2[:, 0] >= 5) & (uv2[:, 0] <= 635) & (uv2[:, 1] >= 5) & (uv2[:, 1] <= 475)))
            builder.add_frame(ScanFrame(pan_deg=p2 + dp, tilt_deg=t2 + dt, tag_corners={2: uv2}, target_px=None))

        frozen = builder.build()
        self.assertIsNotNone(frozen)
        assert frozen is not None
        from dataclasses import replace

        frozen = replace(frozen, frame_size_px=(640, 480))
        self.assertIn(2, frozen.isolated_registered_ids)
        self.assertEqual(sorted(frozen.mapped_ids), [1, 2, 3, 4])
        self.assertEqual(frozen.frame_size_px, (640, 480))
        rx1, ry1 = frozen.tag_centers_xy[1]
        rx2, ry2 = frozen.tag_centers_xy[2]
        gx1, gy1, _ = gt_centers[1]
        gx2, gy2, _ = gt_centers[2]
        self.assertLess(frozen.rms_px, 1.5)
        self.assertLess(abs(math.hypot(rx2 - rx1, ry2 - ry1) - math.hypot(gx2 - gx1, gy2 - gy1)), 0.01)
        self.assertLess(math.hypot(rx2 - gx2, ry2 - gy2), 0.04)

        # Round-trip JSON persistence
        with tempfile.TemporaryDirectory() as tmpdir:
            out_path = Path(tmpdir) / "frozen_map.local.json"
            save_frozen_map(out_path, frozen)
            reloaded = load_frozen_map(out_path)
            self.assertIsNotNone(reloaded)
            assert reloaded is not None
            self.assertEqual(sorted(reloaded.mapped_ids), [1, 2, 3, 4])
            self.assertEqual(reloaded.isolated_registered_ids, frozen.isolated_registered_ids)
            self.assertEqual(reloaded.frame_size_px, (640, 480))
            self.assertAlmostEqual(float(np.linalg.norm(reloaded.mount_center - frozen.mount_center)), 0.0, delta=1e-6)
            for tid in (1, 2, 3, 4):
                self.assertAlmostEqual(reloaded.tag_centers_xy[tid][0], frozen.tag_centers_xy[tid][0], delta=1e-6)
                self.assertAlmostEqual(reloaded.tag_centers_xy[tid][1], frozen.tag_centers_xy[tid][1], delta=1e-6)
            self.assertIsNotNone(reloaded.servo_kinematics)
            assert reloaded.servo_kinematics is not None and frozen.servo_kinematics is not None
            err = BoatVision._rotation_angle_deg(
                reloaded.servo_kinematics.predict_wfc(p2, t2),
                frozen.servo_kinematics.predict_wfc(p2, t2),
            )
            self.assertLess(err, 1e-4)

    def test_intrinsics_only_calibration_and_autoload(self):
        import subprocess
        import sys
        from vision.camera_stream import _load_base_calibration

        cols, rows = 6, 4
        sq_px = 48
        board_w = (cols + 3) * sq_px
        board_h = (rows + 3) * sq_px
        board = np.full((board_h, board_w), 255, dtype=np.uint8)
        for r in range(rows + 1):
            for c in range(cols + 1):
                if (r + c) % 2 == 0:
                    y0, y1 = (r + 1) * sq_px, (r + 2) * sq_px
                    x0, x1 = (c + 1) * sq_px, (c + 2) * sq_px
                    board[y0:y1, x0:x1] = 0

        k_gt = np.array([[620.0, 0.0, 320.0], [0.0, 620.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        src_quad = np.array([[0, 0], [board_w, 0], [board_w, board_h], [0, board_h]], dtype=np.float32)
        board_m = np.array(
            [[0, 0, 0], [board_w * 0.0008, 0, 0], [board_w * 0.0008, board_h * 0.0008, 0], [0, board_h * 0.0008, 0]],
            dtype=np.float64,
        )
        poses = [
            ((0.05, -0.04, 0.08), (-0.18, -0.14, 0.65)),
            ((-0.25, 0.10, -0.05), (-0.14, -0.12, 0.68)),
            ((0.28, -0.12, 0.12), (-0.16, -0.16, 0.62)),
            ((-0.10, -0.26, -0.18), (-0.20, -0.10, 0.70)),
            ((0.18, 0.24, 0.22), (-0.12, -0.18, 0.64)),
            ((-0.22, -0.18, 0.28), (-0.22, -0.14, 0.66)),
            ((0.30, 0.05, -0.22), (-0.15, -0.15, 0.72)),
            ((-0.05, 0.28, 0.02), (-0.18, -0.12, 0.60)),
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            img_paths: list[str] = []
            for idx, (rv, tv) in enumerate(poses):
                rv_v = np.array(rv, dtype=np.float64)
                tv_v = np.array(tv, dtype=np.float64)
                dst_quad, _ = cv2.projectPoints(board_m, rv_v, tv_v, k_gt, np.zeros(5))
                H = cv2.getPerspectiveTransform(src_quad, dst_quad.reshape(4, 2).astype(np.float32))
                warped = cv2.warpPerspective(board, H, (640, 480), borderValue=200)
                p = tmp / f"cb_{idx}.png"
                cv2.imwrite(str(p), warped)
                img_paths.append(str(p))

            out_json = tmp / "intrinsics.local.json"
            proc = subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).resolve().parent / "boat_calibrate.py"),
                    "--intrinsics-only",
                    "--overwrite",
                    "--cols", str(cols),
                    "--rows", str(rows),
                    "--square-m", "0.025",
                    "--output", str(out_json),
                    *img_paths,
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, f"boat_calibrate failed: {proc.stderr}\n{proc.stdout}")
            self.assertTrue(out_json.exists())

            loaded = _load_base_calibration(None, intrinsics_path=out_json)
            self.assertEqual(loaded.frame_size_px, (640, 480))
            self.assertAlmostEqual(float(loaded.camera_matrix[0, 0]), 620.0, delta=25.0)
            self.assertAlmostEqual(float(loaded.camera_matrix[1, 1]), 620.0, delta=25.0)

    def test_adjacent_pair_distance_infers_true_radius_without_hardcoded_52cm(self):
        from vision.boat_vision import default_cardinal_calibration
        from vision.pose_graph import ScanFrame, StaticMapBuilder, tag_corners_from_pose

        cal = default_cardinal_calibration(frame_size_px=(640, 480), fixed_tag_size_m=0.08, boat_tag_size_m=0.06)
        # Adjacent pair only (1 and 3) placed inward at radius 0.34m (NOT 0.5203m)
        gt_centers = {
            1: (0.34, 0.00, math.radians(28.0)),
            3: (0.00, -0.34, math.radians(-110.0)),
        }
        gt_tags = {tid: tag_corners_from_pose(cx, cy, yaw, 0.08, -0.21) for tid, (cx, cy, yaw) in gt_centers.items()}
        cam_pos = np.array([0.42, -0.40, 0.72], dtype=np.float64)

        builder = StaticMapBuilder(
            cal.camera_matrix,
            cal.dist_coeffs,
            fixed_tag_size_m=0.08,
            water_z_m=0.0,
            floor_z_m=-0.21,
            expected_tag_ids=(1, 2, 3, 4),
            tank_radius_m=0.60,
        )
        targets = [(0.16, -0.16, -0.21), (0.12, -0.18, -0.21), (0.20, -0.12, -0.21), (0.17, -0.17, -0.21)]
        for k, tgt in enumerate(targets):
            rv, tv = _camera_look_at(cam_pos, tgt)
            seen = {}
            for tid, pts in gt_tags.items():
                uv, _ = cv2.projectPoints(pts, rv, tv, cal.camera_matrix, cal.dist_coeffs)
                uv2 = uv.reshape(4, 2)
                self.assertTrue(np.all((uv2[:, 0] >= 5) & (uv2[:, 0] <= 635) & (uv2[:, 1] >= 5) & (uv2[:, 1] <= 475)))
                seen[tid] = uv2
            builder.add_frame(ScanFrame(pan_deg=85.0 + k * 2.0, tilt_deg=88.0 + k, tag_corners=seen))

        frozen = builder.build()
        self.assertIsNotNone(frozen)
        assert frozen is not None
        self.assertEqual(sorted(frozen.mapped_ids), [1, 3])
        self.assertLess(math.hypot(frozen.tag_centers_xy[1][0] - 0.34, frozen.tag_centers_xy[1][1] - 0.0), 0.025)
        self.assertLess(math.hypot(frozen.tag_centers_xy[3][0] - 0.0, frozen.tag_centers_xy[3][1] - (-0.34)), 0.025)

    def test_live_multitag_distance_solver_works_before_freeze_when_tags_relocated(self):
        from vision.boat_vision import BoatVision, default_cardinal_calibration
        from vision.pose_graph import tag_corners_from_pose

        cal = default_cardinal_calibration(frame_size_px=(640, 480), fixed_tag_size_m=0.08, boat_tag_size_m=0.06)
        vision = BoatVision(cal, recalibrate_interval_s=0.25, static_mount=True)

        # Relocated inward & asymmetric (default cal assumes 0.5203m radius)
        gt_tags = {
            1: tag_corners_from_pose(0.36, 0.02, math.radians(37.0), 0.08, -0.21),
            3: tag_corners_from_pose(-0.01, -0.34, math.radians(-82.0), 0.08, -0.21),
        }
        cam_pos = np.array([0.45, -0.45, 0.74], dtype=np.float64)
        rv, tv = _camera_look_at(cam_pos, (0.14, -0.14, -0.21))

        half_b = cal.boat_tag_size_m / 2
        boat_world = np.array([
            [0.08 - half_b, -0.10 + half_b, 0.0],
            [0.08 + half_b, -0.10 + half_b, 0.0],
            [0.08 + half_b, -0.10 - half_b, 0.0],
            [0.08 - half_b, -0.10 - half_b, 0.0],
        ])
        obs = {
            tid: cv2.projectPoints(pts, rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)
            for tid, pts in gt_tags.items()
        }
        obs[0] = cv2.projectPoints(boat_world, rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)

        est = vision.estimate_frame(obs, now_s=1.0)
        cal_info = est["calibration"]
        self.assertTrue(cal_info["calibrated"])
        self.assertEqual(cal_info["update_mode"], "multitag_distance")
        self.assertLess(cal_info["reproj_px"], 2.0)
        self.assertAlmostEqual(cal_info["cam_xyz"][2], float(cam_pos[2]), delta=0.04)
        self.assertIsNotNone(est["boat"])
        self.assertAlmostEqual(est["boat"]["x_m"], 0.08, delta=0.03)
        self.assertAlmostEqual(est["boat"]["y_m"], -0.10, delta=0.03)

    def test_frozen_map_distance_consistency_detects_relocation(self):
        from vision.boat_vision import default_cardinal_calibration
        from vision.pose_graph import (
            ScanFrame,
            StaticMapBuilder,
            check_frozen_map_distance_consistency,
            measure_covisible_pairs,
            tag_corners_from_pose,
        )

        cal = default_cardinal_calibration(frame_size_px=(640, 480), fixed_tag_size_m=0.08, boat_tag_size_m=0.06)
        layout_a = {
            1: tag_corners_from_pose(0.48, 0.0, math.radians(15.0), 0.08, -0.21),
            3: tag_corners_from_pose(0.0, -0.48, math.radians(-40.0), 0.08, -0.21),
        }
        layout_b = {
            1: tag_corners_from_pose(0.33, 0.0, math.radians(15.0), 0.08, -0.21),
            3: tag_corners_from_pose(0.0, -0.33, math.radians(-40.0), 0.08, -0.21),
        }
        cam_pos = np.array([0.48, -0.48, 0.80], dtype=np.float64)
        rv, tv = _camera_look_at(cam_pos, (0.18, -0.18, -0.21))

        builder = StaticMapBuilder(
            cal.camera_matrix, cal.dist_coeffs, fixed_tag_size_m=0.08, water_z_m=0.0, floor_z_m=-0.21
        )
        obs_a = {
            tid: cv2.projectPoints(pts, rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)
            for tid, pts in layout_a.items()
        }
        obs_b = {
            tid: cv2.projectPoints(pts, rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)
            for tid, pts in layout_b.items()
        }
        builder.add_frame(ScanFrame(pan_deg=90.0, tilt_deg=90.0, tag_corners=obs_a))
        builder.add_frame(ScanFrame(pan_deg=92.0, tilt_deg=90.0, tag_corners=obs_a))
        frozen_a = builder.build()
        self.assertIsNotNone(frozen_a)
        assert frozen_a is not None

        _, pairs_a = measure_covisible_pairs(cal.camera_matrix, cal.dist_coeffs, obs_a, 0.08)
        ok_a, err_a, _ = check_frozen_map_distance_consistency(frozen_a.world_tags, pairs_a, tol_m=0.055)
        self.assertTrue(ok_a)
        self.assertLess(err_a, 0.02)

        _, pairs_b = measure_covisible_pairs(cal.camera_matrix, cal.dist_coeffs, obs_b, 0.08)
        ok_b, err_b, _ = check_frozen_map_distance_consistency(frozen_a.world_tags, pairs_b, tol_m=0.055)
        self.assertFalse(ok_b)
        self.assertGreater(err_b, 0.15)

    def test_incremental_expansion_adds_newly_covisible_tag_without_moving_frozen_anchors(self):
        from vision.boat_vision import default_cardinal_calibration
        from vision.pose_graph import (
            ScanFrame,
            StaticMapBuilder,
            expand_frozen_map_with_covisible_tag,
            tag_corners_from_pose,
        )

        cal = default_cardinal_calibration(frame_size_px=(640, 480), fixed_tag_size_m=0.08, boat_tag_size_m=0.06)
        gt_tags = {
            1: tag_corners_from_pose(0.38, 0.0, 0.0, 0.08, -0.21),
            3: tag_corners_from_pose(0.0, -0.38, 0.0, 0.08, -0.21),
            4: tag_corners_from_pose(0.0, 0.42, math.radians(55.0), 0.08, -0.21),
        }
        cam_pos = np.array([0.45, -0.35, 0.85], dtype=np.float64)

        builder = StaticMapBuilder(
            cal.camera_matrix, cal.dist_coeffs, fixed_tag_size_m=0.08, water_z_m=0.0, floor_z_m=-0.21
        )
        for k, tgt in enumerate([(0.16, -0.16, -0.21), (0.14, -0.18, -0.21), (0.18, -0.14, -0.21)]):
            rv, tv = _camera_look_at(cam_pos, tgt)
            obs_13 = {
                tid: cv2.projectPoints(gt_tags[tid], rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)
                for tid in (1, 3)
            }
            builder.add_frame(ScanFrame(pan_deg=85.0 + k, tilt_deg=88.0, tag_corners=obs_13))
        frozen = builder.build()
        self.assertIsNotNone(frozen)
        assert frozen is not None
        self.assertEqual(sorted(frozen.mapped_ids), [1, 3])

        # Compute exact world transform of Tag 4 in frozen's aligned coordinate frame (since 1 & 3 stayed centered around origin,
        # ground-truth in camera frame matches frozen up to any small IPPE estimation error -> use frozen mount + camera extrinsics)
        mount_before = frozen.mount_center.copy()
        w1_before = frozen.world_tags[1].copy()
        w3_before = frozen.world_tags[3].copy()

        # Shift Tag 4's camera observations so they are projected consistently from frozen's aligned world axes:
        # Compare aligned camera position against original cam_pos (both share the exact (1,3) world coords up to ~1-2mm).
        exp_frames: list[ScanFrame] = []
        for k, tgt in enumerate([(0.0, 0.02, -0.21), (0.04, 0.0, -0.21), (-0.04, 0.04, -0.21)]):
            rv, tv = _camera_look_at(cam_pos, tgt)
            obs_34 = {}
            for tid in (3, 4):
                uv = cv2.projectPoints(gt_tags[tid], rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)
                self.assertTrue(np.all((uv[:, 0] >= 5) & (uv[:, 0] <= 635) & (uv[:, 1] >= 5) & (uv[:, 1] <= 475)))
                obs_34[tid] = uv
            exp_frames.append(ScanFrame(pan_deg=95.0 + k, tilt_deg=92.0, tag_corners=obs_34))

        expanded = expand_frozen_map_with_covisible_tag(
            frozen, 4, exp_frames, cal.camera_matrix, cal.dist_coeffs, fixed_tag_size_m=0.08, floor_z_m=-0.21
        )
        self.assertIsNotNone(expanded)
        assert expanded is not None
        self.assertEqual(sorted(expanded.mapped_ids), [1, 3, 4])
        self.assertTrue(np.allclose(expanded.mount_center, mount_before, atol=0.0, rtol=0.0))
        self.assertTrue(np.allclose(expanded.world_tags[1], w1_before, atol=0.0, rtol=0.0))
        self.assertTrue(np.allclose(expanded.world_tags[3], w3_before, atol=0.0, rtol=0.0))
        self.assertIn((3, 4), expanded.co_visible_edges)
        self.assertLess(math.hypot(expanded.tag_centers_xy[4][0] - 0.0, expanded.tag_centers_xy[4][1] - 0.42), 0.025)

    def test_boat_outside_pool_is_clamped_inward_and_wild_outlier_rejected(self):
        from vision.boat_vision import BoatVision, default_cardinal_calibration
        from vision.world_map import GlobalWorldMap

        cal = default_cardinal_calibration(frame_size_px=(640, 480), fixed_tag_size_m=0.08, boat_tag_size_m=0.06)
        vision = BoatVision(cal, recalibrate_interval_s=0.25, static_mount=True)
        cam_pos = np.array([0.0, -0.85, 1.35], dtype=np.float64)
        rv, tv = _camera_look_at(cam_pos, (0.35, 0.0, -0.05))
        half_b = cal.boat_tag_size_m / 2

        def project_boat(bx: float, by: float) -> dict[int, np.ndarray]:
            pts_b = np.array([
                [bx - half_b, by + half_b, 0.0],
                [bx + half_b, by + half_b, 0.0],
                [bx + half_b, by - half_b, 0.0],
                [bx - half_b, by - half_b, 0.0],
            ])
            obs = {
                tid: cv2.projectPoints(pts, rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)
                for tid, pts in cal.world_tags.items()
                if tid in (1, 3, 4)
            }
            obs[0] = cv2.projectPoints(pts_b, rv, tv, cal.camera_matrix, cal.dist_coeffs)[0].reshape(4, 2)
            return obs

        est_mild = vision.estimate_frame(project_boat(0.67, 0.0), now_s=1.0)
        self.assertIsNotNone(est_mild["boat"])
        self.assertAlmostEqual(est_mild["boat"]["x_m"], 0.58, delta=0.01)
        self.assertAlmostEqual(est_mild["boat"]["y_m"], 0.0, delta=0.01)

        est_wild = vision.estimate_frame(project_boat(1.20, 0.0), now_s=1.2)
        self.assertIsNone(est_wild["boat"])

        wmap = GlobalWorldMap(tank_radius_m=0.60, drag_tau_s=0.55)
        snap_mild = wmap.update(0.0, visible_anchors=[1, 3, 4], boat_obs={"x_m": 0.66, "y_m": 0.0, "yaw_deg": 0.0}, target_obs=None)
        self.assertIsNotNone(snap_mild["boat"])
        self.assertAlmostEqual(snap_mild["boat"]["x_m"], 0.58, delta=1e-4)

        snap_wild = wmap.update(0.2, visible_anchors=[1, 3, 4], boat_obs={"x_m": 1.25, "y_m": 0.0, "yaw_deg": 0.0}, target_obs=None)
        self.assertLessEqual(snap_wild["boat"]["x_m"], 0.58 + 1e-4)


if __name__ == "__main__":
    unittest.main()
