#!/usr/bin/env python3
"""Publish calibrated laptop observations to the Pi through a loopback API port."""
import argparse
import json
import math
from pathlib import Path
import sys
import signal
import time
from urllib.error import URLError
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

import cv2
import numpy as np

from alignment import Alignment
from boat_vision import BatteryVision, BoatVision, Calibration


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class Publisher:
    def __init__(self, port):
        self.url = f"http://127.0.0.1:{port}/api/vision"
        self.opener = build_opener(ProxyHandler({}), NoRedirect())

    def send(self, boat, target, captured):
        response = {"boat": boat, "target": target,
                    "capture_age_ms": min(60_000, round((time.monotonic() - captured) * 1000))}
        data = json.dumps(response, allow_nan=False).encode()
        request = Request(self.url, data=data, headers={"Content-Type": "application/json"})
        with self.opener.open(request, timeout=0.5) as reply:
            if reply.status != 204:
                raise OSError("API did not acknowledge the observation")


def tag_center(corners):
    points = np.column_stack((corners, np.ones(4)))
    center = np.cross(np.cross(points[0], points[2]), np.cross(points[1], points[3]))
    return None if abs(center[2]) < 1e-9 else center[:2] / center[2]


def observe(frame, geometry, target_tag, tag_height, battery, *, alignment=Alignment(), min_fixed_tags=1):
    if battery is None:
        tags = geometry.detect_tags(frame)
        target_pixel = tag_center(tags[target_tag]) if target_tag in tags else None
    else:
        estimate = battery.process(frame)
        tags, target_pixel = estimate.tags, estimate.target_contact_px
    if len(geometry.calibration.world_tags.keys() & tags.keys()) < min_fixed_tags:
        return None, None
    camera = geometry.locate_camera(tags)
    if camera is None:
        return None, None

    boat = geometry._locate_boat(tags, camera=camera)
    boat_data = None
    if boat is not None:
        x, y = alignment.point(boat.x_m, boat.y_m)
        boat_data = {"x_m": x, "y_m": y, "yaw_deg": alignment.yaw(boat.yaw_deg)}
    target = None if target_pixel is None else geometry.project_to_plane(
        camera, target_pixel, geometry.calibration.water_z_m + tag_height)
    target_data = None
    if target is not None:
        x, y = alignment.point(*target)
        target_data = {"x_m": x, "y_m": y}
    return boat_data, target_data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--camera", type=int, help="OpenCV camera index, e.g. 0")
    source.add_argument("--image", type=Path, help="send one observation from a local image")
    target = parser.add_mutually_exclusive_group()
    target.add_argument("--target-tag", type=int, default=20, help="target AprilTag ID (default 20)")
    target.add_argument("--model", type=Path, help="optional battery segmentation checkpoint")
    parser.add_argument("--target-tag-height-m", type=float, default=0,
                        help="measured height of target tag above water")
    parser.add_argument("--device", default="cpu", help="YOLO device")
    parser.add_argument("--imgsz", type=int, default=1280)
    parser.add_argument("--confidence", type=float, default=0.25)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--api-port", type=int, default=8780)
    parser.add_argument("--min-fixed-tags", type=int, default=1)
    parser.add_argument("--hz", type=float, default=10, help="maximum camera/publish rate")
    args = parser.parse_args()
    if not 1 <= args.api_port <= 65535 or not 0 < args.hz <= 30 or args.min_fixed_tags < 1:
        parser.error("invalid API port, publishing rate or minimum fixed tags")
    if (args.camera is not None and args.camera < 0) or not math.isfinite(args.target_tag_height_m) or args.target_tag_height_m < 0:
        parser.error("invalid camera index or target tag height")
    if args.model and args.target_tag_height_m:
        parser.error("battery mask mode projects to the water plane")
    publisher = Publisher(args.api_port)
    capture = None
    try:
        raw_cal = json.loads(args.calibration.read_text(encoding="utf-8"))
        cal = Calibration.from_dict(raw_cal)
        alignment = Alignment.from_dict(raw_cal.get("xy_alignment"))
        if args.min_fixed_tags > len(cal.world_tags):
            parser.error("calibration has fewer reference tags than --min-fixed-tags")
        geometry = BoatVision(cal)
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cal.tag_family))
        if not args.model and (args.target_tag in {cal.boat_id, *cal.world_tags}
                               or not 0 <= args.target_tag < len(dictionary.bytesList)):
            parser.error("target tag must be a valid third ID distinct from fixed and boat tags")
        battery = BatteryVision(geometry, args.model, device=args.device, imgsz=args.imgsz,
                                confidence=args.confidence) if args.model else None

        if args.image:
            start = time.monotonic()
            frame = cv2.imread(str(args.image))
            if frame is None:
                parser.error(f"cannot read image {args.image}")
            boat, goal = observe(frame, geometry, args.target_tag, args.target_tag_height_m, battery,
                                 alignment=alignment, min_fixed_tags=args.min_fixed_tags)
            publisher.send(boat, goal, start)
            print(json.dumps({"boat": boat, "target": goal}, allow_nan=False))
            return

        capture = cv2.VideoCapture(args.camera)
        if not capture.isOpened():
            parser.error(f"cannot open camera index {args.camera}")
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, cal.frame_size_px[0])
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, cal.frame_size_px[1])
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print(f"Publishing camera {args.camera} to {publisher.url}", file=sys.stderr, flush=True)
        last_error = -math.inf
        while True:
            start = time.monotonic()
            ok, frame = capture.read()
            if not ok:
                raise OSError("camera frame unavailable")
            boat, goal = observe(frame, geometry, args.target_tag, args.target_tag_height_m, battery,
                                 alignment=alignment, min_fixed_tags=args.min_fixed_tags)
            try:
                publisher.send(boat, goal, start)
            except (OSError, URLError) as exc:
                if start - last_error >= 2:
                    print(f"Observation was not delivered: {exc}", file=sys.stderr)
                    last_error = start
            time.sleep(max(0, 1 / args.hz - (time.monotonic() - start)))
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, AttributeError, KeyError, TypeError, cv2.error) as exc:
        parser.exit(1, f"{exc}\n")
    finally:
        if capture is not None:
            capture.release()
            try:
                publisher.send(None, None, time.monotonic())
            except OSError:
                pass


if __name__ == "__main__":
    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    main()
