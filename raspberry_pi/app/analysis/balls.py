# pylint: disable=C0103,C0114,E0401,E1101,R0801,R0903,R0914,W0613,W0702
from datetime import datetime
from pathlib import Path
from typing import override

import numpy as np
from cv2.typing import MatLike
from ultralytics import YOLO
from wpimath.geometry import Rotation3d

from app.analysis.analysis_protocol import ColorAnalysis
from app.camera.camera_protocol import Camera, Size
from app.dashboard.display_util import DisplayUtil
from app.network.network_protocol import Network
from app.network.structs import Target


class Balls(ColorAnalysis):
    """A wrapper for OpenCV target finding."""

    def __init__(
        self,
        cam: Camera,
        network: Network,
    ) -> None:
        """
        Finds yellow balls

        :cam: camera implementation
        :network: to send results

        """
        print(f"[{datetime.now()}] " + "\n*** ColorAnalysis: Blobs")
        self._mtx = cam.get_intrinsic()
        self._dist = cam.get_dist()
        size: Size = cam.get_size()
        self._width: int = size.width
        self._height: int = size.height
        # network output for target sightings
        self._targets = network.get_target_sender()
        # specify the type hint
        self._model: YOLO | None
        try:
            pi_path = "/home/pi/models/ball-detection_ncnn_model"
            test_path = "./models/ball-detection_ncnn_model"
            if Path(pi_path).exists():
                self._model = YOLO(pi_path, task="detect")
            elif Path(test_path).exists():
                self._model = YOLO(test_path, task="detect")
            else:
                raise FileNotFoundError("no model found")
        except:  # noqa: E722
            self._model = None
            print(f"[{datetime.now()}] " + "Model loading failed")

    @override
    def analyze_color(
        self,
        img: MatLike,
        img_display: MatLike | None,
        servertime: int,
        min_pixels: int,
    ) -> None:
        """Find things in img_bgr

        :img: 24-bit color, distorted, for detection
        :img_display: distorted, for display, annotated.
        :servertime: drift-corrected server-time microsecond timestamp"""
        # DisplayUtil.rectangle(img_display, (200, 200), (50, 50), (0, 255, 0))
        targets: list[Target] = []

        if self._model is None:
            print("no model loaded")
            return

        result = self._model.predict(  # type: ignore
            source=img, imgsz=512, conf=0.5, verbose=False
        )[0]

        for cx, cy, w, h in result.boxes.xywh.tolist():  # type: ignore
            initial = np.array([0, 0, 1], dtype=np.float64)
            fx = self._mtx[0, 0]
            fy = self._mtx[1, 1]

            xprime: float = (cx - self._width / 2 ) / fx  # type: ignore
            yprime: float = (cy - self._height / 2 ) / fy  # type: ignore

            final = np.array([xprime, yprime, 1], dtype=np.float64)
            bearing = Rotation3d(initial=initial, final=final)

            # fuel size in meters
            fuel = 0.15
            # target size in pixels
            px = max(w, h)  # type: ignore
            # focal length
            f = max(fx, fy)
            # range in meters
            range = f * fuel / px  # type: ignore

            targets.append(Target(int(servertime), bearing, range)) # type: ignore
            if img_display is not None:
                DisplayUtil.rectangle(
                    img_display,
                    (int(cx), int(cy)),  # type: ignore
                    (int(w), int(h)),  # type: ignore
                    (0, 255, 0),  # type: ignore
                )

        if targets:
            # only send if there's anything to say
            self._targets.send(targets)

        # TODO: the stuff below all looks unfinished.
        # TODO: finish it?

        # if points_to_undistort:
        #     # Undistort all points at once
        #     undistorted_points = self.undistort_points(points_to_undistort)

        #     c: MatLike
        #     orig_cX: int
        #     orig_cY: int
        #     undist_cX: float
        #     undist_cY: float
        #     for (c, orig_cX, orig_cY, cA, range1), (undist_cX, undist_cY) in zip(
        #         contour_info, undistorted_points
        #     ):
        #         yNormalized: float = (self._height / 2 - undist_cY) / self._mtx[1, 1]
        #         xNormalized: float = (self._width / 2 - undist_cX) / self._mtx[0, 0]

        #         initial = np.array([1, 0, 0], dtype=np.float64)
        #         final = np.array([1, xNormalized, yNormalized], dtype=np.float64)
        #         rotation = Rotation3d(initial=initial, final=final)

        #         targets.append(Target(int(servertime), rotation, range1))

        #         if img_display is not None:
        #             DisplayUtil.note(img_display, c, orig_cX, orig_cY)

        #         result = self._model.predict(source=img, conf=0.25, verbose=False)[0]

        #         names.getattr(self._model,"names",{}) or {}
        #         for (cx, cy, w, h), score, cls in zip(
        #         result.boxes.xywhn.tolist(),
        #         result.boxes.conf.tolist(),
        #         result.boxes.cls.tolist()
        # ):
        #     box_info = {
        #         "cls": int(cls),
        #         "name": str(names.get(int(cls), int(cls))),
        #         "conf": round(float(score), 4),
        #         "cx": cx,
        #         "cy": cy,
        #         "w": w,
        #         "h": h,
        #     }
        #     boxes.append(box_info)
