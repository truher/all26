import cv2
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_protocol import Projection


class BrownConrady(Projection):
    """Brown-Conrady four-parameter model implemented using OpenCV."""

    def __init__(
        self,
        mtx: NDArray[np.float32],
        dist: NDArray[np.float32],
        width: int,
        height: int,
    ) -> None:
        self._mtx = mtx
        self._dist = dist
        dim = (width, height)
        new_K, _ = cv2.getOptimalNewCameraMatrix(mtx, dist, dim, 1, dim)

        # Use cv2.CV_16SC2 for faster fixed-point remapping (returns map1 and empty map2)
        self._map1, self._map2 = cv2.initUndistortRectifyMap(
            mtx, dist, None, new_K, dim, cv2.CV_16SC2
        )

    def undistort(self, img: MatLike) -> MatLike:
        # return cv2.undistort(img, self._mtx, self._dist)
        return cv2.remap(img, self._map1, self._map2, cv2.INTER_LINEAR)

    def undistortPoints(self, pairs: MatLike) -> MatLike:
        # no "P" here so normalized coordinates
        criteria = (cv2.TermCriteria_COUNT | cv2.TermCriteria_EPS, 40, 0.01)
        return cv2.undistortPoints(pairs, self._mtx, self._dist, criteria=criteria)

    def noise(self, pairs: MatLike) -> NDArray[np.float32]:
        return np.array([[1,0],[0,1]])

