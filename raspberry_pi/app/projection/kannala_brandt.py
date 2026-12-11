import cv2
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_protocol import Projection


class KannalaBrandt(Projection):
    """Kannala-Brandt four-parameter model implemented using OpenCV.

    see https://medium.com/@kennethjiang/calibrate-fisheye-lens-using-opencv-333b05afa0b0
    see https://medium.com/@kennethjiang/calibrate-fisheye-lens-using-opencv-part-2-13990f1b157f
    """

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
        # 0 -> crop out all black edges
        # 1 -> keep all source pixels
        balance = 0.0
        new_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            mtx, dist, dim, np.eye(3), balance=balance
        )
        self._map1, self._map2 = cv2.fisheye.initUndistortRectifyMap(
            mtx, dist, np.eye(3), new_K, dim, cv2.CV_16SC2
        )
        # compute forward map for undistort points

    def undistort(self, img: MatLike) -> MatLike:
        # return cv2.fisheye.undistortImage(img)
        return cv2.remap(
            img,
            self._map1,
            self._map2,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )

    def undistortPoints(self, pairs: MatLike) -> MatLike:
        # no "P" here so normalized coordinates
        criteria = (cv2.TermCriteria_COUNT | cv2.TermCriteria_EPS, 40, 0.01)
        return cv2.fisheye.undistortPoints(
            pairs, self._mtx, self._dist, criteria=criteria
        )

    def noise(self, pairs: MatLike) -> NDArray[np.float32]:
        return np.array([[1,0],[0,1]])
