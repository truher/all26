# type: ignore
import mrcal
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_protocol import Projection


class Splined(Projection):
    """Splined stereographic model implemented using mrcal."""

    def __init__(self) -> None:
        self._model = mrcal.cameramodel("camera.cameramodel")
        self._pinhole = mrcal.pinhole_model_for_reprojection(self._model)
        self._transform_map = mrcal.image_transformation_map(self._model, self._pinhole)

    def undistort(self, img: MatLike) -> MatLike:
        return mrcal.transform_image(img, self._transform_map)

    def undistortPoints(self, pairs: MatLike) -> MatLike:
        v = mrcal.unproject(pairs, *self._model.intrinsics())
        return mrcal.project(v, *self._pinhole.intrinsics())


    def noise(self, pairs: MatLike) -> NDArray[np.float32]:
        return np.array([[1,0],[0,1]])

