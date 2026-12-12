import unittest

import numpy as np

from app.camera.fake_camera import FakeCamera
from app.projection.mrcal import Mrcal  # type: ignore


class MrcalTest(unittest.TestCase):
    def test_undistort(self) -> None:
        proj = Mrcal("projection/mrcal/photonvision.cameramodel")
        camera = FakeCamera("images/big_sharp.png")
        img = proj.undistort(camera._img)  # type: ignore
        print(img)

    # def test_undistort_points(self) -> None:
    #     proj = Mrcal("projection/mrcal/photonvision.cameramodel")
    #     distorted = np.array([[[0,0]],[[1,1]]], dtype=np.float64)
    #     undistorted = proj.undistortPoints(distorted)
    #     print(undistorted)

    def test_cov(self) -> None:
        proj = Mrcal("projection/mrcal/photonvision.cameramodel")
        # imager is 1600x896
        cov = np.array([[1.0, 0.0], [0.0, 1.0]])
        # undistorted pixels, (u', v')
        # use pixel values larger than the imager to be sure we're sampling the right map.
        pairs = np.array(
            [
                [[920, 690]], # center
                [[100, 100]], # upper left
                [[1610, 100]], # upper right
                [[1610, 901]], # lower right
                [[100, 901]], # lower left
            ]
        )
        covprime = proj.cov(cov, pairs)
        print(f"covprime:\n{covprime}")