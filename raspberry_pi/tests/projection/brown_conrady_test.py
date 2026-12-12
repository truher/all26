import unittest

import numpy as np

from app.camera.fake_camera import FakeCamera
from app.projection.brown_conrady import BrownConrady


class BrownConradyTest(unittest.TestCase):
    def test_undistort(self) -> None:
        mtx = np.array(
            [
                [943.2920845, 0.0, 681.6154074],
                [0.0, 943.3584029, 529.4306382],
                [0, 0, 1],
            ]
        )
        dist = np.array(
            [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
        )
        proj = BrownConrady(mtx, dist, 1456, 1088, 0.5)
        camera = FakeCamera("images/big_sharp.png")
        print(f"distorted img shape {camera._img.shape}")  # type: ignore
        img = proj.undistort(camera._img)  # type:ignore
        print(f"undistorted img shape {img.shape}")

        print(img)

    # def test_undistort_points(self) -> None:
    #     mtx = np.array(
    #         [
    #             [943.2920845, 0.0, 681.6154074],
    #             [0.0, 943.3584029, 529.4306382],
    #             [0, 0, 1],
    #         ]
    #     )
    #     dist = np.array(
    #         [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
    #     )
    #     proj = BrownConrady(mtx, dist, 1456, 1088, 0.5)
    #     distorted = np.array([[[943, 943]], [[100, 100]]], dtype=np.float64)
    # undistorted = proj.undistortPoints(distorted)
    # print(undistorted)

    def test_cov(self) -> None:
        mtx = np.array(
            [
                [943.2920845, 0.0, 681.6154074],
                [0.0, 943.3584029, 529.4306382],
                [0, 0, 1],
            ]
        )
        dist = np.array(
            # [0, 0, 0, 0]
            [-0.291773408, 0.09223526926, 0.0001767030772, -8.758271042e-05]
        )
        proj = BrownConrady(mtx, dist, 1456, 1088, 0.5)
        print(f"TEST: bigK\n{proj.big_K()}")

        cov = np.array([[1.0, 0.0], [0.0, 1.0]])
        # undistorted pixels, (u', v')
        pairs = np.array(
            [
                [[920, 690]], # center
                [[100, 100]], # upper left
                [[1800, 100]], # upper right
                [[1800, 1300]], # lower right
                [[100, 1300]], # lower left
            ]
        )
        covprime = proj.cov(cov, pairs)
        print(f"covprime:\n{covprime}")
