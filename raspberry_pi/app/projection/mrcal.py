# type: ignore
import io
from typing import override

import mrcal
import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray

from app.projection.projection_protocol import Projection
from app.util.files import read_txt_file


class Mrcal(Projection):
    """mrcal model loaded from file."""

    def __init__(self, filename: str) -> None:
        self._model = mrcal.cameramodel(io.StringIO(read_txt_file(filename)))
        print(f"imager size {self._model.imagersize()}")
        kscale = mrcal.scale_focal__best_pinhole_fit(self._model, "corners")
        print(f"scale: {kscale}")
        scale = 1.0 / kscale
        self._pinhole = mrcal.pinhole_model_for_reprojection(
            self._model, scale_focal=1.0, scale_image=scale
        )
        self._transform_map = mrcal.image_transformation_map(self._model, self._pinhole)
        print(f"transform map shape {self._transform_map.shape}")

        d_dy, d_dx = np.gradient(self._transform_map, axis=(0, 1))
        print(f"d_dx shape: {d_dx.shape}")
        print(f"d_dy shape: {d_dy.shape}")

        J_inv = np.empty(self._transform_map.shape[:2] + (2, 2), dtype=np.float64)
        J_inv[..., 0, 0] = d_dx[..., 0]  # dx_from / dx_to
        J_inv[..., 0, 1] = d_dy[..., 0]  # dx_from / dy_to
        J_inv[..., 1, 0] = d_dx[..., 1]  # dy_from / dx_to
        J_inv[..., 1, 1] = d_dy[..., 1]  # dy_from / dy_to
        print(f"Jinv shape: {J_inv.shape}")

        # 4. Invert J_map to get J_prop = d(q_to) / d(q_from)
        # (Mask out invalid/NaN regions of mapxy first to avoid LinAlgError)
        valid = np.all(np.isfinite(J_inv), axis=(-2, -1))
        self._J = np.full_like(J_inv, np.nan)

        # invert to get the forward jacobian, d(u',v')/d(u,v)
        self._J[valid] = np.linalg.inv(J_inv[valid])

        self._J = np.linalg.inv(J_inv)
        print(f"J shape: {self._J.shape}")

    @override
    def undistort(self, img: MatLike) -> MatLike:
        return mrcal.transform_image(img, self._transform_map)

    # def undistortPoints(self, pairs: MatLike) -> MatLike:
    #     v = mrcal.unproject(pairs, *self._model.intrinsics())
    #     return mrcal.project(v, *self._pinhole.intrinsics())

    @override
    def cov(self, cov: NDArray[np.float32], pairs: MatLike) -> NDArray[np.float32]:
        # this function models only detection noise, not projection error.
        # TODO: add projection_uncertainty
        # pairs are undistorted, i.e. they lie in (u',v')
        # pairs shape is (N, 1, 2) in pixels, e.g. [[[u0',v0']],[[u1',v1']],...]
        uprime = pairs[:, 0, 0].astype(int)
        vprime = pairs[:, 0, 1].astype(int)
        print(f"uprime\n{uprime}")
        print(f"vprime\n{vprime}")

        # self._J shape is (H, W, 2, 2)
        # this yields the Jacobian per point, (N, 2, 2)
        J = self._J[vprime, uprime]
        print(f"J\n{J}")

        covprime = np.einsum("...ij,...jk,...lk->...il", J, cov, J)

        lensmodel, intrinsics = self._model.intrinsics()
        q = pairs.reshape(-1, 2).astype(float)
        print(f"q: {q}")
        v = mrcal.unproject(q, lensmodel, intrinsics, normalize=True)
        p_cam = v * 2.0  # random guess at distance
        pu = mrcal.projection_uncertainty(p_cam, self._model)
        print(f"pu\n{pu}")
        print(f"covprime\n{covprime}")
        total_uncertainty = pu + covprime
        print(f"total uncertainty\n{total_uncertainty}")
        return total_uncertainty
