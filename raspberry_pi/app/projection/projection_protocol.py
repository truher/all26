from typing import Protocol

import numpy as np
from cv2.typing import MatLike
from numpy.typing import NDArray


class Projection(Protocol):
    """Interface spec for camera projection models."""

    def undistort(self, img: MatLike) -> MatLike:
        """Apply the reverse distortion map to the image."""
        ...

    def undistortPoints(self, pairs: MatLike) -> MatLike:
        """Apply the reverse distortion map to the points."""
        ...

    def noise(self, pairs: MatLike) -> NDArray[np.float32]:
        """Noise model for each pair, to reflect pixel scaling."""
        ...