from typing import override

from napa_vision.types import FiducialImageObservation

from app.apriltag.tag_detection_protocol import TagDetection


class NapaTagDetection(TagDetection):
    def __init__(self, detection: FiducialImageObservation) -> None:
        self._detection = detection

    @override
    def hamming(self) -> int:
        return self._detection.hamming or 0

    @override
    def center(self) -> tuple[float, float]:
        return tuple(self._detection.center + 0.5)  # type: ignore

    @override
    def corner(self, ndx: int) -> tuple[float, float]:
        p = self.corners()
        return (p[(2 * ndx)], p[(2 * ndx) + 1])

    @override
    def corners(self) -> tuple[float, float, float, float, float, float, float, float]:
        # napa corners is a (4, 2) array
        return tuple((self._detection.corners[[1, 0, 3, 2]] + 0.5).flatten().tolist())  # type: ignore

    @override
    def id(self) -> int:
        return self._detection.tag_id
