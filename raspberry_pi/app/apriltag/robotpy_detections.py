from typing import override

from robotpy_apriltag import AprilTagDetection

from app.apriltag.tag_detection_protocol import TagDetection


def pt(x: AprilTagDetection.Point) -> tuple[float, float]:
    return (x.x, x.y)


class RobotPyTagDetection(TagDetection):
    def __init__(self, detection: AprilTagDetection) -> None:
        self._detection = detection

    @override
    def hamming(self) -> int:
        return self._detection.getHamming()

    @override
    def center(self) -> tuple[float, float]:
        return pt(self._detection.getCenter())

    @override
    def corner(self, ndx: int) -> tuple[float, float]:
        return pt(self._detection.getCorner(ndx))

    @override
    def corners(self) -> tuple[float, float, float, float, float, float, float, float]:
        return self._detection.getCorners((0, 0, 0, 0, 0, 0, 0, 0))

    @override
    def id(self) -> int:
        return self._detection.getId()
