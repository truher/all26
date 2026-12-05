# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0902,R0903,R0913,R0917,W2301
import dataclasses

from wpimath.geometry import Rotation3d, Transform3d
from wpiutil import wpistruct


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class Blip:
    """AprilTag pose"""

    timestamp: wpistruct.int64
    """server microseconds"""
    id: wpistruct.int32
    """tag id"""
    pose: Transform3d
    """camera-relative"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class BlipWithCorners:
    """AprilTag pose with corner pixels (x,y)
    
    This must match BlipWithCorners.java."""

    timestamp: wpistruct.int64
    """Server time in microseconds."""
    id: wpistruct.int32
    """Apriltag id number."""
    cx: float
    """Center x."""
    cy: float
    """Center y."""
    # The corners are laid out as primitives because python can't do an array.
    # https://github.com/robotpy/mostrobotpy/issues/272
    x0: float
    """Lower-left x."""
    y0: float
    """Lower-left y."""
    x1: float
    """Lower-right x."""
    y1: float
    """Lower-right y."""
    x2: float
    """Upper-right x."""
    y2: float
    """Upper-right y."""
    x3: float
    """Upper-left x."""
    y3: float
    """Upper-left y."""
    pose: Transform3d
    """Camera-relative pose."""

    @classmethod
    def make(
        cls,
        m_timestamp: wpistruct.int64,
        m_id: wpistruct.int32,
        center: tuple[float, float],
        corners: tuple[float, float, float, float, float, float, float, float],
        m_pose: Transform3d,
    ) -> "BlipWithCorners":
        """Make a BlipWithCorners using the corners tuple."""
        return cls(
            m_timestamp,
            m_id,
            center[0],
            center[1],
            corners[0],
            corners[1],
            corners[2],
            corners[3],
            corners[4],
            corners[5],
            corners[6],
            corners[7],
            m_pose,
        )


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class Target:
    """Game piece target.
    
    This must match Target.java."""
    # area: int
    """target area"""

    timestamp: wpistruct.int64
    """server microseconds"""
    sight: Rotation3d
    """camera-relative; note this is now oriented so Z is the camera bore, not X"""
    range: float
    """the target's distance in meters"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class SyncRequest:
    """Clock sync request packet.
    See lib/network/SYNC.md."""

    org: wpistruct.int64
    """client microseconds"""


@wpistruct.make_wpistruct  # type: ignore
@dataclasses.dataclass
class SyncReply:
    """Clock sync reply packet.
    See lib/network/SYNC.md."""

    org: wpistruct.int64
    """client microseconds"""
    rec: wpistruct.int64
    """server microseconds"""
    xmt: wpistruct.int64
    """server microseconds"""
