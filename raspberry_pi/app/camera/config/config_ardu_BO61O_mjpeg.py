# pylint: disable=C0114,C0115,C0116,E0401,R0801
from datetime import datetime
from typing import Any, override

from app.camera.config.config_protocol import Config
from app.camera.size import Size


class ConfigArduMjpegBO61O(Config):
    """The Arducam camera, using the MJPEG encoding.

    The MJPEG encoding seems better for all uses than the
    YUYV encoding, because YUYV moves much more data.
    """

    def __init__(self, size: Size) -> None:
        print(f"[{datetime.now()}] " + "*** Config: ConfigArduMjpegBO61O")
        self._size = size

    @override
    def extra_delay_ms(self) -> float:
        return 2.5

    @override
    def main(self) -> dict[str, Any]:
        print("**** MAIN HERE HERE IS SIZE",(self._size.width, self._size.height))
        return {"format": "MJPEG", "size": (self._size.width, self._size.height)}

    @override
    def controls(self) -> dict[str, Any]:
        return {
            # ANALOGUE GAIN
            # To minimize blur, set this as high as possible.
            # On the Thiftycam the range is [1.0, 4.0]
            # 4.0 seems to produce lots of noise
            "AnalogueGain": 1.0,
            #
            # AUTO EXPOSURE
            # Must be true for outside or in bright sun.
            # "AeEnable": True,
            "AeEnable": False,
            # EXPOSURE TIME (microseconds)
            "ExposureTime": 10000,
        }
