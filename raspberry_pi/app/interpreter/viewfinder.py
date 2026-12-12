# pylint: disable=C0114,C0115,C0116,E0401,E1101,R0903,W2301
from collections.abc import Buffer
from datetime import datetime
from typing import override

from cv2.typing import MatLike

from app.camera.camera_protocol import Request
from app.config.identity import Identity
from app.dashboard.display_factory import DisplayFactory
from app.dashboard.display_util import DisplayUtil
from app.decoder.decoder_protocol import Decoder
from app.interpreter.interpreter_protocol import Interpreter
from app.network.network_protocol import Network
from app.util.timestamps import Timestamps


class Viewfinder(Interpreter):
    """An interpreter that does nothing but publish its input."""

    def __init__(
        self,
        identity: Identity,
        network: Network,
        decoder: Decoder
    ) -> None:
        print(f"[{datetime.now()}] *** Interpreter: Viewfinder")
        self._decoder = decoder
        self._display = DisplayFactory.get(identity, 100, 100)

        # network output for camera FPS
        self._fps = network.get_double_sender("fps")

    @override
    def interpret(self, req: Request) -> None:
        buffer: Buffer
        with req.buffer() as buffer:
            img_bgr: MatLike | None = self._decoder.color(buffer)
            if img_bgr is None:
                return
            fps = req.fps()
            self._fps.send(fps)
            delay_us = Timestamps.delta_us(req.timestamp_boottime_us())
            DisplayUtil.text(img_bgr, f"FPS {fps:3.1f}", (5, 5), 0)
            DisplayUtil.text(img_bgr, f"delay (ms) {delay_us/1000:2.0f}", (5, 5), 1)
            self._display.put(img_bgr)
