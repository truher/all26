# pylint: disable=C0114,C0115,C0116,E0401,R0902,R0913,R0917
import subprocess
import time
from collections.abc import Buffer
from contextlib import AbstractContextManager
from datetime import datetime
from pprint import pprint
from types import SimpleNamespace
from typing import Any, override

import numpy as np
from numpy.typing import NDArray
from picamera2 import (  # type:ignore
    CompletedRequest,  # type: ignore
    Picamera2,  # type: ignore
    libcamera,  # type: ignore
)
from picamera2.request import _MappedBuffer  # type: ignore

from app.camera.camera_protocol import Camera
from app.camera.capture_timestamp import CaptureTimestamp
from app.camera.config.config_factory import ConfigFactory
from app.camera.config.config_protocol import Config
from app.camera.distortion import Distortion
from app.camera.intrinsic import Intrinsic
from app.camera.model import Model
from app.camera.request_protocol import Request
from app.camera.size import Size
from app.config.identity import Identity
from app.decoder.decoder_protocol import Decoder
from app.util.timer import Timer

# Extra constant delay.
EXTRA_DELAY_MS: float = 2.5


class Picamera2Camera(Camera):
    """This is a wrapper for Picamera2.

    It handles configuration of each camera according to the Pi identity.

    For more on the Picamera2 library, see the manual:

    https://datasheets.raspberrypi.com/camera/picamera2-manual.pdf

    and the source:

    https://github.com/raspberrypi/picamera2/

    This can be used for USB cameras, but V4L2Camera is a better choice.
    """

    def __init__(self, identity: Identity, num: int) -> None:
        print(f"[{datetime.now()}] " + "*** Camera: RealCamera")

        if not Picamera2.global_camera_info(): # type: ignore
            raise RuntimeError("no camera attached")

        Picamera2.set_logging(Picamera2.INFO)  # type: ignore
        # debug logs with every frame (!)
        # Picamera2.set_logging(Picamera2.DEBUG)  # type: ignore

        self._capture_error: bool = False

        self._cam: Picamera2 = Picamera2(num)  # type: ignore

        self.identity = identity
        self._num = num

        print(f"[{datetime.now()}] " + "*** SENSOR MODES AVAILABLE")
        pprint(self._cam.sensor_modes)  # type: ignore

        print(f"[{datetime.now()}] " + "*** CAMERA CONTROLS")
        pprint(self._cam.camera_controls)  # type: ignore

        print(f"[{datetime.now()}] " + "*** RAW MODES")
        pprint(self._cam._raw_modes)  # type: ignore

        self._mtx: Intrinsic = Intrinsic(identity)
        self._dist: Distortion = Distortion(identity)

        self._model: Model = Model.get(self._cam.camera_properties)  # type: ignore
        self._size: Size = Size.from_model(self._model)

        config: Config = ConfigFactory.get(identity, self._model)
        print(f"[{datetime.now()}] " + "*** CONFIG")
        pprint(config)
        self._camera_config: dict[str, Any] = self._get_config(  # type: ignore
            config,
            identity,
            self._cam,  # type: ignore
        )

        self._decoder: Decoder = config.decoder()
        self._timestamp: CaptureTimestamp = CaptureTimestamp(
            config.extra_delay_ms(),
            config.controls().get("AeEnable", True),
            config.controls().get("ExposureTime", 1000),
        )

        print(f"[{datetime.now()}] " + "*** REQUESTED CONFIG")
        pprint(self._camera_config)

        # optimal alignment makes the ISP a little faster
        self._cam.align_configuration(self._camera_config, optimal=True)  # type: ignore
        print(f"[{datetime.now()}] " + "*** ALIGNED CONFIG")
        pprint(self._camera_config)

        # The upstream camera lib (picamera2) creates a shallow copy of the parameter; so the variable gets modified
        # because of this we have to use something like a string repr to know if it has been changed (we can't deepcopy the config)
        size_before_config = repr(self._camera_config["main"]["size"])
        self._cam.configure(self._camera_config)  # type: ignore
        if size_before_config != repr(self._camera_config["main"]["size"]):
            raise ValueError("Config check fail")

        self._cam.start()  # type: ignore
        # Controls need to be set *after* the camera starts,
        # or AeEnable doesn't do anything!
        self._cam.set_controls(config.controls())  # type: ignore
        # nanoseconds just before the previous frame capture
        self._frame_time = Timer.time_ns()
        print(f"[{datetime.now()}] " + "*** Camera setup complete")

    @override
    def num(self) -> int:
        return self._num

    @override
    def capture_request(self) -> Request:
        capture_start: int = Timer.time_ns()
        try:
            req: CompletedRequest = self._cam.capture_request(wait=2.0)  # type: ignore
            total_time_ms = (capture_start - self._frame_time) / 1000000
            self._frame_time = capture_start
            fps = 1000 / total_time_ms
            return Picamera2Request(req, fps, self._decoder, self._timestamp)  # type: ignore
        except Exception as e:
            print(f"[{datetime.now()}] " + f"*** Camera capture request error: {e!r}")
            self._capture_error = True
            self._power_cycle_usb()
            raise

    @override
    def stop(self) -> None:
        # _cam.stop() can block after a USB disconnect, so we skip it
        # if a capture request errored out
        if not self._capture_error:
            self._cam.stop()  # type: ignore
        print(f"[{datetime.now()}] " + "*** Camera stop")

    @override
    def get_size(self) -> Size:
        return self._size

    @override
    def get_intrinsic(self) -> NDArray[np.float32]:
        return self._mtx.get()

    @override
    def get_dist(self) -> NDArray[np.float32]:
        return self._dist.get()

    def _get_config(
        self,
        conf: Config,
        identity: Identity,
        cam: Picamera2,  # type: ignore
    ) -> dict[str, Any]:
        """Produce a camera configuration dict for a single
        "main" stream.  Years ago, we attempted to use both "main"
        and "lores" so we could run both color and greyscale
        detection on the same frame without conversion, but we
        never really needed that, and it's not supported for
        UVC cameras, so it's gone.  There's just one "main"
        stream."""
        controls = conf.controls()
        print(f"[{datetime.now()}] " + "*** REQUESTED CONTROLS:")
        pprint(controls)
        return cam.create_still_configuration(  # type: ignore
            buffer_count=conf.buffer_count(),
            queue=conf.queue(),
            sensor=conf.sensor(),
            main=conf.main(),
            raw=conf.raw(),
            transform=self._transform(conf.flip(identity)),  # type: ignore
            controls=controls,
        )

    def _transform(self, flip: bool) -> libcamera.Transform:  # type:ignore
        """See libcamera/src/libcamera/transform.cpp."""
        if flip:
            return libcamera.Transform(  # type: ignore
                rotation=0,
                hflip=True,
                vflip=True,
                transpose=False,
            )
        else:
            return libcamera.Transform()  # type: ignore

    def _check_config(self, config: Config):  # TODO: Re-implement entirely
        """Verify the requested config matches the camera config."""
        print(f"[{datetime.now()}] " + "*** CONFIG CHECK")
        pprint(self._camera_config)
        pprint(self._cam.camera_configuration())  # type: ignore
        if not config.ok(self._camera_config, self._cam.camera_configuration()):  # type: ignore
            raise ValueError("Config check fail")
        print(f"[{datetime.now()}] " + "CONFIG CHECK GOOD")

    def _power_cycle_usb(self) -> None:
        """Cut power to all USB ports. On the Pi 5 the ports share one power
        switch, so turning off just the camera's port leaves 5 V on and
        doesn't reset a wedged camera."""
        print(f"[{datetime.now()}] *** USB power cycle")
        try:
            for hub in ("1", "2", "3", "4"):
                subprocess.run(
                    ["/usr/sbin/uhubctl", "-l", hub, "-a", "off"],
                    capture_output=True,
                    timeout=10,
                    check=False,
                )
            time.sleep(3)
            for hub in ("1", "2", "3", "4"):
                subprocess.run(
                    ["/usr/sbin/uhubctl", "-l", hub, "-a", "on"],
                    capture_output=True,
                    timeout=10,
                    check=False,
                )
        except (OSError, subprocess.SubprocessError) as e:
            print(f"[{datetime.now()}] *** USB power cycle failed: {e!r}")

    @staticmethod
    def global_camera_info() -> list[SimpleNamespace]:
        devices: list[dict[str, str | int]] = Picamera2.global_camera_info() # type: ignore
        return [
            SimpleNamespace(
                id=i["Id"], location=i["Location"], model=i["Model"], number=i["Num"]
            )
            for i in devices # type: ignore
        ]


class Picamera2Request(Request):
    def __init__(
        self,
        req: CompletedRequest,  # type: ignore
        fps: float,
        decoder: Decoder,
        timestamp: CaptureTimestamp,
    ):
        # Before we get a CompletedRequest, its constructor has used the
        # camera allocator sync property to:
        # * instantiate a DMA allocator sync for each buffer
        # * tell the camera allocator to mark the buffers as 'in use'
        # * __enter__() each buffer's DmaSync, which calls ioctl DMA_BUF_SYNC_START
        self._req: CompletedRequest = req
        self._fps = fps
        self._decoder = decoder
        self._timestamp = timestamp

    @override
    def decoder(self) -> Decoder:
        return self._decoder

    @override
    def fps(self) -> float:
        return self._fps

    @override
    def timestamp_boottime_us(self) -> int:
        metadata: dict[str, Any] = self._req.get_metadata()  # type: ignore
        return self._timestamp.timestamp_boottime_us(metadata)  # type: ignore

    @override
    def buffer(self) -> AbstractContextManager[Buffer]:
        # Returns AbstractContextManager[Buffer] because the flow is:
        #
        # During picamera2.configure(), the DmaAllocator allocates
        # the requested (buffer_count) number of dma buffers, which
        # are mmap.mmap objects, which are Buffers.
        #
        # The camera uses DmaAllocator, whose sync property
        # is the DmaSync constructor.
        #
        # The _MappedBuffer constructor invokes the DmaSync constructor
        # to get a DmaSync.  _MappedBuffer.__enter__() delegates to DmaSync to
        # do the ioctl DMA_BUF_SYNC_START (again), and return the mmap.
        #
        # _MappedBuffer.__exit__() also delegates to DmaSync, which implements
        # DMA_BUF_SYNC_END.
        #
        # since _MappedBuffer implements __enter__ and __exit__, we
        # can duck-type it an AbstractContextManager.
        #
        # Note that when the _MappedBuffer is __exit__'ed, the DMA buffer should
        # not be touched anymore, which means not using numpy views on it.
        # The Picamera code addresses this in CompletedRequest.make_buffer by
        # *copying* the buffer, but we definitely don't want to do that.  Just
        # do all your work on the buffer within the scope of the context manager.
        #
        # This use of _MappedBuffer is not necessary for the buffer-reservation
        # (it's done by the CompletedRequest), but using _MappedBuffer is, by far,
        # the easiest way to get at the mmap buffer.
        #
        # To use the buffer, you can pass it to np.frombuffer().
        return _MappedBuffer(self._req, "main")  # type: ignore

    @override
    def release(self) -> None:
        # Calls DmaSync.__exit__() which invokes ioctl DMA_BUF_SYNC_END
        # to release the DMA buffer, and unmark the app-level 'in use' flag.
        # Note that the _MappedBuffer has already done the ioctl work, so this
        # is redundant.
        self._req.release()  # type: ignore
