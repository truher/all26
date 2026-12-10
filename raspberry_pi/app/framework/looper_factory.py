from datetime import datetime
from threading import Event

from app.analysis.apriltags import AprilTags
from app.analysis.fake_analysis import FakeColorAnalysis
from app.analysis.napa import Napa
from app.camera.camera_loop import CameraLoop
from app.camera.camera_protocol import Camera
from app.camera.fake_camera import FakeCamera
from app.camera.gmsl_camera import GMSLCamera
from app.camera.no_camera import NoCamera
from app.camera.pi_camera import PiCamera
from app.camera.size import Size
from app.camera.v4l2_camera import V4L2Camera
from app.config.identity import Identity
from app.decoder.mjpeg_decoder import MjpegDecoder
from app.decoder.uyvy_decoder import UyvyDecoder
from app.framework.looper import Looper
from app.interpreter.dual_interpreter import DualInterpreter
from app.interpreter.viewfinder import Viewfinder
from app.network.network_protocol import Network
from app.network.real_network import RealNetwork
from app.util.timestamps import Timestamps


class LooperFactory:
    """Create a list of loopers to run based on identity."""

    @staticmethod
    def get(done: Event) -> list[Looper]:
        identity: Identity = Identity.get()
        print(f"[{datetime.now()}] *** LooperFactory for identity: {identity}")
        network: Network = RealNetwork(identity, done)
        timestamps = Timestamps(network)
        camera: Camera
        match identity:
            case Identity.BALL_DETECT:
                # This has the GMSL camera.
                camera = GMSLCamera(
                    identity,
                    0,
                    UyvyDecoder(
                        Size(
                            sensor_width=1920,
                            sensor_height=1080,
                            width=1920,
                            height=1080,
                        )
                    ),
                )
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity,
                            network,
                            timestamps,
                            AprilTags(identity, camera, network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.CAMERA_FRONT:
                # This has the Thriftiest Cam, an OV9281 USB camera.
                camera = V4L2Camera(
                    identity,
                    0,
                    MjpegDecoder(
                        Size(
                            sensor_width=1920,
                            sensor_height=1080,
                            width=1920,
                            height=1080,
                        )
                    ),
                )
                return [
                    CameraLoop(
                        camera,
                        DualInterpreter(
                            identity,
                            network,
                            timestamps,
                            AprilTags(identity, camera, network),
                            FakeColorAnalysis(),
                        ),
                        done,
                    )
                ]

            case Identity.DESKTOP:
                return [
                    CameraLoop(
                        FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0),
                        DualInterpreter(
                            identity, network, timestamps, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.SIM0:
                return [
                    CameraLoop(
                        NoCamera(),
                        DualInterpreter(
                            identity, network, timestamps, Napa(network), None
                        ),
                        done,
                    )
                ]

            case Identity.FUNNEL:
                return [
                    CameraLoop(
                        FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0),
                        Viewfinder(identity, network),
                        done,
                    )
                ]

            case _:
                return [
                    CameraLoop(
                        PiCamera.get(identity, 0),
                        DualInterpreter(
                            identity, network, timestamps, Napa(network), None
                        ),
                        done,
                    )
                ]
