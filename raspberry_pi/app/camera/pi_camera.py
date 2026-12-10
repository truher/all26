from app.camera.camera_protocol import Camera
from app.camera.fake_camera import FakeCamera
from app.config.identity import Identity


class PiCamera:
    @staticmethod
    def get(identity: Identity, num: int) -> Camera:
        try:
            from app.camera.picamera2_camera import Picamera2Camera

            return Picamera2Camera(identity, num)
        except ImportError:
            return FakeCamera("images/tag_and_board.jpg", (5504, 3096), 0)
