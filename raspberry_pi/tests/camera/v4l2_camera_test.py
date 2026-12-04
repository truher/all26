import unittest

from cv2.typing import MatLike

from app.camera.size import Size
from app.camera.v4l2_camera import V4L2Camera
from app.config.identity import Identity
from app.decoder.yuv420_decoder import Yuv420Decoder


class V4L2CameraTest(unittest.TestCase):
    @unittest.skip("requires loopback")
    def test0(self) -> None:
        """Publish a loopback image and read it.

        set up a loopback on video10:
        sudo modprobe v4l2loopback video_nr=10 card_label="Test"

        publish to it:
        ffmpeg -loop 1 -re -i fuel.png -f v4l2 -pix_fmt yuv420p /dev/video10
        
        remove it:
        sudo modprobe -r v4l2loopback
        """
        identity = Identity.DEV
        decoder = Yuv420Decoder(
            Size(sensor_width=540, sensor_height=960, width=540, height=960)
        )
        camera = V4L2Camera(identity, decoder)
        request = camera.capture_request()
        with request.buffer() as buffer:
            img: MatLike = decoder.color(buffer)  # type: ignore
            print(img.shape)
