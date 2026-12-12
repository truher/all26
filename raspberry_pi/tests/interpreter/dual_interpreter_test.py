import unittest

from app.analysis.fake_analysis import FakeColorAnalysis, FakeMonoAnalysis
from app.camera.fake_camera import FakeCamera
from app.config.identity import Identity
from app.decoder.mat_decoder import MatDecoder
from app.interpreter.dual_interpreter import DualInterpreter
from app.network.fake_network import FakeNetwork
from app.util.timestamps import Timestamps


class DualInterpreterTest(unittest.TestCase):
    def test_basic(self) -> None:
        camera = FakeCamera("images/green_blob.jpg")
        network = FakeNetwork()
        timestamps = Timestamps(network)
        analyzer_mono = FakeMonoAnalysis()
        analyzer_color = FakeColorAnalysis()
        decoder = MatDecoder()
        interp = DualInterpreter(
            Identity.DEV,
            network,
            timestamps,
            decoder,
            analyzer_mono,
            analyzer_color,
        )
        request = camera.capture_request()
        interp.interpret(request)
        self.assertEqual(1, analyzer_mono.count)
        self.assertEqual((600, 800), analyzer_mono.size)
        self.assertEqual(1, analyzer_color.count)
        self.assertEqual((600, 800, 3), analyzer_color.size)
