import unittest

from app.util.files import read_txt_file


class FilesTest(unittest.TestCase):
    def test1(self) -> None:
        filestr = read_txt_file("projection/mrcal/blarg.txt")
        self.assertEqual("blarg blarg blarg", filestr)
