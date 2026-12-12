from importlib import resources


def read_txt_file(path: str) -> str:
    """Read a file from the source tree into a string.

    :path: relative to "app", e.g. projection/mrcal/blarg.txt

    Works for zip file (deployed) and source tree (testing)."""

    pkg = resources.files("app")
    file = pkg.joinpath(path)
    return file.read_text()