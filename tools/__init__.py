"""Host tools for offline tests and simulations."""
import os
import shutil


def host_cxx():
    """Use CXX when specified, otherwise find g++ on PATH."""
    if os.environ.get("CXX"):
        return os.environ["CXX"]
    compiler = shutil.which("g++")
    if not compiler:
        raise RuntimeError("Host tests require a C++17 compiler. Set CXX or install g++.")
    return compiler
