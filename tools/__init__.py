"""Host tools for offline tests and simulations."""
import os
from pathlib import Path
import shutil


def host_cxx():
    """Use CXX first, then a local Helm compiler wrapper or g++ on PATH."""
    if os.environ.get("CXX"):
        return os.environ["CXX"]
    root = Path(__file__).resolve().parents[2]
    local = root / "build/ident/hostbin/g++.cmd"
    if os.name == "nt" and (root / "Modules/modules.yaml").is_file() and local.is_file():
        return str(local)
    compiler = shutil.which("g++")
    if not compiler:
        raise RuntimeError("Host tests require a C++17 compiler. Set CXX or install g++.")
    return compiler
