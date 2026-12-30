"""Bundle modular source files for Erebus' single-file controller uploader."""

import base64
import json
from pathlib import Path


MODULES = (
    "config",
    "localization",
    "planner",
    "mapping",
    "navigation",
    "robot",
    "sensors",
    "floor_detection",
    "faces",
    "rings",
    "maze_controller",
)


def build_bundle(source_dir: Path, output_file: Path) -> None:
    embedded_sources = {
        name: (source_dir / (name + ".py")).read_text(encoding="utf-8")
        for name in MODULES
    }
    weights = base64.b64encode((source_dir/"face_weights.npz").read_bytes()).decode("ascii")
    embedded_sources["faces"] = embedded_sources["faces"].replace('MODEL = ""',f'MODEL = "{weights}"')
    source_literal = json.dumps(embedded_sources, ensure_ascii=True)
    bundle = '''"""Self-contained Erebus upload of the modular v9 maze controller."""

import sys
import types

_SOURCES = %s
for _name, _source in _SOURCES.items():
    _module = types.ModuleType(_name)
    _module.__file__ = "<bundled/%%s>" %% _name
    sys.modules[_name] = _module
    exec(compile(_source, _module.__file__, "exec"), _module.__dict__)

from maze_controller import MazeController

if __name__ == "__main__":
    MazeController().run()
''' % source_literal
    output_file.parent.mkdir(parents=True, exist_ok=True)
    output_file.write_text(bundle, encoding="utf-8")


if __name__ == "__main__":
    source = Path(__file__).resolve().parent
    destination = (source.parent / "Erebus-27.0.0" / "game" / "controllers"
                   / "robot0Controller" / "robot0Controller.py")
    source_entrypoint = source / "robot0Controller.py"
    build_bundle(source, source_entrypoint)
    build_bundle(source, destination)
    print("Built %s" % source_entrypoint)
    print("Built %s" % destination)
