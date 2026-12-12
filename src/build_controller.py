"""Bundle modular source files for Erebus' single-file controller uploader."""

import json
from pathlib import Path


MODULES = (
    "config",
    "localization",
    "mapping",
    "navigation",
    "robot",
    "sensors",
    "lidar",
    "local_planner",
    "floor_detection",
    "token_detection",
    "maze_controller",
)


def build_bundle(source_dir: Path, output_file: Path) -> None:
    embedded_sources = {
        name: (source_dir / (name + ".py")).read_text(encoding="utf-8")
        for name in MODULES
    }
    source_literal = json.dumps(embedded_sources, ensure_ascii=True)
    bundle = '''"""Self-contained Erebus upload of the modular v10 maze controller."""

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
    destination = (source.parent.parent / "erebus-26.1" / "game" / "controllers"
                   / "robot0Controller" / "robot0Controller.py")
    source_entrypoint = source / "robot0Controller.py"
    build_bundle(source, source_entrypoint)
    build_bundle(source, destination)
    print("Built %s" % source_entrypoint)
    print("Built %s" % destination)
