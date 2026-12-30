"""Run official Erebus matches on isolated project copies with Webots.

Usage: python verify_matches.py --output <new directory> [world ...]
The probe runs only on the supervisor side. No test inputs are sent to the
participant robot. The competition supervisor source and rule settings are
copied from the workspace. The upload server and version check are unused.
"""
import argparse
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import time

from audit_route import audit

HERE = Path(__file__).resolve().parent
GAME = HERE.parent/"Erebus-27.0.0"/"game"
WORLDS = ["mapping_example_1","2027_d1r1","2027_d1r2","2027_d2r1","2027_d2r2"]

EXTRA_WORLDS = ["mapping_example_1_cyan_tiles","world1","world2","world3","world4","mapping_example_2","mapping_example_3","NewPassages"]

PROBE = """
from pathlib import Path
import sys
import traceback
root = Path(__file__).resolve().parents[3]
sys.stdout = sys.stderr = open(root/"match.log", "w", buffering=1)
try:
    import ControllerUploader
    ControllerUploader.start = lambda **kwargs: None
    from MainSupervisor import Erebus, GameState
    Erebus._get_erebus_version = lambda self: None
    s = Erebus()
    process = s._process_message
    def trace(message):
        if len(message)==2 and isinstance(message[0],tuple):
            print("REPORT",round(s.time_elapsed,3),message,round(s.robot_obj._robot_time_stopped,3))
        return process(message)
    s._process_message = trace
    s.simulationSetMode(s.SIMULATION_MODE_FAST)
    s._process_rw_message("run")
    assert s._game_state == GameState.MATCH_RUNNING
    previous = -1
    while s._game_state == GameState.MATCH_RUNNING:
        s.update()
        r = s.robot_obj
        if r.in_simulation and (int(s.time_elapsed*5) != previous or r.sent_maps):
            previous = int(s.time_elapsed*5)
            home = s.tile_manager.start_tile.check_position(r.position)
            print("TRACK",round(s.time_elapsed,3),*r.position,round(r.battery.level,2),
                  len(r.visited_checkpoints),home,r.sent_maps)
            if r.sent_maps:
                print("MAP", r.map_score_percent)
                if s.time_elapsed-s._submitted_map[2] > 1:
                    break
        if previous % 5 == 0 and (root/"stop").exists():
            break
    print("HISTORY",r.history.master_history)
    print("SCORE",r.get_score())
    print("FINISH",s.time_elapsed,r.battery.level)
except BaseException:
    traceback.print_exc()
finally:
    if "s" in globals():
        s.simulationQuit(0)
"""


def run(engine, directory, name, bundle, tcp_port=None, trace_calls=False, pause=0.):
    directory.mkdir()
    game = directory/"game"
    shutil.copytree(GAME,game,ignore=shutil.ignore_patterns("__pycache__","logs","_avast_"))
    supervisor = game/"controllers/MainSupervisor"
    (supervisor/"config.txt").write_text(f"1,0,0,0,{int(bool(tcp_port))},0,uri:,0,,,0,0")
    (supervisor/"probe.py").write_text(PROBE)
    entry = supervisor/"MainSupervisor.py"
    source = entry.read_text(encoding="utf-8")
    main = "    erebus: Erebus = Erebus()"
    assert source.count(main) == 1
    entry.write_text(source.replace(main,"    import probe\n    raise SystemExit"),encoding="utf-8")
    proto = (game/"protos/custom_robot.proto").read_text()
    if 'name "lidar"' in proto or 'name "dsFL"' not in proto:
        raise ValueError("Expected the generated v9 robot")
    robot = game/"controllers/robot0Controller/robot0Controller.py"
    code = bundle
    code = code.replace("import types", "import types"+"\nsys.stdout=sys.stderr=open('../../../robot.log','w',buffering=1)")
    if os.environ.get("V9_CAPTURE"):
        # Instrument the isolated copy. No changes to the uploaded controller.
        capture = """
import zlib, struct
frames = open('../../../frames.bin','wb',buffering=262144)
def capture_frame(t,position,angle,cameras):
    if round(t/.032)%2:
        return
    for side,camera in zip((-1,1),cameras):
        frame = camera.getImage()
        if frame:
            data = zlib.compress(frame,1)
            frames.write(struct.pack('<ffffbH',t,*position,angle,side,len(data)))
            frames.write(data)
"""
        code = code.replace('import types', 'import types'+capture)
        code = code.replace('self.active = set()', r"self.active = {-1,1}\n        for camera in self.cameras: camera.enable(32)").replace("if side in self.active:", "if False:")
        code = code.replace("integrate(self.points,", r"capture_frame(hw.time(),self.position,self.angle,self.reader.cameras)\n        integrate(self.points,")
        code = code.replace('from sensors import DistanceSensors',r'from __main__ import capture_frame,frames\nfrom sensors import DistanceSensors')
        code = code.replace("self._submit_map()", r"frames.flush()\n        self._submit_map()")
    if trace_calls or pause:
        shutil.copyfile(HERE/"device_replay.py", robot.parent/"device_replay.py")
        code = code.replace("import types", f"""import types
import controller, device_replay, atexit
_real_robot = controller.Robot
def traced_robot():
    device = device_replay.record(_real_robot(),pause={pause!r})
    atexit.register(device.stream.file.close)
    return device
controller.Robot = traced_robot""",1)
    robot.write_text(code)
    world = game/"worlds"/(name+".wbt")
    # No browser window is needed for scripted matches.
    world.write_text(world.read_text().replace('window "MainSupervisorWindow"','window "<none>"'))
    started = time.perf_counter()
    args = [str(engine),"--batch","--no-rendering","--mode=fast","--minimize",
            "--stdout","--stderr",str(world)]
    options = {}
    if os.name == "nt":
        info = subprocess.STARTUPINFO()
        info.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        info.wShowWindow = subprocess.SW_HIDE
        options["startupinfo"] = info
    with (directory/"webots.log").open("w") as log:
        if tcp_port:
            args.insert(1, f"--port={tcp_port}")
            with subprocess.Popen(args,cwd=directory,stdout=log,stderr=subprocess.STDOUT,
                                  **options) as server:
                client = [str(engine.with_name("webots-controller.exe")), "--protocol=tcp",
                          "--ip-address=127.0.0.1", f"--port={tcp_port}",
                          "--robot-name=Erebus_Bot", str(robot)]
                try:
                    deadline = time.monotonic()+120
                    while not (directory/"match.log").exists():
                        if server.poll() is not None or time.monotonic()>deadline:
                            raise RuntimeError("Supervisor did not start")
                        time.sleep(.2)
                    with (directory/"client.log").open("w") as stream:
                        subprocess.run(client,cwd=robot.parent,stdout=stream,
                                       stderr=subprocess.STDOUT,timeout=730,check=True,**options)
                    if server.wait(timeout=45):
                        raise RuntimeError("Webots exited unsuccessfully")
                finally:
                    if server.poll() is None:
                        server.terminate()
        else:
            subprocess.run(args,cwd=directory,stdout=log,stderr=subprocess.STDOUT,
                           check=True,**options)
    print(name, "wall seconds",round(time.perf_counter()-started,2),flush=True)
    lines = (directory/"match.log").read_text().splitlines()
    if not lines or not lines[-1].startswith("FINISH ") or not any(
            row.startswith("SCORE ") for row in lines):
        print(f"{name} incomplete supervisor run. Inspect {directory/'match.log'}",flush=True)
        return False
    audit(directory, world)
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pause", type=float, default=0.,
                        help="Test only: pause client once after 625 steps and save device trace")
    parser.add_argument("--trace", action="store_true", help="Save exact Webots device calls for offline replay")
    parser.add_argument("--tcp-port", type=int, help="Rehearse Webots external controller over loopback TCP")
    parser.add_argument("--output",type=Path)
    parser.add_argument("--engine",type=Path,default=Path(os.environ.get(
        "WEBOTS_HOME","C:/Program Files/Webots"))/"msys64/mingw64/bin/webots.exe")
    parser.add_argument("--all", action="store_true",help="Run all public practice worlds sequentially")
    parser.add_argument("maps",nargs="*")
    args = parser.parse_args()
    if not 0<=args.pause<=120:
        parser.error("Pause must be between 0 and 120 seconds")
    output = args.output or Path(tempfile.mkdtemp(prefix="v9_matches_"))
    output.mkdir(parents=True,exist_ok=True)
    print("Match logs", output, flush=True)
    bundle = (HERE/"robot0Controller.py").read_text()
    if args.all and args.maps:
        parser.error("Choose --all or explicit worlds")
    selected = WORLDS + EXTRA_WORLDS if args.all else args.maps or WORLDS
    if len(set(selected))!=len(selected):
        parser.error("Use a new output folder for each repeat")
    for name in selected:
        if name not in WORLDS + EXTRA_WORLDS:
            parser.error("Unknown world")
        if (output/("v9_match_"+name)).exists():
            parser.error(f"Existing output for {name}. Choose a new folder.")
    incomplete = []
    for name in selected:
        if (output/"stop").exists():
            print("Stopping before",name,flush=True)
            break
        if not run(args.engine, output.resolve()/("v9_match_"+name), name, bundle,
                   args.tcp_port,args.trace,args.pause):
            incomplete.append(name)
    if incomplete:
        raise SystemExit("Incomplete supervisor matches: "+", ".join(incomplete))
