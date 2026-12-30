"""Record and replay Webots device calls. Only used in isolated match copies."""
import base64
import gzip
import json
from pathlib import Path
import sys
import time
import types


def encode(value):
    if isinstance(value, (bytes, bytearray, memoryview)):
        return {"bytes":base64.b64encode(value).decode("ascii")}
    return value


class Difference(BaseException):
    """Stop even when the sensor adapter catches generic read errors."""


class Device:
    def __init__(self, stream, name, live=None):
        self.stream, self.name, self.live = stream, name, live

    def __getattr__(self, method):
        def call(*args):
            trace = self.stream
            if method == "step":
                trace.step += 1
                if trace.step==625 and getattr(trace,"pause",0):
                    # Delay just this test client. The supervisor clock and
                    # the controller packets remain completely unmodified.
                    time.sleep(trace.pause)
            if method.startswith("imageGet"):
                params = list(args[1:])
            else:
                params = [encode(v) for v in args]
            event = [self.name,method,params]
            if self.live is not None:
                result = getattr(self.live,method)(*args)
                payload = result is not None if method=="getDevice" else encode(result)
                trace.file.write(json.dumps([event,payload],separators=(",",":"))+"\n")
                if method=="getDevice":
                    return Device(trace,args[0],result) if result is not None else None
                return result
            line = trace.file.readline()
            if not line:
                raise Difference(f"Trace exhausted at step {trace.step} on {method}")
            recorded, payload = json.loads(line)
            if event!=recorded:
                raise Difference(f"Step {trace.step}: expected {str(recorded)[:120]}, got {str(event)[:120]}")
            if method=="getDevice":
                return Device(trace,args[0]) if payload else None
            if isinstance(payload,dict):
                return base64.b64decode(payload["bytes"])
            if method=="getTime":
                trace.seconds = payload
            return payload
        return call


def record(robot, path="calls.gz", pause=0.):
    stream = types.SimpleNamespace(step=0,pause=pause,file=gzip.open(path,"wt",compresslevel=1))
    return Device(stream,"robot",robot)


def replay(path):
    start = time.perf_counter()
    with gzip.open(path,"rt") as file:
        trace = types.SimpleNamespace(file=file,step=0,seconds=0.)
        module = types.ModuleType("controller")
        module.Robot = lambda: Device(trace,"robot")
        sys.modules["controller"] = module
        from maze_controller import MazeController
        import os
        import tempfile
        import contextlib
        with tempfile.TemporaryDirectory() as work:
            cwd = Path.cwd()
            try:
                os.chdir(work)
                with open(os.devnull,"w") as log, contextlib.redirect_stdout(log):
                    MazeController().run()
            finally:
                os.chdir(cwd)
        if file.readline():
            raise Difference(f"Controller stopped early at step {trace.step}")
    wall = time.perf_counter()-start
    print(f"{trace.step} matching steps, {trace.seconds:.2f} simulated seconds in {wall:.2f}s ({trace.seconds/wall:.1f}x)")


if __name__=="__main__":
    try:
        replay(Path(sys.argv[1]))
    except Difference as error:
        sys.exit(str(error))
