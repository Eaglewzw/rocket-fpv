"""Launch the installed Windows Gazebo server and GUI for the Rocket FPV bench."""
import json
import os
import subprocess
import sys
from pathlib import Path
from time import sleep

scene = Path(__file__).resolve().parent
prefix = Path(sys.prefix)
library = prefix / "Library"
run = scene.parent / ".gazebo-win" / ("session-" + str(os.getpid()))
run.mkdir(parents=True, exist_ok=True)
partition = "camera_preview_" + str(os.getpid())
env = dict(os.environ, GZ_PARTITION=partition, GZ_IP="127.0.0.1",
           GZ_SIM_RESOURCE_PATH=str(scene / "models"),
           GZ_SIM_SYSTEM_PLUGIN_PATH=str(library / "bin"),
           GZ_RENDERING_PLUGIN_PATH=str(library / "bin"),
           GZ_PHYSICS_ENGINE_PATH=str(library / "bin"),
           GZ_CONFIG_PATH=(library / "share/gz").as_posix(),
           QT_PLUGIN_PATH=str(library / "plugins"),
           OGRE2_RESOURCE_PATH=str(library / "bin/OGRE-Next"))
cmd = [str(prefix / "bin/ruby.exe"), str(library / "bin/gz"), "sim", "-v", "4"]
def launch(args, name):
    with (run / (name + ".log")).open("wb") as log:
        return subprocess.Popen(cmd + args, env=env, cwd=scene, stdout=log,
                                stderr=subprocess.STDOUT, creationflags=subprocess.CREATE_NO_WINDOW)

server = launch(["-s", "-r", str(scene / "worlds/preview.sdf")], "server")
panel = None
try:
    sleep(2)
    if server.poll() is not None:
        raise SystemExit("Gazebo server exited. See " + str(run / "server.log"))
    gui = launch(["-g", "--gui-config", str(scene / "preview.config")], "gui")
    (run / "state.json").write_text(json.dumps(dict(partition=partition,server=server.pid,gui=gui.pid,pitch_api=1)))
    panel = subprocess.Popen([sys.executable,str(scene/"camera_pitch.py"),"--partition",partition],
                             cwd=scene,env=env,creationflags=subprocess.CREATE_NO_WINDOW)
    print("Gazebo Rocket FPV | " + str(run), flush=True)
    while gui.poll() is None and server.poll() is None:
        sleep(1)
    if gui.poll() is None:
        gui.terminate()
    if server.poll() not in (None,0) or gui.poll() not in (None,0):
        raise SystemExit("Gazebo exited. See logs in " + str(run))
finally:
    if panel is not None and panel.poll() is None:
        panel.terminate()
    if server.poll() is None:
        server.terminate()
    server.wait()
