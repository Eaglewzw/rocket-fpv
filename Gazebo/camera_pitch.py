"""Rocket FPV camera pitch control. Command-line values and returned readings use degrees."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

SCENE = Path(__file__).resolve().parent
LOW, HIGH = 0., 90.
CMD = "/rocket_fpv/camera/pitch_cmd_rad"
STATE = "/rocket_fpv/camera/joint_state"

def session_environment(partition):
    env = os.environ.copy()
    if partition:
        env["GZ_PARTITION"] = partition
    elif os.name == "nt" and not env.get("GZ_PARTITION"):
        candidates = sorted((SCENE.parent/".gazebo-win").glob("session-*/state.json"),
                            key=lambda p:p.stat().st_mtime, reverse=True)
        for path in candidates:
            session = json.loads(path.read_text())
            if session.get("pitch_api"):
                env.update(GZ_PARTITION=session["partition"], GZ_IP="127.0.0.1")
                break
    return env

def topic(env, args):
    native = Path(sys.prefix)/"Library/libexec/gz/transport13/gz-transport-topic.exe"
    executable = [str(native)] if native.is_file() else [shutil.which("gz") or "gz", "topic"]
    run = subprocess.run(executable+args, env=env, capture_output=True, text=True,
                         timeout=8, creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
    if run.returncode:
        raise RuntimeError(run.stderr.strip() or "Gazebo Transport failed")
    return run.stdout

def set_pitch(degrees,env):
    if not math.isfinite(degrees):
        raise ValueError("Angle must be finite")
    angle = max(LOW,min(HIGH,degrees))
    topic(env,["-t",CMD,"-m","gz.msgs.Double","-p",f"data: {math.radians(angle):.12g}"])
    return angle

def read_pitch(env):
    frames = topic(env,["-e","-n","1","-t",STATE,"--json-output"]).splitlines()
    msg = json.loads(next(line for line in reversed(frames) if line.startswith("{")))
    joint = next(j for j in msg["joint"] if j["name"]=="camera_pitch")
    return math.degrees(float(joint["axis1"].get("position",0)))

def panel(env):
    import tkinter as tk
    from tkinter import ttk
    from concurrent.futures import ThreadPoolExecutor
    root = tk.Tk();root.title("Rocket FPV  |  Camera Pitch")
    frame=ttk.Frame(root,padding=18);frame.grid(sticky="nsew")
    root.columnconfigure(0,weight=1);frame.columnconfigure(0,weight=1)
    val=tk.DoubleVar(value=35);label=tk.StringVar(value="Target  +35°");state=tk.StringVar(value="Reading camera pitch...")
    ttk.Label(frame,textvariable=label,font=("Microsoft YaHei UI",15)).grid(row=0,column=0,sticky="w")
    pool=ThreadPoolExecutor(max_workers=1);last=[None];sent=[None];pending=[None]
    def adjust(*_):
        last[0]=round(val.get());label.set(f"Target  {last[0]:+d}°")
    slider=ttk.Scale(frame,from_=LOW,to=HIGH,variable=val,command=adjust,length=295)
    slider.grid(row=1,column=0,sticky="ew",pady=10)
    buttons=ttk.Frame(frame);buttons.grid(row=2,column=0,sticky="ew")
    def preset(a):val.set(a);adjust()
    for title,a in [("Down 0°",0),("Angled 35°",35),("Forward 90°",90)]:
        ttk.Button(buttons,text=title,command=lambda a=a:preset(a)).pack(side="left",padx=2)
    ttk.Label(frame,textvariable=state).grid(row=3,column=0,sticky="w",pady=(10,0))
    def work(target):
        if target is not None:set_pitch(target,env)
        return read_pitch(env)
    def tick():
        f=pending[0]
        if f and f.done():
            try:state.set(f"Measured pitch  {f.result():+.1f}°")
            except Exception:state.set("No pitch feedback. Check that Gazebo is running.")
            pending[0]=None
        if pending[0] is None:
            target=last[0] if last[0]!=sent[0] else None
            sent[0]=last[0];pending[0]=pool.submit(work,target)
        root.after(180,tick)
    root.after(100,tick);root.mainloop();pool.shutdown(wait=False,cancel_futures=True)

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("degrees",nargs="?",type=float);parser.add_argument("--get",action="store_true")
    parser.add_argument("--partition",help="Gazebo Transport partition")
    args=parser.parse_args();env=session_environment(args.partition)
    if args.degrees is not None:print(f"target {set_pitch(args.degrees,env):+.2f} deg")
    elif args.get:print(f"{read_pitch(env):+.3f} deg")
    else:panel(env)
