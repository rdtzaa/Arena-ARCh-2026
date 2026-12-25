#!/usr/bin/env python3
"""One headless run of the launch file, isolated from other simulations on this machine."""
import json
import os
import signal
import subprocess
import time
import uuid

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORKSPACE = os.path.dirname(os.path.dirname(PKG))


def isolated_env(index):
    return dict(os.environ, ROS_DOMAIN_ID=str(20 + (os.getpid() + index) % 80), ROS_LOCALHOST_ONLY="1",
                GZ_PARTITION="task4_%d_%d" % (os.getpid(), index), GZ_IP="127.0.0.1")


def stop(process, key):
    """End the launch and everything it started, and nothing else."""
    try:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(15)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        pass
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            if key.encode() in open("/proc/%s/environ" % pid, "rb").read().split(b"\0"):
                os.kill(int(pid), signal.SIGKILL)
        except OSError:
            pass


def run(folder, name, index, timeout=900, during=None, **launch_args):
    """Start the launch file, wait for the referee's verdict and return it (None if there is none).

    during(env) may start another process that acts on the simulation.
    """
    os.makedirs(folder, exist_ok=True)
    result, log = os.path.join(folder, name + ".json"), os.path.join(folder, name + ".log")
    if os.path.exists(result):
        os.remove(result)
    token = uuid.uuid4().hex
    env = dict(isolated_env(index), TASK4_RUN=token)
    args = dict(gui="false", rviz="false", exit_when_done="true", result_file=result, **launch_args)
    command = "source '%s/install/setup.bash' && exec ros2 launch arch_task4_autonomy task4.launch.py %s" % (
        WORKSPACE, " ".join("%s:='%s'" % kv for kv in args.items()))
    with open(log, "w") as out:
        p = subprocess.Popen(["bash", "-c", command], stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             start_new_session=True, env=env)
        try:
            if during:
                during(env)
            end = time.monotonic() + timeout
            while p.poll() is None and time.monotonic() < end and not os.path.exists(result):
                time.sleep(0.5)
            time.sleep(1)
        finally:
            stop(p, "TASK4_RUN=" + token)
    try:
        return json.load(open(result))
    except (OSError, ValueError):
        return None


if __name__ == "__main__":
    # development: run.py FOLDER NAME layout:=start_bcz ...
    import re
    import sys
    folder, name = sys.argv[1:3]
    helper = os.environ.get("ALONGSIDE")        # another program for the same simulation, gets FOLDER/NAME
    during = (lambda env: subprocess.Popen(["python3", helper, os.path.join(folder, name) + ".grid.npz"], env=env)) if helper else None
    r = run(folder, name, int(os.environ.get("INDEX", 0)), timeout=float(os.environ.get("TIMEOUT", 400)), during=during,
            **dict(a.split(":=") for a in sys.argv[3:]))
    print("== %s%s" % (name, "" if r else ": no verdict"))
    for line in open(os.path.join(folder, name + ".log")):
        if re.search(r"mission_node|FAIL|  ok  |  info |VERDICT|\[ERROR\]|\[WARN", line) and "SIGINT" not in line:
            print(re.sub(r"^\[([\w.]+)-\d+\]", r"\1", line.rstrip())[:210])
