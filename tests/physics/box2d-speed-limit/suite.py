import concurrent.futures
import csv
import itertools
import json
import math
import os
from pathlib import Path
import re
import struct
import subprocess
import sys

probe = Path(sys.argv[2]).resolve()
build = Path(sys.argv[1])
switches = [str(probe / n) for n in ("wrap.o", "inspect.o")] + [
    "-Wl,--wrap=b2CreateWorld,--wrap=b2World_Step"
]
caps = ("400", "1000", "2000", "4000", "1000000")
launcher = dict(creationflags=subprocess.CREATE_NO_WINDOW)
targets = ("flop_core_tests", "flop_app_tests", "flop_content_tests", "flop_physics_benchmark")

def link(target):
    commands = subprocess.check_output(["ninja", "-t", "commands", target], cwd=build, text=True)
    command = [line for line in commands.splitlines() if f"-o tests\\{target}.exe " in line][-1]
    match = re.search(r"([A-Za-z]:[^ ]*?c\+\+\.exe) (.*?) &&", command)
    compiler, args = match.groups()
    args = args.split()
    args[args.index("-o") + 1] = str(probe / f"{target}.exe")
    subprocess.run([compiler, *switches, *args], cwd=build, check=True, **launcher)

def rows(data):
    index = 0
    while index < len(data):
        count, dt = struct.unpack_from("<if", data, index)
        index += 8
        samples = list(struct.iter_unpack("<10fi", data[index:index+count*44]))
        index += count * 44
        yield dt, samples
    assert index == len(data)

def compare(base, other):
    dx = dv = dr = dw = 0
    for left, right in itertools.zip_longest(rows(base), rows(other)):
        if left is None or right is None or left[0] != right[0] or len(left[1]) != len(right[1]):
            return None, None, None, None, False
        for a,b in zip(left[1],right[1]):
            dx = max(dx, math.hypot(a[0]-b[0],a[1]-b[1]))
            dv = max(dv, math.hypot(a[2]-b[2],a[3]-b[3]))
            dr = max(dr, abs(math.atan2(a[6]*b[5]-a[5]*b[6],a[5]*b[5]+a[6]*b[6])))
            dw = max(dw, abs(a[4]-b[4]))
    return dx,dv,dr,dw,True

def measure(item):
    number, case = item
    executable, *args = case["command"]
    target = probe / Path(executable).name
    workdir = next(p["value"] for p in case["properties"] if p["name"] == "WORKING_DIRECTORY")
    trace = probe / f"case-{number}.bin"
    base = b""
    result = []
    for cap in caps:
        env = {**os.environ,"FLOP_PROBE_TRACE":str(trace),"FLOP_PROBE_CAP":cap}
        proc = subprocess.run([str(target), *args], cwd=workdir, env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, **launcher)
        data = trace.read_bytes() if trace.exists() else b""
        trace.unlink(missing_ok=True)
        if cap == "400":
            base = data
        samples = [s for _, frame in rows(data) for s in frame]
        error = compare(base,data)
        result.append([case["name"],Path(executable).stem,cap,proc.returncode,len(samples),
                       sum(s[10] for s in samples),max((math.hypot(*s[7:9]) for s in samples),default=0),
                       max((math.hypot(*s[2:4]) for s in samples),default=0),
                       *error, base==data])
        if proc.returncode:
            (probe / f"failure-{number}-{cap}.txt").write_bytes(proc.stdout)
    return result

if __name__ == "__main__":
    for target in targets:
        link(target)
    tests = json.loads(subprocess.check_output(["ctest","--show-only=json-v1"],cwd=build))
    tests = tests["tests"]
    if len(tests)!=550:
        raise ValueError(len(tests))
    with (probe / "no-op.csv").open("w",newline="",encoding="utf-8") as output:
        writer=csv.writer(output)
        writer.writerow(("test","suite","cap","exit","samples","capped","pre","post",
                         "dx","dv","angle","spin","same_layout","trace_equal"))
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            for i, result in enumerate(pool.map(measure,enumerate(tests)),1):
                writer.writerows(result)
                if i%50==0:
                    output.flush()
                    print(i,flush=True)
