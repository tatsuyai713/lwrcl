#!/usr/bin/env python3
"""Measure one-way local delivery. Use a fresh, isolated graph for each trial."""
import argparse
import csv
import ctypes
import math
import os
from pathlib import Path
import random
import re
import statistics
import subprocess
import tempfile
import time

BIN = Path(os.getenv("BIN_DIR", Path(__file__).parent / "bin")).resolve()
MODES = {
    "cyclone": "cyclonedds_normal", "native": "native_normal",
    "fast": "fastdds_normal",
    "zenoh": "zenoh_normal", "autosar": "autosar_normal", "ros-c": "ros2", "ros-f": "ros2", "ros-z": "ros2",
}
FIXED = {"fixed-c": "cyclonedds_fixed", "native-fixed": "native_fixed",
         "native-loan": "native_fixed_loan"}
RMW = {"ros-c": "rmw_cyclonedds_cpp", "ros-f": "rmw_fastrtps_cpp", "ros-z": "rmw_zenoh_cpp"}
WORKLOAD = {"string": (1000, 64), "image": (30, 640 * 480)}
MISS_PHASES = ("missed_busy", "missed_wake", "missed_prepare")


def environment(mode):
    env = os.environ.copy()
    env.pop("LWRCL_NATIVE_CONFIG", None)
    if mode in ("cyclone", "fixed-c", "ros-c"):
        env["CYCLONEDDS_URI"] = "<CycloneDDS><Domain><General><AllowMulticast>default</AllowMulticast></General></Domain></CycloneDDS>"
    if mode in ("zenoh", "ros-z"):
        env.pop("ZENOH_CONFIG_OVERRIDE", None)
        env.pop("ZENOH_ROUTER", None)
        env["ZENOH_SESSION_CONFIG_URI"] = str(Path(__file__).with_name("zenoh-client.json5").resolve())
    if mode in RMW:
        env["RMW_IMPLEMENTATION"] = RMW[mode]
        return env
    if mode.startswith("native"):
        env["LD_LIBRARY_PATH"] = env.get("NATIVE_LD", "/opt/native-libs/lib")
        return env
    if mode == "autosar":
        env["ARA_COM_EVENT_BINDING"] = "iceoryx"
        env["LD_LIBRARY_PATH"] = env.get("AUTOSAR_LD", "/opt/autosar-ap-libs/lib") + (
            ":/opt/autosar-ap/lib:/opt/cyclonedds/lib:/opt/iceoryx/lib:/opt/vsomeip/lib")
        return env
    backend = (MODES | FIXED)[mode].split("_")[0]
    prefix = "/opt/" + {"cyclonedds": "cyclonedds", "fastdds": "fast-dds", "zenoh": "zenoh"}[backend]
    paths = [env.get(backend.upper() + "_LD"), prefix + "-libs/lib", prefix + "/lib",
             "/opt/iceoryx/lib", env.get("LD_LIBRARY_PATH")]
    env["LD_LIBRARY_PATH"] = ":".join(p for p in paths if p)
    return env


def usage(pid):
    proc = Path("/proc") / str(pid)
    status = (proc / "status").read_text()
    rss, size = [int(re.search(rf"^{key}:\s+(\d+)", status, re.M)[1])
                 for key in ("VmRSS", "VmSize")]
    pss = int(re.search(r"^Pss:\s+(\d+)", (proc / "smaps_rollup").read_text(), re.M)[1])
    return rss, size, pss


# POSIX process CPU clocks include all threads and avoid /proc's 10 ms
# accounting granularity for short, low-load runs.
# Keep the report and aggregation helpers importable on non-Linux hosts.
getclock = getattr(ctypes.CDLL(None), "clock_getcpuclockid", None)
if getclock is not None:
    getclock.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
    getclock.restype = ctypes.c_int


def cpu(processes):
    if getclock is None:
        raise RuntimeError("CPU profiling requires clock_getcpuclockid on Linux")
    total = 0
    for p in processes:
        clock = ctypes.c_int()
        error = getclock(p.pid, ctypes.byref(clock))
        if error:
            raise OSError(error, os.strerror(error))
        total += time.clock_gettime_ns(clock.value)
    return total / 1e9


def mapped_libraries(processes):
    libs = set()
    for p in processes:
        for line in Path(f"/proc/{p.pid}/maps").read_text().splitlines():
            fields = line.split(maxsplit=5)
            if len(fields) == 6 and fields[5].startswith("/") and ".so" in Path(fields[5]).name:
                libs.add(str(Path(fields[5]).resolve(strict=True)))
    return libs


def sleep_until(ns):
    time.sleep(max(0, ns - time.monotonic_ns()) / 1e9)


def stop(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def summarize(events, warmup, count, start, hz, expected, *, fixed=False):
    def due(seq):
        return start + seq * 10**9 // hz

    sent, received, published, skipped = {}, {}, {}, {}
    allowed = {"tx", expected, *MISS_PHASES}
    if fixed:
        allowed.add("publish")
    duplicates = 0
    for seq, ns, path in events:
        if not 0 <= seq < count:
            raise ValueError("Out-of-range sequence")
        if path not in allowed:
            raise ValueError(f"Expected {expected}, got {path}")
        if seq < warmup:
            continue
        if path in MISS_PHASES:
            if seq in skipped or ns < due(seq + 1):
                raise ValueError("Invalid missed slot")
            skipped[seq] = path
        elif path in ("tx", "publish"):
            times = sent if path == "tx" else published
            if seq in times or not due(seq) <= ns < due(seq + 1):
                raise ValueError("Duplicate or out-of-slot transmission")
            times[seq] = ns
        elif seq in received:
            duplicates += 1
        else:
            received[seq] = ns
    if not received or not received.keys() <= sent.keys():
        raise ValueError("Missing data or unexpected receive sequence")
    if sent.keys() & skipped.keys():
        raise ValueError("Slot both sent and missed")
    if published and (published.keys() != sent.keys() or
                      any(t < sent[i] or t > received.get(i, t) for i, t in published.items())):
        raise ValueError("Invalid publish timestamps")
    latencies = sorted((ns - sent[i]) / 1000 for i, ns in received.items())
    if latencies[0] < 0:
        raise ValueError("Negative latency")
    scheduled = count - warmup
    duration = scheduled / hz
    late = sum(ns >= due(i + 1) for i, ns in received.items())
    # Earlier binaries omitted skip events and fixed-image publish timestamps.
    # Keep those trials usable without treating preparation as publication.
    delays = sorted((t - due(i)) / 1000 for i, t in (published if fixed else sent).items())
    row = dict(scheduled=scheduled, sent=len(sent), received=len(received),
               missed=scheduled - len(sent), lost=len(sent) - len(received),
               duplicates=duplicates, late=late, delivered_hz=round(len(received) / duration, 3))
    for percentile in (50, 90, 99):
        row[f"p{percentile}_us"] = latencies[math.ceil(len(latencies) * percentile / 100) - 1]
    row["min_us"] = latencies[0]
    for phase in MISS_PHASES:
        row[phase] = sum(reason == phase for reason in skipped.values())
    row["missed_unknown"] = row["missed"] - len(skipped)
    row["p99_tx_delay_us"] = delays[math.ceil(len(delays) * 0.99) - 1] if delays else None
    return row


def trial(mode, topology, payload, cpus, smoke, tmp, maps, *, native_rx=None):
    hz, _ = WORKLOAD[payload]
    warmup = hz if not smoke else max(3, hz // 5)
    count = warmup + (4 * hz if not smoke else hz // 2)
    roles = ["both"] if topology == "local" else ["rx", "tx"]
    path = "middleware"
    if mode.startswith("native"):
        path = "local" if topology == "local" else ("uds" if payload == "string" else "shm")
    env = environment(mode)
    env["LWRCL_IPC_DIR"] = str(tmp / "ipc")
    topic = "/bench_" + os.urandom(6).hex()
    cmd = (["taskset", "-c", cpus] if cpus else []) + [str(BIN / ("delivery_" + (MODES | FIXED)[mode]))]
    if mode == "autosar":
        # Static manifest names. The endpoint reports an offer, not an exact reader count.
        topic = "/chatter" if payload == "string" else "/camera/image"
    processes = []
    daemon = []
    if mode in ("zenoh", "ros-z"):
        binary = os.environ.get("ZENOH_ROUTER_BIN", "/opt/ros/jazzy/lib/rmw_zenoh_cpp/rmw_zenohd")
        daemon.append(subprocess.Popen([binary]))
    elif mode == "autosar":
        binary = os.environ.get("ROUDI_BIN", "/opt/iceoryx/bin/iox-roudi")
        daemon.append(subprocess.Popen([binary], env=env))
    try:
        if daemon:
            time.sleep(1)
            if daemon[0].poll() is not None:
                raise RuntimeError("Auxiliary daemon failed to start")
        for role in roles:
            args = [role, payload, topic, str(count), str(hz), str(tmp / role)]
            command, endpoint_env = cmd, env
            if role == "rx" and native_rx is not None:
                rx_bin, rx_lib = native_rx
                command = [*cmd[:-1], str(rx_bin / Path(cmd[-1]).name)]
                endpoint_env = dict(env, LD_LIBRARY_PATH=str(rx_lib))
            processes.append(subprocess.Popen(command + args, env=endpoint_env,
                                              stdin=subprocess.PIPE, text=True))
            deadline = time.monotonic() + 20
            while not (tmp / (role + ".ready")).exists():
                if any(p.poll() is not None for p in processes + daemon) or time.monotonic() > deadline:
                    raise RuntimeError(f"Discovery failed: {mode} {topology} {payload}")
                time.sleep(0.01)
        start = time.monotonic_ns() + 100_000_000
        for proc in processes:
            print(start, file=proc.stdin, flush=True)
        begin = start + warmup * 10**9 // hz
        end = start + count * 10**9 // hz
        sleep_until(begin)
        first, t0 = cpu(processes), time.monotonic()
        daemon_start = cpu(daemon)
        daemon_samples = []
        snapshots = []
        for n in (1, 2, 3):
            sleep_until(begin + (end - begin) * n // 4)
            if daemon:
                daemon_samples.append(usage(daemon[0].pid))
            snapshots.append([sum(x) for x in zip(*(usage(p.pid) for p in processes))])
        sleep_until(end)
        load = 100 * (cpu(processes) - first) / (time.monotonic() - t0)
        if daemon:
            if daemon[0].poll() is not None:
                raise RuntimeError(f"Daemon exited during {mode} trial")
            daemon_load = 100 * (cpu(daemon) - daemon_start) / (time.monotonic() - t0)
        libraries = mapped_libraries(processes)
        if mode.startswith("native"):
            for lib in libraries:
                if re.match(r"lib(ddsc|fastdds|fastrtps|ndds|zenoh|vsomeip|lwrcl\.)", Path(lib).name):
                    raise RuntimeError(f"Native loaded a middleware library: {lib}")
        sleep_until(end + 250_000_000)  # bounded drain, including lost final messages
        for proc in processes:
            print("stop", file=proc.stdin, flush=True)
        for proc in processes:
            if proc.wait(10):
                raise RuntimeError(f"Failed: {mode} {topology} {payload}")
        events = []
        for role in roles:
            with (tmp / role).open() as f:
                events.extend((int(seq), int(ns), kind) for seq, ns, kind in csv.reader(f))
        metrics = summarize(events, warmup, count, start, hz, path, fixed=mode in FIXED)
        with maps.open("a") as manifest:
            for lib in sorted(libraries):
                print(mode, lib, sep="\t", file=manifest)
        rss, size, pss = map(statistics.median, zip(*snapshots))
        row = dict(path=path, **metrics, cpu_pct=round(load, 3),
                   rss_kib=rss, vmsize_kib=size, pss_kib=pss)
        if daemon:
            rr, rv, rp = map(statistics.median, zip(*daemon_samples))
            row.update(daemon_cpu_pct=round(daemon_load, 3), daemon_rss_kib=rr,
                       daemon_vmsize_kib=rv, daemon_pss_kib=rp)
        return row
    finally:
        for proc in processes + daemon:
            stop(proc)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=5)
    parser.add_argument("--output", default="delivery.csv")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--modes", choices=MODES, nargs="+", default=list(MODES)[:3])
    selection.add_argument("--fixed-ipc", action="store_true", help="time from allocation through callback")
    subset = parser.add_mutually_exclusive_group()
    subset.add_argument("--ipc-only", action="store_true", help="measure String and Image across two processes")
    subset.add_argument("--local-string", action="store_true", help="only the 1 kHz in-process String workload")
    parser.add_argument("--smoke", action="store_true", help="short functional run, no timing thresholds")
    parser.add_argument("--native-only", action="store_true", help="exclude DDS from fixed-image smoke tests")
    args = parser.parse_args()
    if args.native_only and not (args.fixed_ipc and args.smoke):
        parser.error("--native-only requires --fixed-ipc --smoke")
    if args.runs < 1:
        parser.error("--runs must be positive")
    jobs = [(mode, topology, payload) for mode in args.modes
            for topology in ("local", "ipc") for payload in WORKLOAD]
    if args.ipc_only:
        if args.fixed_ipc:
            parser.error("--ipc-only and --fixed-ipc are mutually exclusive")
        jobs = [job for job in jobs if job[1] == "ipc"]
    if args.local_string:
        if args.fixed_ipc:
            parser.error("--local-string and --fixed-ipc are mutually exclusive")
        jobs = [(mode, "local", "string") for mode in args.modes]
    if args.fixed_ipc:
        jobs = [(mode, "ipc", "image") for mode in FIXED
                if not args.native_only or mode.startswith("native")]
    rng = random.Random(42)
    cpus = os.getenv("BENCH_CPUS", "0-15")
    maps = Path(args.output + ".maps")
    if maps.exists():
        parser.error(f"{maps} already exists")
    with open(args.output, "x", newline="") as f:
        writer = None
        for run in range(1, 1 + (1 if args.smoke else args.runs)):
            rng.shuffle(jobs)
            for mode, topology, payload in jobs:
                print(run, mode, topology, payload, flush=True)
                with tempfile.TemporaryDirectory(prefix="lat-", dir="/tmp") as tmp:
                    metrics = trial(mode, topology, payload, cpus, args.smoke, Path(tmp), maps)
                row = dict(run=run, mode=mode, topology=topology, payload=payload, **metrics)
                if writer is None:
                    fields = list(row)
                    if set(args.modes) & {"zenoh", "ros-z", "autosar"}:
                        fields += [k for k in ("daemon_cpu_pct", "daemon_rss_kib",
                                   "daemon_vmsize_kib", "daemon_pss_kib") if k not in row]
                    writer = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
                    writer.writeheader()
                writer.writerow(row)
                f.flush()
                if metrics["duplicates"]:
                    raise RuntimeError("Duplicate delivery")


if __name__ == "__main__":
    main()
