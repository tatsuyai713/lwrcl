#!/usr/bin/env python3
"""Boot the installed x86_64 LWRCL samples in an isolated QNX 8 QEMU guest."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import time

HERE = Path(__file__).resolve().parent
PREFIX = {"fastdds": "fast-dds", "cyclonedds": "cyclonedds",
          "adaptive-autosar": "autosar-ap", "vsomeip": "vsomeip"}
GROUPS = {
    "discovery": ["domain_participant_counter", "example_class_pub"],
    "tf": ["static_transform_publisher", "tf2_echo", "tf2_monitor"],
    "pubsub": ["example_class_sub", "example_class_pub"],
    "service": ["example_service_server", "example_service_client"],
    "executor": ["example_class_pubsub_executor", "example_timer", "example_spin",
                 "example_waitset", "example_sim_time", "example_sim_clock_pub"],
    "messages": ["sample_data_subscriber", "sample_data_publisher",
                 "sensor_bundle_subscriber", "sensor_bundle_publisher"],
    "advanced": ["adaptive_image_pipeline", "diagnostic_aggregator", "video_stream_pipeline",
                 "state_machine_controller"],
    "fastdds": ["example_qos_presets", "example_namespace", "example_timer_control",
                "ROSTypeImagePubSub", "CustomROSTypeDataPublisherExecutable"],
    "image": ["example_zero_copy_sub", "example_zero_copy_pub"],
}
CHECKS = {
    "discovery": ["Participant discovered:", "Number of participants:"],
    "tf": ["Translation: [1.000, 0.000, 0.000]", "Gathering data"],
    "pubsub": ["Publishing: 'Hello, world!", "I heard: 'Hello, world!"],
    "service": ["Received request.", "Success to call service."],
    "executor": ["I heard:", "Publishing Image data:", "Interval =",
                 "Received Image data via WaitSet", "tick: now", "Publishing /clock"],
    "messages": ["received frame=sensor_link", "received frame=base_link"],
    "advanced": ["State machine system started", "Diagnostic system started", "Pipeline started",
                 "Starting adaptive publishing loop"],
    "fastdds": ["Timer Control Demo started", "Fully qualified name:", "QoS Presets Demo started",
                "Starting ROSTypeImagePubSub", "Starting ROSTypeDataPublisher"],
    "image": ["Received image:"],
}


def dependencies(root, backend, apps):
    sdk = Path(os.environ["QNX_TARGET"]) / "x86_64"
    dirs = [sdk / d for d in ("lib", "usr/lib", "lib/dll", "bin", "sbin", "usr/bin", "usr/sbin")]
    dirs += [root / d / "lib" for d in ("iceoryx", "vsomeip", "cyclonedds",
             "autosar-ap/x86_64", "fast-dds/x86_64/usr", PREFIX[backend] + "-libs")]
    paths = {p.name: p.resolve() for d in dirs for p in d.glob("*") if p.is_file()}
    paths.update({p.name: p.resolve() for p in apps})
    pending = [p.name for p in apps] + (
        "dumper devb-ram cam-disk.so io-blk.so fs-qnx6.so mkqnx6fs mount pipe "
        "qcrypto-openssl-3.so random slogger2 io-sock devc-ser8250 ksh ifconfig toybox"
    ).split()
    if backend == "vsomeip":
        pending.extend(["libvsomeip3-cfg.so.3", "libvsomeip3-sd.so.3"])
    if backend == "fastdds":
        pending.append("sysctl")
    seen = set()
    while pending:
        name = pending.pop()
        if name in seen:
            continue
        seen.add(name)
        if name not in paths:
            raise FileNotFoundError(name)
        binary = paths[name]
        info = subprocess.check_output(["readelf", "-d", binary], text=True)
        pending.extend(re.findall(r"Shared library: \[(.*?)\]", info))
        yield name, binary


def build_image(work, root, backend, apps, group):
    image = (HERE / "qemu/base.ifs").read_text()
    script = (HERE / "qemu/init.sh").read_text()
    existing = set(image.splitlines()) | {"ksh"}
    for name, binary in dependencies(root, backend, apps):
        if name not in existing:
            image += f"{name}={binary}\n"
    if backend == "vsomeip":
        # QNX io-sock uses TCP for the local routing connection.
        host = {"tf": "static_transform_publisher", "pubsub": "my_publisher", "service": "camera_info_server",
                "executor": "my_publisher", "messages": "sample_data_publisher",
                "advanced": "robot_controller"}[group]
        config = {
            "unicast": "127.0.0.1",
            "service-discovery": {"enable": "true", "multicast": "224.244.224.245",
                                  "port": "30490", "protocol": "udp"},
            "routing": {
                "host": {"name": host, "unicast": "127.0.0.1", "port": "31000"},
                "guests": {"unicast": "127.0.0.1", "ports": [{"first": "32000", "last": "33000"}]},
            },
        }
        (work / "vs.json").write_text(json.dumps(config))
        image += "/etc/vsomeip.json=./vs.json\n"
        script += "export VSOMEIP_CONFIGURATION=/etc/vsomeip.json\n"
    if backend == "fastdds" and group == "image":
        # A 640x480 RGB sample spans multiple best-effort UDP datagrams.
        script += "sysctl -w kern.ipc.maxsockbuf=8388608 net.inet.udp.recvspace=4194304\n"
        image += f"/etc/fastdds.xml={HERE / 'qemu/fastdds.xml'}\n"
        script += "export FASTDDS_DEFAULT_PROFILES_FILE=/etc/fastdds.xml\n"
    for app in apps:
        args = {"static_transform_publisher": " --x 1 --frame-id map --child-frame-id base",
                "tf2_echo": " map base 2"}.get(app.name, "")
        if app.name == "ROSCustomTypeImagePubSub":
            params = {"ROSCustomTypeImagePubSub": {"ros__parameters": {
                "subscribe_topic_name": "TESTTopic1", "publish_topic_name": "TESTTopic2"}}}
            (work / "relay.yaml").write_text(json.dumps(params))
            image += "/etc/relay.yaml=./relay.yaml\n"
            args = " --ros-args --params-file /etc/relay.yaml"
        if app.name == "example_sim_time":
            args = " --ros-args -p use_sim_time:=true"
        script += f"{app.name}{args} &\n"
        if app.name == "static_transform_publisher":
            script += "sleep 1\n"
    script += "sleep 7\nls /var\necho LWRCL_COMPLETE\n"
    (work / "run.sh").write_text(script)
    (work / "image.build").write_text(image)
    subprocess.run(["mkifs", "image.build", "test.ifs"], cwd=work, check=True)


def run(work, group, backend):
    log = work / (group + ".log")
    cmd = ["qemu-system-x86_64", "-enable-kvm", "-cpu", "host", "-smp", "2",
           "-m", "1536", "-kernel", "test.ifs", "-nographic", "-no-reboot",
           "-nic", "none", "-monitor", "none"]
    with log.open("wb") as out, subprocess.Popen(cmd, cwd=work, stdout=out,
                                                stderr=subprocess.STDOUT) as guest:
        try:
            deadline = time.monotonic() + 35
            while time.monotonic() < deadline and guest.poll() is None:
                if b"LWRCL_COMPLETE" in log.read_bytes():
                    break
                time.sleep(0.25)
        finally:
            guest.terminate()
    output = log.read_text(errors="replace")
    output = output.partition("QNX_RUNNING")[2]
    required = ["QNX localhost", "LWRCL_COMPLETE", *CHECKS[group]]
    if backend != "fastdds" and group == "executor":
        required.extend(["Received data:", "Received Image data:"])
    missing = [s for s in required if s not in output]
    failed = re.findall(r"^.*(?:\.core|not found|Unable to load|terminate called|\[ERROR\]).*$",
                        output, re.MULTILINE)
    print(group, "FAIL" if missing or failed else "PASS", log, flush=True)
    for item in missing:
        print("Missing", item)
    for item in failed[:5]:
        print(item)
    return not (missing or failed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("backend", choices=PREFIX)
    parser.add_argument("--group", choices=GROUPS)
    args = parser.parse_args()
    root = Path(os.environ.get("QNX_ROOT", "/opt/qnx")).resolve()
    install = Path(os.environ.get("QNX_APPS_INSTALL", HERE.parent / "apps/install"))
    apps = {p.name: p for p in (install / "bin").rglob("*") if p.is_file()}
    tools = root / (PREFIX[args.backend] + "-libs") / "bin"
    apps.update({p.name: p for p in tools.glob("*") if p.is_file()})
    if args.backend == "fastdds":
        counter = HERE.parent / "libraries/build_qnx-fastdds/src/domain_participant_counter/domain_participant_counter"
        if counter.is_file():
            apps[counter.name] = counter
    work = HERE.parent / "build-qnx/check" / args.backend
    if args.group:
        work = work / args.group
    work.mkdir(parents=True, exist_ok=True)
    passed = True
    for group, names in GROUPS.items():
        if args.group and args.group != group:
            continue
        if group in ("fastdds", "discovery") and args.backend != "fastdds":
            if args.group:
                parser.error("This group requires Fast DDS")
            continue
        if group == "executor" and args.backend != "fastdds":
            names = names + ["ROSCustomTypeImagePubSub"]
        if group == "image" and args.backend == "vsomeip" and not args.group:
            continue
        missing = set(names) - apps.keys()
        if missing:
            parser.error(f"Missing binaries in {install}/bin or {tools}: {sorted(missing)}")
        build_image(work, root, args.backend, [apps[n] for n in names], group)
        passed &= run(work, group, args.backend)
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
