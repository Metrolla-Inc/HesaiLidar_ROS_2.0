"""Past bugs of this image, each pinned so it cannot come back in contract mode.

1. The driver ignored its rendered configuration: the legacy entrypoint renders
   config/<LIDAR_MODEL>.yaml into the install space, the node reads the compiled-in source path
   (/hesai_ws/src/config/config.yaml), and start.py passes no config_path. So LIDAR_MODEL,
   SENSOR_IP, HOST_IP, SENSOR_PORT, FRAME_ID and POINT_CLOUD_TOPIC never reached the node.
2. An unknown or empty LIDAR_MODEL silently became PandarXT-16.
3. The per-model configurations name calibration files under /hesai_ws/src/driver/..., a path
   that does not exist in the image (the SDK is at /hesai_ws/src/src/driver/...), so the SDK ran
   without its firetime correction and only logged "Open firetime file failed".
5. Recording playback (RECORDING_FILE, v2.0.10-metrolla.4) must not change legacy mode: the
   RECORDING_* variables reach a legacy container exactly as any variable the v1.0.5 entrypoint
   does not know (passed through to the node's environment, nothing else).
6. The SDK's pcap reader fails quietly: a file it cannot open or read gives a running node with
   no cloud ("open pcap file error" / "Not a valid .pcap file" in its log), and a last record cut
   short makes it stop for ever without ending or looping. The driver is never started on such a
   file: the contract refuses first.
7. A real AT128P (2.3.3 certification, 9 Dec 2026) sends its fault messages (99 bytes, 0xCD 0xDC,
   about 200 a second) to the data port; at each start the SDK warned "Packet with invaild
   delimiter" for every one that came before the first data packet (6 and 8 in two runs).
8. The driver printed a line for every cloud ("frame:N points:P packet:K ..."): 10 lines a second
   in docker logs for a 10 Hz sensor (the same AT128P run: 6,000 lines in 10 minutes).
"""

from __future__ import annotations

import random
import string
from pathlib import Path

import pytest

import hesai_env as h
from harness import read_case, run

REPO = Path(__file__).resolve().parents[2]
LEGACY = REPO / "tests" / "legacy"


def config_the_node_reads(argv: list[str]) -> str:
    """The rule of node/hesai_ros_driver_node.cc: the config_path ROS parameter, else
    PROJECT_PATH + /config/config.yaml (PROJECT_PATH = /hesai_ws/src in the image)."""
    for i, arg in enumerate(argv):
        if arg == "-p" and argv[i + 1].startswith("config_path:="):
            return argv[i + 1][len("config_path:="):]
        if arg.startswith("config_path:="):  # a launch argument; start.py declares none
            pytest.fail("start.py has no config_path argument; this would be ignored")
    return h.PACKAGE_SOURCE + "/config/config.yaml"


def test_bug1_legacy_mechanism_is_as_documented():
    env, argv = read_case(LEGACY / "cases" / "partner1-dev-jt128.env")
    record = run(REPO / "entrypoint.sh", env, argv)
    assert config_the_node_reads(record["exec"]["argv"]) == "/hesai_ws/src/config/config.yaml"
    assert "/hesai_ws/src/config/config.yaml" in record["files"]
    assert "JT128" not in record["node_reads_config_yaml"]


def test_bug1_contract_node_reads_the_rendered_file(monkeypatch, tmp_path, needs_sdk):
    calls = []
    monkeypatch.setattr(h.os, "execve", lambda path, argv, envp: calls.append(argv))
    env = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "JT128", "SENSOR_IP": "192.168.1.201",
           "FRAME_ID": "jt128_frame", "HESAI_RUN_DIR": str(tmp_path / "run"), "ROS_HOME": str(tmp_path)}
    h.main(["run"], env)
    (argv,), = [calls]
    read = Path(config_the_node_reads(argv))
    assert read == tmp_path / "run" / "config.yaml"
    text = read.read_text()
    assert "config/JT128.yaml" in text and 'ros_frame_id: "jt128_frame"' in text


def test_bug1_contract_through_the_entrypoint_dispatch():
    """METROLLA_DRIVER_CONTRACT=1 makes /entrypoint.sh exec the contract entrypoint with the same
    arguments, before the legacy code runs (no legacy render, no legacy output)."""
    env = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32", "SENSOR_IP": "192.168.1.201",
           "OVERWRITE_CONFIG": "true"}
    record = run(REPO / "entrypoint.sh", env, ["ros2", "launch", "hesai_ros_driver", "start.py"])
    assert record["exit"] == 0 and record["stdout"] == "" and record["stderr"] == ""
    assert record["exec"]["argv"] == ["contract-entrypoint.sh", "ros2", "launch", "hesai_ros_driver",
                                      "start.py"]
    assert record["live_config_yaml"] == (REPO / "config" / "config.yaml").read_text()


@pytest.mark.parametrize("value", ["2", "true", "yes"])
def test_any_non_zero_switch_value_goes_to_the_contract_which_refuses_unknown_versions(value):
    record = run(REPO / "entrypoint.sh", {"METROLLA_DRIVER_CONTRACT": value}, [])
    assert record["exec"]["argv"] == ["contract-entrypoint.sh"]
    with pytest.raises(h.Refused) as exc:
        h.parse({"METROLLA_DRIVER_CONTRACT": value, "LIDAR_MODEL": "xt32", "SENSOR_IP": "192.168.1.201"})
    assert exc.value.problems[0].startswith("METROLLA_DRIVER_CONTRACT=")


def test_bug2_no_unknown_name_ever_becomes_pandarxt16():
    rng = random.Random(20261121)
    names = ["", "xt-32", "XT32M", "PandarXT", "Pandar XT-32", "pandarxt-16 ", "hesai", "hesai-",
             "PandarXT-16.yaml", "../PandarXT-16"]
    names += ["".join(rng.choice(string.ascii_letters + string.digits + "-_") for _ in range(rng.randint(1, 12)))
              for _ in range(300)]
    accepted = 0
    for name in names:
        try:
            s = h.parse({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": name, "SENSOR_IP": "192.168.1.201"})
        except h.Refused:
            continue
        accepted += 1
        # Accepted only when the name is that model (or its alias), never as a fallback.
        key = h.normalise_model(name)
        assert h.MODEL_ALIASES.get(key, key) == s.model.key
    assert accepted < len(names)


def test_bug3_every_rendered_calibration_file_exists(needs_sdk):
    for model in h.MODELS.values():
        s = h.parse({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": model.config, "SENSOR_IP": "192.168.1.201"})
        text, files = h.render(s)
        assert h.CONFIG_SDK_PREFIX not in text
        assert all(f.startswith(h.SDK_DIR + "/correction/") for f in files)
        assert not h.missing_files(files), model.config


def test_bug3_a_missing_firetime_file_fails_loudly(monkeypatch, tmp_path, capsys):
    """The SDK only logs a missing firetime file and runs on; the contract refuses to start."""
    sdk = tmp_path / "sdk"
    angle = sdk / "correction" / "angle_correction"
    angle.mkdir(parents=True)
    (angle / "PandarXT_Angle Correction File.csv").write_text("x")
    monkeypatch.setattr(h, "SDK_DIR", str(sdk))
    assert h.main(["check"], {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32",
                              "SENSOR_IP": "192.168.1.201"}) == 1
    err = capsys.readouterr().err
    assert "PandarXT-32_Firetime Correction File.csv" in err and "is not in this image" in err


def test_bug4_sigterm_stops_the_node_cleanly():
    """Found by the first CI smoke of C9 (PR 8): `docker stop` had to SIGKILL the contract-mode
    node (exit 137). The vendor node bound only SIGINT to the handler that ends its main loop;
    rclcpp's own SIGTERM handler never sets that flag, and as PID 1 in a container SIGTERM's
    default action is ignored, so the node kept running. SIGTERM is now bound to the same
    handler, before rclcpp::init (which chains to it)."""
    src = (Path(__file__).resolve().parents[2] / "node" / "hesai_ros_driver_node.cc").read_text()
    term = src.index("signal(SIGTERM, sigHandler);")
    assert src.index("signal(SIGINT, sigHandler);") < term < src.index("rclcpp::init(argc, argv);")


def test_bug5_recording_variables_in_legacy_mode_are_passed_through_like_any_unknown_variable():
    env, argv = read_case(LEGACY / "cases" / "partner1-dev-xt32.env")
    with_vars = dict(env, RECORDING_FILE="/var/lib/metrolla/recordings/xt32.pcap",
                     RECORDING_FORMAT="pcapng", RECORDING_LOOP="0",
                     RECORDING_METADATA="/var/lib/metrolla/recordings/xt32.csv",
                     SOME_UNKNOWN_VARIABLE="1")
    for script in (LEGACY / "entrypoint-v1.0.5.sh", REPO / "entrypoint.sh"):
        plain, extra = run(script, env, argv), run(script, with_vars, argv)
        added = {k: v for k, v in extra["exec"]["env"].items() if k not in plain["exec"]["env"]}
        assert added == {k: with_vars[k] for k in ("RECORDING_FILE", "RECORDING_FORMAT", "RECORDING_LOOP",
                                                   "RECORDING_METADATA", "SOME_UNKNOWN_VARIABLE")}
        extra["exec"]["env"] = {k: v for k, v in extra["exec"]["env"].items() if k not in added}
        assert extra == plain, script.name
        assert extra["exec"]["argv"] == ["ros2", "launch", "hesai_ros_driver", "start.py"]


@pytest.mark.parametrize("name,how", [
    ("missing.pcap", None),
    ("unreadable.pcap", "chmod"),
    ("xt32.pcapng", "pcapng"),
    ("xt32-ns.pcap", "pcap-ns"),
    ("xt32-cut.pcap", "cut"),
    ("dir.pcap", "dir"),
])
def test_bug6_the_driver_never_starts_on_a_file_it_cannot_read(name, how, monkeypatch, tmp_path, capsys,
                                                                needs_sdk):
    import os

    import xt32_pcap
    rec = tmp_path / "recordings"
    rec.mkdir()
    if how == "chmod":
        if os.getuid() == 0:
            pytest.skip("root reads any file")
        xt32_pcap.write_pcap(rec / name, 30)
        (rec / name).chmod(0)
    elif how == "dir":
        (rec / name).mkdir()
    elif how in ("pcapng", "pcap-ns"):
        xt32_pcap.write_pcap(rec / name, 30, fmt=how)
    elif how == "cut":
        xt32_pcap.write_pcap(rec / name, 30, cut=True)
    monkeypatch.setattr(h, "RECORDINGS_FS_ROOT", str(rec) + "/")
    calls = []
    monkeypatch.setattr(h.os, "execve", lambda path, argv, envp: calls.append(argv))
    env = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32", "RECORDING_FILE": h.RECORDINGS_DIR + name,
           "RECORDING_FORMAT": "pcap", "HESAI_RUN_DIR": str(tmp_path / "run"), "ROS_HOME": str(tmp_path)}
    assert h.main(["run"], env) == 1
    assert calls == []
    (line,) = capsys.readouterr().err.splitlines()
    assert line.startswith(f"hesai-driver: refusing to start: RECORDING_FILE='{h.RECORDINGS_DIR}{name}'")


def test_bug7_at128_fault_messages_before_the_decoder_are_not_warned(sdk_vendor_steps, sdk_patched_steps):
    """The vendor's UdpParser with the image's patch: fault messages laid out as the real AT128P's
    (FaultMessageVersion4_3, CRC-32 at bytes 63-66) are skipped and counted; a packet without any
    delimiter still warns; the first data packet still chooses the AT128 decoder."""
    assert sdk_vendor_steps["after-faults"]["warnings"] == "6"  # the bug, on the unpatched SDK
    assert sdk_patched_steps["after-faults"] == {"warnings": "0", "skipped": "6", "decoder": "none"}
    assert sdk_patched_steps["after-garbage"]["warnings"] == "2"
    assert sdk_patched_steps["after-data"]["decoder"] == "AT128"


def test_bug8_one_log_line_a_minute_not_one_per_cloud(frame_summary_lines):
    assert frame_summary_lines["first"].startswith("hesai-driver: first cloud: ")
    assert frame_summary_lines["printed-in-first-minute"] == "0"  # 599 clouds, no line
    assert frame_summary_lines["minute-1"].startswith("hesai-driver: last 60 s: 601 clouds ")
    driver = (REPO / "src" / "manager" / "source_driver_ros2.hpp").read_text()
    assert 'printf("frame:%d' not in driver
