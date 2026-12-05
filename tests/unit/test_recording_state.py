"""Unit tier: the node's playback-state writer (src/manager/recording_state.hpp, C++, no ROS),
compiled with the host's C++ compiler and driven by tests/unit/cpp/recording_state_test.cc."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
HEADER = REPO / "src" / "manager" / "recording_state.hpp"
NODE = (REPO / "node" / "hesai_ros_driver_node.cc").read_text()
DRIVER = (REPO / "src" / "manager" / "source_driver_ros2.hpp").read_text()


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.fail("no C++ compiler (g++) on this runner: the state writer cannot be tested")
    out = tmp_path_factory.mktemp("cpp") / "recording_state_test"
    subprocess.run([compiler, "-std=c++14", "-Wall", "-Wextra", "-Werror", "-I", str(REPO / "src"),
                    str(REPO / "tests/unit/cpp/recording_state_test.cc"), "-o", str(out)], check=True)
    return out


def test_state_file_sequence(binary, tmp_path):
    state = tmp_path / "east.json"
    lines = subprocess.run([str(binary), str(state)], check=True, capture_output=True,
                           text=True).stdout.splitlines()
    steps = {line.split(" ", 1)[0]: line.split(" ", 1)[1] for line in lines}
    assert steps["no-loop-yet"] == "0 none"  # nothing written before a loop (the contract wrote the first)
    assert json.loads(steps["after-loop-1"]) == {"state": "playing", "loops_done": 1,
                                                 "started_at": "2026-12-04T23:10:05Z"}
    assert json.loads(steps["rate-limited"])["loops_done"] == 1  # at most once a second
    assert json.loads(steps["after-a-second"])["loops_done"] == 2
    assert json.loads(steps["ended"]) == {"state": "ended", "loops_done": 3,
                                          "started_at": "2026-12-04T23:10:05Z",
                                          "ended_at": "2026-12-04T23:11:05Z"}
    assert steps["still-ended"] == steps["ended"]
    assert steps["rfc3339"] == "1970-01-01T00:00:00Z"
    paced, after_rewind = map(int, steps["paced-ms"].split())
    assert 450 <= paced < 900, paced  # 6 clouds 0.1 s apart: held to the recorded spacing
    assert after_rewind < 100, after_rewind  # a rewind or a jump re-anchors, no wait
    assert sorted(p.name for p in tmp_path.iterdir()) == ["east.json"]  # no temporary left
    assert oct(state.stat().st_mode & 0o777) == "0o644"


def test_unwritable_directory_is_reported_once_and_does_not_stop(binary, tmp_path):
    if os.getuid() == 0:
        pytest.skip("root writes anywhere")
    directory = tmp_path / "ro"
    directory.mkdir()
    directory.chmod(0o555)
    run = subprocess.run([str(binary), str(directory / "east.json")], capture_output=True, text=True)
    assert run.returncode == 0
    assert run.stderr.count("cannot write the recording state file") == 1


def test_the_writer_is_atomic_in_the_same_directory():
    text = HEADER.read_text()
    assert 'const std::string tmp = dir + "/." + base' in text
    assert "fsync(fileno(out))" in text and "std::rename(tmp.c_str(), path_.c_str())" in text


def test_the_node_uses_it_only_for_a_recording():
    assert 'declare_parameter<bool>("metrolla_recording", false)' in NODE
    assert 'declare_parameter<std::string>("recording_state_file", "")' in NODE
    assert 'std::cerr << "recording ended (played once)" << std::endl;' in NODE
    # The vendor loop (end with the pcap) is still there for anything else.
    assert "while (!demo_ptr->IsPlayEnded() && sig_recv == false)" in NODE
    assert NODE.index("if (metrolla_recording) {") < NODE.index("while (!demo_ptr->IsPlayEnded()")
    assert "if (from_pcap) metrolla::RecordingState::Get().OnFrame(frame.frame_start_timestamp);" in DRIVER
