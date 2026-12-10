"""Shared setup: point hesai_env.py's in-image paths at this checkout, so the unit and regression
tiers render from the repo's config/ and check calibration files in the SDK submodule."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "docker"))
sys.path.insert(0, str(REPO / "tests" / "legacy"))

import hesai_env  # noqa: E402

SDK = REPO / "src" / "driver" / "HesaiLidar_SDK_2.0"


def sdk_checked_out() -> bool:
    return (SDK / "correction").is_dir()


@pytest.fixture(autouse=True)
def repo_paths(monkeypatch):
    monkeypatch.setattr(hesai_env, "MODEL_CONFIG_DIR", str(REPO / "config"))
    monkeypatch.setattr(hesai_env, "SDK_DIR", str(SDK))
    yield


@pytest.fixture
def needs_sdk():
    if not sdk_checked_out():
        pytest.fail("the SDK submodule is not checked out (git submodule update --init): the "
                    "calibration-file checks cannot run, which is an ABORT, not a pass")


sys.path.insert(0, str(REPO / "docker" / "smoke"))
import xt32_pcap  # noqa: E402


@pytest.fixture(scope="session")
def recordings_dir(tmp_path_factory) -> Path:
    """The synthetic recordings of docker/smoke/xt32_pcap.py (built here, never kept in git)."""
    directory = tmp_path_factory.mktemp("recordings")
    xt32_pcap.write_fixtures(directory)
    return directory


@pytest.fixture
def recordings(monkeypatch, recordings_dir) -> Path:
    """Point hesai_env's /var/lib/metrolla/recordings/ at the synthetic recordings."""
    monkeypatch.setattr(hesai_env, "RECORDINGS_FS_ROOT", str(recordings_dir) + "/")
    return recordings_dir


# ---- the log changes of v2.0.10-metrolla.7 (tests/unit/test_quiet_logs.py, regression bug 7/8) ----

FAULT_PATCH = REPO / "patches" / "sdk" / "0001-skip-fault-messages-before-the-decoder.patch"


def cxx() -> str:
    found = shutil.which("g++") or shutil.which("c++")
    if found is None:
        pytest.fail("no C++ compiler (g++) on this runner: the log changes cannot be tested")
    return found


@pytest.fixture(scope="session")
def frame_summary_lines(tmp_path_factory) -> dict[str, str]:
    """tests/unit/cpp/frame_summary_test.cc: "step: line" per step."""
    out = tmp_path_factory.mktemp("summary") / "frame_summary_test"
    subprocess.run([cxx(), "-std=c++14", "-Wall", "-Wextra", "-Werror", "-I", str(REPO / "src"),
                    str(REPO / "tests/unit/cpp/frame_summary_test.cc"), "-o", str(out)], check=True)
    text = subprocess.run([str(out)], check=True, capture_output=True, text=True).stdout
    return {line.split(": ", 1)[0]: line.split(": ", 1)[1] for line in text.splitlines()}


def _sdk_fault_steps(tmp: Path, patched: bool) -> dict[str, dict[str, str]]:
    """The vendor's UdpParser, copied out of the submodule (patched as the Dockerfile patches its
    copy, or not), compiled with tests/unit/cpp/sdk_fault_message_test.cc and run."""
    if not (SDK / "libhesai" / "UdpParser" / "udp_parser.cc").is_file():
        pytest.fail("the SDK submodule is not checked out (git submodule update --init): the vendor "
                    "parser cannot be tested, which is an ABORT, not a pass")
    root = tmp / ("patched" if patched else "vendor")
    shutil.copytree(SDK / "libhesai", root / "libhesai")
    if patched:
        env = dict(os.environ, GIT_CEILING_DIRECTORIES=str(tmp))
        subprocess.run(["git", "apply", str(FAULT_PATCH)], cwd=root, check=True, env=env)
    lib = root / "libhesai"
    includes = [lib, lib / "UdpProtocol", lib / "UdpParser/include", lib / "UdpParser/src", lib / "UdpParser",
                lib / "Common/include", lib / "Logger/include", REPO / "src"]
    out = root / "sdk_fault_message_test"
    subprocess.run([cxx(), "-std=c++14", "-w", *[f"-I{p}" for p in includes],
                    str(REPO / "tests/unit/cpp/sdk_fault_message_test.cc"), str(lib / "Logger/src/logger.cc"),
                    str(lib / "Common/src/plat_utils.cc"), str(lib / "Common/src/auto_tick_count.cc"),
                    "-o", str(out), "-lpthread"], check=True)
    text = subprocess.run([str(out)], check=True, capture_output=True, text=True).stdout
    steps = {}
    for line in text.splitlines():
        name, *pairs = line.split()
        steps[name] = dict(pair.split("=", 1) for pair in pairs)
    return steps


@pytest.fixture(scope="session")
def sdk_vendor_steps(tmp_path_factory):
    return _sdk_fault_steps(tmp_path_factory.mktemp("sdk"), patched=False)


@pytest.fixture(scope="session")
def sdk_patched_steps(tmp_path_factory):
    return _sdk_fault_steps(tmp_path_factory.mktemp("sdk"), patched=True)
