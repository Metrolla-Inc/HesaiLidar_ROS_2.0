#!/usr/bin/env python3
"""Environment contract of the Metrolla Hesai driver image (opt-in: METROLLA_DRIVER_CONTRACT=1).

Reads the container's environment, refuses to start on any value it does not understand, renders
the driver's YAML configuration from the image's per-model file (config/<model>.yaml) and
(subcommand ``run``) execs ``hesai_ros_driver_node`` with ``config_path`` pointing at the rendered
file, so the file this script writes is the file the node reads, and signals reach the node.

Why ``config_path``: the node reads ``<PROJECT_PATH>/config/config.yaml`` unless the ROS parameter
``config_path`` is set (node/hesai_ros_driver_node.cc). PROJECT_PATH is the package *source*
directory, compiled in by CMakeLists.txt (``-DPROJECT_PATH="${PROJECT_SOURCE_DIR}"``), which is
``/hesai_ws/src`` in this image. The legacy entrypoint writes its rendered file to the install
space instead, so the legacy node never reads it (AGENTS.md, "Legacy mode").

Standard library only: it runs in the image before the driver and in the unit and regression tests
outside the image, where there is no ROS.

Subcommands:
  run            validate, write the configuration, exec the driver (the default)
  check [--json] validate and print what ``run`` would write and exec; nothing is started
  selfcheck      for the image build: every model renders, every calibration file a rendered
                 configuration names exists, the driver binary exists

Exit codes: 0 ok; 1 refused (a value this image does not understand, nowhere to write, a missing
calibration file, or an unknown command).
"""

from __future__ import annotations

import difflib
import ipaddress
import json
import os
import re
import stat
import struct
import sys
import tempfile
import time
from collections import Counter
from dataclasses import dataclass, field
from typing import Mapping

PROG = "hesai-driver"
EXIT_OK = 0
EXIT_REFUSED = 1
EXIT_USAGE = 1

# Paths inside the image (Dockerfile: WORKDIR /hesai_ws, COPY . src/, colcon build).
WORKSPACE = "/hesai_ws"
PACKAGE_SOURCE = WORKSPACE + "/src"  # PROJECT_PATH compiled into the node
DRIVER_NODE = WORKSPACE + "/install/hesai_ros_driver/lib/hesai_ros_driver/hesai_ros_driver_node"
MODEL_CONFIG_DIR = WORKSPACE + "/install/hesai_ros_driver/share/hesai_ros_driver/config"
# The vendor SDK is a submodule at src/driver/HesaiLidar_SDK_2.0 of this repo, so after
# "COPY . src/" it is at /hesai_ws/src/src/driver/HesaiLidar_SDK_2.0. The per-model configs name
# /hesai_ws/src/driver/HesaiLidar_SDK_2.0/..., which does not exist in the image; this contract
# rewrites that prefix to the real one and checks the files exist.
SDK_DIR = PACKAGE_SOURCE + "/src/driver/HesaiLidar_SDK_2.0"
CONFIG_SDK_PREFIX = "/hesai_ws/src/driver/HesaiLidar_SDK_2.0/"
NODE_NAME = "hesai_ros_driver_node"
DEFAULT_RUN_DIR = "/tmp/hesai"
DEFAULT_ROS_HOME = "/tmp/ros"

DEFAULT_DATA_PORT = 2368  # vendor default udp_port
DEFAULT_DEVICE_PORT = 9347  # vendor default ptc_port (PTC: TCP on the sensor)
MIN_PORT = 1024
MAX_PORT = 65535
DEFAULT_FRAME_ID = "hesai_lidar"  # the per-model configs' ros_frame_id
# Relative on purpose: without SENSOR_ID it resolves to /lidar_points, the per-model configs'
# value; with SENSOR_ID it follows the node's namespace, so two sensors never share a topic.
DEFAULT_TOPIC = "lidar_points"

TRUE_WORDS = ("1", "true", "yes", "on")
FALSE_WORDS = ("0", "false", "no", "off")
# use_timestamp_type (src/manager/source_drive_common.hpp): 0 the point cloud's own (sensor)
# time, 1 the host's receive time. The vendor default and every per-model config use 0.
TIME_MODES = {"host": 1, "sensor": 0, "gps": 0, "ptp": 0, "ntp": 0}
DEFAULT_TIME_MODE = "sensor"

CONTRACT_SWITCH = "METROLLA_DRIVER_CONTRACT"
CONTRACT_VERSIONS = ("1",)

# Recording playback (RECORDING_FILE). The product mounts recordings read-only at this directory.
RECORDINGS_DIR = "/var/lib/metrolla/recordings/"
# Where RECORDINGS_DIR is on this machine's file system: the same path in the image; the tests point
# it at a fixture directory.
RECORDINGS_FS_ROOT = RECORDINGS_DIR
RECORDING_FORMATS = ("pcap",)
MAX_RECORDING_PATH = 255
# RECORDING_STATE_FILE: where the playback state is written. The product mounts a writable directory
# here (the root file system is read-only); the tests point STATE_FS_ROOT at a temporary one.
STATE_DIR = "/run/metrolla/recording-state/"
STATE_FS_ROOT = STATE_DIR
# The node is told the start time of the play through its environment (the first state file is
# written here, before the node starts, and the node keeps that start time).
STARTED_AT_ENV = "METROLLA_RECORDING_STARTED_AT"


# --------------------------------------------------------------------------------------------
# Models: the per-model configuration files of config/ (one sensor each, UDP source).
# --------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Model:
    key: str  # normalised name: lowercase letters and digits only
    config: str  # config/<config>.yaml
    label: str


_MODEL_FILES = ("AT128E2X", "AT128E3X", "ATX", "ET25", "FT120", "JT128", "OT128", "Pandar128E3X",
                "Pandar40P", "Pandar64", "Pandar90E3X", "PandarQT", "PandarXT-16", "PandarXT-32",
                "QT128C2X", "XT32M2X")


def normalise_model(value: str) -> str:
    """Lowercase, without an optional 'hesai-' prefix, '-' and '_' removed. Anything else (a space,
    a dot) is kept, so it cannot match a model and the name is refused."""
    key = value.lower()
    if key.startswith("hesai-") or key.startswith("hesai_"):
        key = key[len("hesai-"):]
    return key.replace("-", "").replace("_", "")


MODELS: dict[str, Model] = {normalise_model(n): Model(normalise_model(n), n, n) for n in _MODEL_FILES}
# Other names for the same file: metrolla-edge's sensor model names (hesai-xt32 ...) and the
# product names DOCKER_README.md maps ("AT128P" uses AT128E2X.yaml).
MODEL_ALIASES = {"xt32": "pandarxt32", "xt16": "pandarxt16", "at128p": "at128e2x"}
REFUSED_MODELS = {
    "at128": "is ambiguous: use at128e2x (AT128P, AT128E2X) or at128e3x",
    "jt16": "is a serial (RS-485) sensor in this image (config/JT16.yaml source_type 4); this "
            "contract drives UDP sensors by SENSOR_IP only. Run it without "
            f"{CONTRACT_SWITCH} (legacy mode)",
    "dualjt128": "is a two-sensor configuration; run one container per sensor",
    "dualat128e2xpandarxt32": "is a two-sensor configuration; run one container per sensor",
    "config": "is not a model; name the sensor model",
}


# Recording playback: models whose configuration names no angle-correction file. Live, the driver
# reads the sensor's own correction over PTC; a recording has no sensor to ask, and the SDK would
# decode nothing ("No available angle calibration files"), so the unit's file is required.
NEEDS_METADATA = {
    "jt128": "has no angle-correction file in this image (config/JT128.yaml names none; live, the "
             "driver reads the sensor's own over PTC, which a recording cannot)",
}


def model_list() -> str:
    names = [m.label.lower() for m in MODELS.values()]
    return ", ".join(names) + " (also: " + ", ".join(f"{a} = {MODELS[k].label.lower()}"
                                                     for a, k in MODEL_ALIASES.items()) + ")"


def lookup_model(raw: str) -> Model | str:
    key = normalise_model(raw)
    key = MODEL_ALIASES.get(key, key)
    if key in REFUSED_MODELS:
        return REFUSED_MODELS[key]
    if key in MODELS:
        return MODELS[key]
    return ("is not a Hesai model this image has a configuration for; accepted (any case, optional "
            f"'hesai-' prefix, '-' and '_' ignored): {model_list()}")


# --------------------------------------------------------------------------------------------
# Environment variables.
# --------------------------------------------------------------------------------------------

REQUIRED = ("LIDAR_MODEL", "SENSOR_IP")
OPTIONAL = ("SENSOR_ID", "DATA_PORT", "DEVICE_PORT", "HOST_IP", "FRAME_ID", "POINTCLOUD_TOPIC",
            "TIME_MODE", "PUBLISH_SCAN", "HESAI_RUN_DIR", "RECORDING_FILE", "RECORDING_FORMAT",
            "RECORDING_LOOP", "RECORDING_METADATA", "RECORDING_STATE_FILE")
COMPAT = ("DUAL_LIDAR",)  # only false: one container per sensor
KNOWN = REQUIRED + OPTIONAL + COMPAT
# The legacy entrypoint's variables. In contract mode they are refused with the contract's name,
# so a compose that switched the contract on but kept a legacy variable fails loudly.
LEGACY = {
    "SENSOR_PORT": "DATA_PORT", "UDP_PORT": "DATA_PORT", "DEVICE_IP": "SENSOR_IP",
    "POINT_CLOUD_TOPIC": "POINTCLOUD_TOPIC", "OVERWRITE_CONFIG": None, "CONFIG_PATH": None,
    "PACKET_TOPIC": None, "IMU_TOPIC": None, "PACKET_LOSS_TOPIC": None,
}
ALIASES = {"LIDAR_IP": "SENSOR_IP", "LIDAR_TYPE": "LIDAR_MODEL", "SENSOR_MODEL": "LIDAR_MODEL",
           "FRAME_TOPIC": "POINTCLOUD_TOPIC", "TIME_SERVICE": "TIME_MODE", "HOST_ADDRESS": "HOST_IP",
           "PTC_PORT": "DEVICE_PORT", "SENSOR_HOST_IP": "HOST_IP", "SENSOR_FRAME_ID": "FRAME_ID",
           "SENSOR_POINTS_TOPIC": "POINTCLOUD_TOPIC", "RECORDING_PATH": "RECORDING_FILE",
           "RECORDING_CORRECTION": "RECORDING_METADATA", "RECORDING_CALIBRATION": "RECORDING_METADATA",
           "RECORDING_STAMPS": "TIME_MODE"}
STRICT_PREFIXES = ("HESAI_", "LIDAR_", "SENSOR_", "DATA_", "DEVICE_", "HOST_", "TIME_", "FRAME_",
                   "POINTCLOUD_", "POINT_", "PUBLISH_", "PACKET_", "IMU_", "UDP_", "PTC_",
                   "CONFIG_", "OVERWRITE_", "DUAL_", "RECORDING_")

ACCEPTED = {
    "LIDAR_MODEL": "a Hesai model name such as pandarxt-32 (or xt32), jt128 or at128e2x (the full "
                   "list is in the message when the name is unknown)",
    "SENSOR_IP": "the sensor's own IPv4 address, for example 192.168.1.201",
    "SENSOR_ID": "a lowercase letter then up to 30 lowercase letters, digits or single '_'",
    "DATA_PORT": f"a UDP port {MIN_PORT}-{MAX_PORT} (default {DEFAULT_DATA_PORT})",
    "DEVICE_PORT": f"the sensor's PTC (TCP) port {MIN_PORT}-{MAX_PORT} (default {DEFAULT_DEVICE_PORT})",
    "HOST_IP": "the host's IPv4 address on the sensor network, optionally with /1-/32",
    "FRAME_ID": f"letters, digits and '_', not starting with a digit (default {DEFAULT_FRAME_ID})",
    "POINTCLOUD_TOPIC": f"a ROS topic name (default {DEFAULT_TOPIC})",
    "TIME_MODE": f"host, sensor, gps, ptp or ntp (default {DEFAULT_TIME_MODE})",
    "PUBLISH_SCAN": "0, false, no or off (the Hesai driver publishes no LaserScan)",
    "HESAI_RUN_DIR": f"an absolute directory path (default {DEFAULT_RUN_DIR})",
    "RECORDING_FILE": f"the absolute path of a classic pcap file under {RECORDINGS_DIR}",
    "RECORDING_FORMAT": "pcap (with RECORDING_FILE)",
    "RECORDING_LOOP": "1 (loop, the default) or 0 (play once), with RECORDING_FILE",
    "RECORDING_METADATA": f"the absolute path of the sensor's own angle-correction file under "
                          f"{RECORDINGS_DIR}, with RECORDING_FILE",
    "RECORDING_STATE_FILE": f"the absolute path of a .json file directly under {STATE_DIR}, with "
                            "RECORDING_FILE",
}

_PORT_RE = re.compile(r"[1-9][0-9]{0,4}")
_OCTET = r"(?:25[0-5]|2[0-4][0-9]|1[0-9][0-9]|[1-9]?[0-9])"
_IPV4_RE = re.compile(rf"{_OCTET}\.{_OCTET}\.{_OCTET}\.{_OCTET}")
_PREFIX_RE = re.compile(r"[1-9]|[12][0-9]|3[0-2]")
_SENSOR_ID_RE = re.compile(r"[a-z][a-z0-9_]{0,30}")  # metrolla-edge deployment schema, sensors[].id
_FRAME_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]{0,63}")
_TOPIC_RE = re.compile(r"/?[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*")
_RUN_DIR_RE = re.compile(r"/[A-Za-z0-9_./-]*")
_RECORDING_RE = re.compile(re.escape(RECORDINGS_DIR) + r"[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*")
_STATE_RE = re.compile(re.escape(STATE_DIR) + r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,122}\.json")


@dataclass
class Recording:
    """RECORDING_FILE and its companions: the driver reads this pcap file instead of a sensor."""
    file: str
    format: str
    loop: bool
    metadata: str | None  # RECORDING_METADATA: the unit's angle-correction file, else the image's
    state_file: str | None = None  # RECORDING_STATE_FILE: where the playback state is written
    facts: dict = field(default_factory=dict)  # what inspect_recording found
    metadata_facts: dict = field(default_factory=dict)


@dataclass
class Settings:
    model: Model
    sensor_ip: str | None  # None only with a recording: no sensor is contacted
    sensor_id: str | None
    data_port: int
    device_port: int
    host_ip: str | None  # as given, maybe with /prefix
    frame_id: str
    topic: str
    time_mode: str
    run_dir: str
    sources: dict[str, str] = field(default_factory=dict)
    recording: Recording | None = None

    @property
    def namespace(self) -> str:
        return "/" + self.sensor_id if self.sensor_id else "/"

    @property
    def node_fqn(self) -> str:
        return (self.namespace + "/" + NODE_NAME) if self.sensor_id else "/" + NODE_NAME

    @property
    def config_path(self) -> str:
        return self.run_dir.rstrip("/") + "/config.yaml"


class Refused(Exception):
    def __init__(self, problems: list[str]):
        super().__init__("\n".join(problems))
        self.problems = problems


class BrokenImage(Exception):
    """The image's own files do not have the shape this script expects (a build problem)."""


def shown(value: str) -> str:
    text = value if len(value) <= 64 else value[:61] + "..."
    if text.isprintable() and text.isascii():
        return "'" + text + "'"
    return ascii(text)


def _recording_path(name: str, value: str, problems: list[str], example: str) -> bool:
    """The path rules of RECORDING_FILE and RECORDING_METADATA (the file itself is checked later)."""
    if not _RECORDING_RE.fullmatch(value) or any(part in (".", "..") for part in value.split("/")):
        problems.append(f"{name}={shown(value)} is not a file path this image reads; accepted: a path "
                        f"under {RECORDINGS_DIR} of letters, digits, '_', '.', '-' and '/', without "
                        f"'.' or '..' components, for example {RECORDINGS_DIR}{example}")
        return False
    if len(value) > MAX_RECORDING_PATH:
        problems.append(f"{name} is {len(value)} characters long; accepted: a path of at most "
                        f"{MAX_RECORDING_PATH} characters")
        return False
    return True


def _ipv4(name: str, value: str, problems: list[str], what: str) -> ipaddress.IPv4Address | None:
    if not _IPV4_RE.fullmatch(value):
        problems.append(f"{name}={shown(value)} is not an IPv4 address; accepted: {what} in dotted "
                        "decimal without leading zeros, for example 192.168.1.201")
        return None
    address = ipaddress.IPv4Address(value)
    if address.is_unspecified or address.is_multicast or address.is_reserved or \
            address == ipaddress.IPv4Address("255.255.255.255"):
        problems.append(f"{name}={shown(value)} is not a unicast address; accepted: {what}, not "
                        "0.0.0.0, multicast (224-239.x.x.x), 240.x.x.x and above or broadcast")
        return None
    return address


def _port(name: str, value: str, problems: list[str], default_text: str) -> int | None:
    if not _PORT_RE.fullmatch(value) or not MIN_PORT <= int(value) <= MAX_PORT:
        problems.append(f"{name}={shown(value)} is not a usable port; accepted: a whole number "
                        f"{MIN_PORT}-{MAX_PORT} without leading zeros ({default_text})")
        return None
    return int(value)


def _bool(name: str, value: str, problems: list[str], default_text: str) -> bool | None:
    word = value.lower()
    if word in TRUE_WORDS:
        return True
    if word in FALSE_WORDS:
        return False
    problems.append(f"{name}={shown(value)} is not a boolean; accepted: {', '.join(TRUE_WORDS)} or "
                    f"{', '.join(FALSE_WORDS)}, in any case ({default_text})")
    return None


def parse(env: Mapping[str, str]) -> Settings:
    """Validate the environment. Raises Refused with one line per problem."""
    problems: list[str] = []
    sources: dict[str, str] = {}

    def get(name: str) -> str | None:
        value = env.get(name)
        sources[name] = "default" if value is None else "env"
        return value

    switch = env.get(CONTRACT_SWITCH)
    if switch not in CONTRACT_VERSIONS:
        problems.append(f"{CONTRACT_SWITCH}={shown(switch or '')} is not a contract version this "
                        f"image knows; accepted: {', '.join(CONTRACT_VERSIONS)} (or unset or 0 for "
                        "the legacy entrypoint)")

    for name in REQUIRED + OPTIONAL:  # an empty DUAL_LIDAR means false, as in the Seyond image
        if name in env and env[name] == "":
            problems.append(f"{name} is set but empty; accepted: {ACCEPTED[name]}"
                            + ("" if name in REQUIRED else ", or unset it for the default"))
    present = {k: v for k, v in env.items() if k in KNOWN and v != ""}

    # LIDAR_MODEL
    model = None
    if "LIDAR_MODEL" not in env:
        problems.append("LIDAR_MODEL is not set; accepted (any case, optional 'hesai-' prefix, '-' "
                        f"and '_' ignored): {model_list()}")
    elif "LIDAR_MODEL" in present:
        found = lookup_model(present["LIDAR_MODEL"])
        if isinstance(found, str):
            problems.append(f"LIDAR_MODEL={shown(present['LIDAR_MODEL'])} {found}")
        else:
            model = found
    get("LIDAR_MODEL")

    # With RECORDING_FILE the driver reads a pcap file and contacts no sensor: SENSOR_IP is optional.
    recording_mode = "RECORDING_FILE" in env

    # SENSOR_IP
    sensor = None
    if "SENSOR_IP" not in env and not recording_mode:
        problems.append("SENSOR_IP is not set; accepted: the sensor's own IPv4 address, for example "
                        "192.168.1.201 (the driver connects to it for calibration over PTC)")
    elif "SENSOR_IP" in present:
        sensor = _ipv4("SENSOR_IP", present["SENSOR_IP"], problems, "the sensor's own IPv4 address")
    get("SENSOR_IP")

    # SENSOR_ID
    sensor_id = None
    value = get("SENSOR_ID")
    if value:
        if not _SENSOR_ID_RE.fullmatch(value) or "__" in value:
            problems.append(f"SENSOR_ID={shown(value)} is not a sensor id; accepted: 1-31 characters, "
                            "a lowercase letter then lowercase letters, digits or single '_' (it "
                            "becomes the node's ROS namespace)")
        else:
            sensor_id = value

    # DATA_PORT / DEVICE_PORT
    data_port = DEFAULT_DATA_PORT
    value = get("DATA_PORT")
    if value:
        port = _port("DATA_PORT", value, problems, f"the UDP port the sensor sends to, default "
                     f"{DEFAULT_DATA_PORT}")
        data_port = port if port is not None else data_port
    device_port = DEFAULT_DEVICE_PORT
    value = get("DEVICE_PORT")
    if value:
        port = _port("DEVICE_PORT", value, problems, f"the sensor's PTC (TCP) port, default "
                     f"{DEFAULT_DEVICE_PORT}")
        device_port = port if port is not None else device_port

    # HOST_IP
    host_ip = None
    value = get("HOST_IP")
    if value:
        address, _, prefix = value.partition("/")
        if "/" in value and not _PREFIX_RE.fullmatch(prefix):
            problems.append(f"HOST_IP={shown(value)} has no usable prefix length; accepted: the "
                            "host's IPv4 address on the sensor network, optionally with /1-/32, for "
                            "example 192.168.1.100/24")
        else:
            host = _ipv4("HOST_IP", address, problems,
                         "the host's IPv4 address on the sensor network (optionally with /1-/32)")
            if host is not None:
                host_ip = value
                if sensor is not None and host == sensor:
                    problems.append(f"HOST_IP={shown(value)} is the sensor's own address; accepted: "
                                    "the host's address on the sensor network")
                    host_ip = None
                elif sensor is not None and prefix:
                    network = ipaddress.IPv4Interface(value).network
                    if sensor not in network:
                        problems.append(f"HOST_IP={shown(value)}: the sensor at {sensor} is not in "
                                        f"the host's subnet {network}; accepted: a host address in "
                                        "the sensor's subnet")
                        host_ip = None

    # FRAME_ID
    frame_id = DEFAULT_FRAME_ID
    value = get("FRAME_ID")
    if value:
        if not _FRAME_RE.fullmatch(value):
            problems.append(f"FRAME_ID={shown(value)} is not a frame id; accepted: 1-64 characters, "
                            "letters, digits and '_', not starting with a digit (default "
                            f"{DEFAULT_FRAME_ID})")
        else:
            frame_id = value

    # POINTCLOUD_TOPIC
    topic = DEFAULT_TOPIC
    value = get("POINTCLOUD_TOPIC")
    if value:
        if not _TOPIC_RE.fullmatch(value) or "__" in value or len(value) > 200:
            problems.append(f"POINTCLOUD_TOPIC={shown(value)} is not a ROS topic name; accepted: "
                            "'/'-separated tokens of letters, digits and single '_', each starting "
                            "with a letter, absolute (/x) or relative to the SENSOR_ID namespace "
                            f"(default {DEFAULT_TOPIC})")
        else:
            topic = value

    # TIME_MODE
    time_mode = DEFAULT_TIME_MODE
    value = get("TIME_MODE")
    if value:
        if value.lower() not in TIME_MODES:
            problems.append(f"TIME_MODE={shown(value)} is not a time mode; accepted, any case: host "
                            "(stamp with the host's receive time), sensor (the default), gps, ptp "
                            "or ntp (stamp with the sensor's own time; the sensor must be "
                            "synchronised that way, this image does not program it)")
        elif recording_mode and TIME_MODES[value.lower()] == 1:
            problems.append(f"TIME_MODE={shown(value)} cannot be used with RECORDING_FILE: the SDK "
                            "paces a recording by the packets' own time, and with host stamps "
                            "(use_timestamp_type 1) it would play the file as fast as it can; "
                            "accepted with a recording: unset, sensor, gps, ptp or ntp (clouds "
                            "carry the time recorded in the packets)")
        else:
            time_mode = value.lower()

    # PUBLISH_SCAN
    value = get("PUBLISH_SCAN")
    if value:
        flag = _bool("PUBLISH_SCAN", value, problems, "only a false value is accepted here")
        if flag:
            problems.append(f"PUBLISH_SCAN={shown(value)} is not supported by this image; accepted: "
                            "unset or false. The Hesai driver publishes PointCloud2 only")

    # HESAI_RUN_DIR
    run_dir = DEFAULT_RUN_DIR
    value = get("HESAI_RUN_DIR")
    if value:
        if not _RUN_DIR_RE.fullmatch(value) or "/../" in value + "/":
            problems.append(f"HESAI_RUN_DIR={shown(value)} is not an absolute directory path; "
                            "accepted: an absolute path of letters, digits, '_', '.', '-' and '/' "
                            f"(default {DEFAULT_RUN_DIR})")
        else:
            run_dir = value

    # DUAL_LIDAR
    value = env.get("DUAL_LIDAR")
    if value:
        flag = _bool("DUAL_LIDAR", value, problems, "only a false value is accepted here")
        if flag:
            problems.append(f"DUAL_LIDAR={shown(value)} is not supported with {CONTRACT_SWITCH}; "
                            "accepted: unset or false. Run one container per Hesai sensor")

    # RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP, RECORDING_METADATA: recording playback. Only
    # the names and paths are checked here; the files are inspected before the driver starts.
    recording = None
    rec_file = get("RECORDING_FILE")
    rec_format = get("RECORDING_FORMAT")
    rec_loop = get("RECORDING_LOOP")
    rec_meta = get("RECORDING_METADATA")
    path_ok = bool(rec_file) and _recording_path("RECORDING_FILE", rec_file, problems, "east.pcap")
    fmt = None
    if rec_format and not recording_mode:
        problems.append(f"RECORDING_FORMAT={shown(rec_format)} is set without RECORDING_FILE; "
                        "accepted: unset, or together with RECORDING_FILE")
    elif rec_format:
        word = rec_format.lower()
        if word == "pcapng":
            problems.append(f"RECORDING_FORMAT={shown(rec_format)} is not supported: the driver reads "
                            "classic pcap only; accepted: pcap. Convert on the host: editcap -F pcap "
                            "IN.pcapng OUT.pcap")
        elif word not in RECORDING_FORMATS:
            problems.append(f"RECORDING_FORMAT={shown(rec_format)} is not a recording format this "
                            "image reads; accepted: pcap (classic pcap; convert pcapng on the host "
                            "with editcap -F pcap)")
        else:
            fmt = word
    elif rec_file:
        problems.append("RECORDING_FORMAT is not set; accepted with RECORDING_FILE: pcap")
    loop = True
    if rec_loop and not recording_mode:
        problems.append(f"RECORDING_LOOP={shown(rec_loop)} is set without RECORDING_FILE; accepted: "
                        "unset, or together with RECORDING_FILE")
    elif rec_loop:
        if rec_loop not in ("0", "1"):
            problems.append(f"RECORDING_LOOP={shown(rec_loop)} is not 1 or 0; accepted: 1 (play the "
                            "file in a loop, the default) or 0 (play it once; the driver then stays "
                            "up and publishes nothing)")
        else:
            loop = rec_loop == "1"
    meta_ok = False
    if rec_meta and not recording_mode:
        problems.append(f"RECORDING_METADATA={shown(rec_meta)} is set without RECORDING_FILE; "
                        "accepted: unset, or together with RECORDING_FILE")
    elif rec_meta:
        meta_ok = _recording_path("RECORDING_METADATA", rec_meta, problems, "east.csv")
    if recording_mode and model is not None and model.key in NEEDS_METADATA and not rec_meta:
        problems.append(f"RECORDING_METADATA is not set; LIDAR_MODEL={shown(present['LIDAR_MODEL'])} "
                        f"{NEEDS_METADATA[model.key]}; accepted with RECORDING_FILE: the sensor's own "
                        f"angle-correction file under {RECORDINGS_DIR}")
    rec_state = get("RECORDING_STATE_FILE")
    if rec_state and not recording_mode:
        problems.append(f"RECORDING_STATE_FILE={shown(rec_state)} is set without RECORDING_FILE; "
                        "accepted: unset, or together with RECORDING_FILE")
    elif rec_state and not _STATE_RE.fullmatch(rec_state):
        problems.append(f"RECORDING_STATE_FILE={shown(rec_state)} is not a state file path this image "
                        f"writes; accepted: {STATE_DIR}<name>.json, the name of letters, digits, '_', "
                        f"'.' and '-' (no directories), for example {STATE_DIR}east.json")
        rec_state = None
    if path_ok and fmt:
        recording = Recording(file=rec_file, format=fmt, loop=loop,
                              metadata=rec_meta if meta_ok else None,
                              state_file=rec_state if recording_mode else None)

    # Unknown variables under this image's prefixes, and the legacy entrypoint's variables.
    for name in sorted(env):
        if name in KNOWN:
            continue
        if name in LEGACY:
            instead = LEGACY[name]
            what = (f"use {instead}" if instead else
                    "the contract renders the configuration itself; remove it")
            problems.append(f"{name} is a legacy variable of this image and is not read with "
                            f"{CONTRACT_SWITCH}=1; {what}")
            continue
        if not name.startswith(STRICT_PREFIXES):
            continue
        close = [ALIASES[name]] if name in ALIASES else difflib.get_close_matches(name, KNOWN, n=1,
                                                                                    cutoff=0.6)
        hint = f" (did you mean {close[0]}?)" if close else ""
        problems.append(f"{name} is not a variable this image knows{hint}; accepted: "
                        f"{', '.join(KNOWN)}")

    if problems:
        raise Refused(problems)
    assert model is not None and (sensor is not None or recording is not None)
    return Settings(model=model, sensor_ip=str(sensor) if sensor else None, sensor_id=sensor_id,
                    data_port=data_port, device_port=device_port, host_ip=host_ip,
                    frame_id=frame_id, topic=topic, time_mode=time_mode, run_dir=run_dir,
                    sources=sources, recording=recording)


# --------------------------------------------------------------------------------------------
# The recording, checked before the driver starts. The SDK's reader (libhesai/Source/src/
# pcap_source.cc, PcapSource) is its own, not libpcap: it maps the file, reads the 24-byte header
# in host byte order (little-endian on amd64 and arm64) and accepts only the magic 0xa1b2c3d4
# ("Not a valid .pcap file" otherwise, and the node then decodes nothing). It never looks at the
# header's link type: every record is read as an Ethernet frame (IPv4, IPv6, or one 802.1Q tag),
# with a 20-byte IPv4 and a 40-byte IPv6 header assumed, and every UDP datagram, whatever its port
# or source, goes to the decoder (PcapSource::distinationPort is never called). Records longer than
# kBufSize (3000) are skipped. A last record cut short makes next() return -1 for ever without
# reaching the end, so a loop never rewinds and a single play never ends. The pacing
# (pcap_play_synchronization, udp_parser.cc) uses the packets' own timestamps, never the records'.
# Everything it would misread is refused here, by name.
# --------------------------------------------------------------------------------------------

SCAN_BYTES = 64 * 1024 * 1024  # the content scan reads at most this much of the file
SDK_BUF = 3000  # kBufSize (libhesai/Common/include/inner_com.h): longer records are skipped
PCAP_HEADER = struct.Struct("<IHHiIII")  # magic, major, minor, thiszone, sigfigs, snaplen, linktype
PCAP_RECORD = struct.Struct("<IIII")  # ts_sec, ts_usec, incl_len, orig_len
MAGICS = {
    b"\xd4\xc3\xb2\xa1": "ok",  # 0xa1b2c3d4 little-endian: the only one PcapSource::Open accepts
    b"\x4d\x3c\xb2\xa1": "nanosecond",
    b"\xa1\xb2\xc3\xd4": "big-endian",
    b"\xa1\xb2\x3c\x4d": "big-endian",
    b"\x0a\x0d\x0d\x0a": "pcapng",
    b"\x34\xcd\xb2\xa1": "modified",
    b"\xa1\xb2\xcd\x34": "modified",
}
LINKTYPE_ETHERNET = 1
# Hesai point-cloud packets. The SDK picks its decoder from the first UDP packet it can
# (UdpParser::CreatGeneralParser): by length for the Pandar40 and Pandar64 packets, else by the
# protocol version after the 0xEE 0xFF delimiter.
P40_SIZES = (1262, 1266, 1256)  # PKT_SIZE_40P, +4, PKT_SIZE_AC
P64_SIZES = (1194, 1198, 1388, 1392)  # PKT_SIZE_64_B6, +4, PKT_SIZE_20_B7, +4
DECODERS = {"1.4": "Pandar128/OT128 (Udp1_4Parser)", "1.8": "JT16 (Udp1_8Parser)",
            "3.1": "PandarQT (Udp3_1Parser)", "3.2": "QT128 (Udp3_2Parser)",
            "4.1": "AT128 (Udp4_3Parser)", "4.3": "AT128 (Udp4_3Parser)", "4.7": "ATX (Udp4_7Parser)",
            "6.1": "PandarXT (Udp6_1Parser)", "7.2": "FT120 (Udp7_2Parser)",
            "Pandar40": "Pandar40 (UdpP40Parser)", "Pandar64": "Pandar64 (UdpP64Parser)"}
# What each model's packets are (the protocol, and for 6.1 the channel and block counts of the
# header). None: not checked (the SDK of this image names neither model; any packet it can decode
# is accepted).
MODEL_PROTOCOLS: dict[str, frozenset | None] = {
    "AT128E2X": frozenset({"4.1", "4.3"}), "AT128E3X": frozenset({"4.1", "4.3"}),
    "ATX": frozenset({"4.7"}), "ET25": None, "FT120": frozenset({"7.2"}), "JT128": None,
    "OT128": frozenset({"1.4"}), "Pandar128E3X": frozenset({"1.4"}), "Pandar90E3X": frozenset({"1.4"}),
    "Pandar40P": frozenset({"Pandar40"}), "Pandar64": frozenset({"Pandar64"}),
    "PandarQT": frozenset({"3.1"}), "QT128C2X": frozenset({"3.2"}),
    "PandarXT-16": frozenset({"6.1 (16 channels, 8 blocks)"}),
    "PandarXT-32": frozenset({"6.1 (32 channels, 8 blocks)"}),
    "XT32M2X": frozenset({"6.1 (32 channels, 6 blocks)"}),
}


def hesai_protocol(payload: bytes) -> str | None:
    """The Hesai protocol of a UDP payload as the SDK would classify it, or None."""
    if len(payload) in P40_SIZES:
        return "Pandar40"
    if len(payload) in P64_SIZES:
        return "Pandar64"
    if len(payload) < 8 or payload[:2] != b"\xee\xff":
        return None
    if payload[2:4] == b"\x06\x01":
        return f"6.1 ({payload[6]} channels, {payload[7]} blocks)"
    return f"{payload[2]}.{payload[3]}"


def decodable(protocol: str) -> bool:
    return protocol.split(" ")[0] in DECODERS


def _fs_path(path: str) -> str:
    return RECORDINGS_FS_ROOT.rstrip("/") + "/" + path[len(RECORDINGS_DIR):]


def _open_checked(name: str, path: str, what: str):
    """(problem or None, open binary handle, os.stat_result) for a file under RECORDINGS_DIR: it
    exists, is no link out of the directory, is a regular file and can be read."""
    fs_path = _fs_path(path)
    root = os.path.realpath(RECORDINGS_FS_ROOT)
    real = os.path.realpath(fs_path)
    if not os.path.lexists(fs_path):
        return (f"{name} does not exist; accepted: {what} mounted at {RECORDINGS_DIR} (for "
                "example a read-only bind mount of the host's recordings directory)"), None, None
    if not real.startswith(root.rstrip("/") + "/"):
        return f"{name} is a link out of {RECORDINGS_DIR}; accepted: a file inside it", None, None
    try:
        info = os.stat(real)
    except OSError as exc:
        return (f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a regular "
                "file readable by the driver's user"), None, None
    if not stat.S_ISREG(info.st_mode):
        return f"{name} is not a regular file; accepted: {what}", None, None
    try:
        handle = open(real, "rb")
    except OSError as exc:
        return (f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a regular "
                "file readable by the driver's user (for example mode 0644)"), None, None
    return None, handle, info


def _sdk_udp(frame: bytes):
    """Where PcapSource::next finds a UDP datagram in an Ethernet frame, as it reads it:
    (ok, ip_version, ip_offset, sdk_payload_offset, why_misread) or None for a frame it skips
    or passes on as something else. why_misread is set where the SDK's fixed offsets are wrong."""
    if len(frame) < 14:
        return None
    ether_type = struct.unpack_from("!H", frame, 12)[0]
    if ether_type == 0x0800 and len(frame) >= 34 and frame[23] == 17:
        ihl = (frame[14] & 0x0F) * 4
        return 4, 14, 42, None if ihl == 20 else f"IPv4 options (header {ihl} bytes)"
    if ether_type == 0x86DD and len(frame) >= 62 and frame[20] == 17:
        return 6, 14, 62, None
    if ether_type == 0x8100 and len(frame) >= 18:
        inner = struct.unpack_from("!H", frame, 16)[0]
        if inner == 0x0800 and len(frame) >= 38 and frame[27] == 17:
            ihl = (frame[18] & 0x0F) * 4
            return 4, 18, 46, None if ihl == 20 else f"IPv4 options (header {ihl} bytes)"
        if inner == 0x86DD and len(frame) >= 66 and frame[24] == 17:
            # The SDK reads the protocol of a tagged IPv6 packet at the IPv4 offset (byte 27).
            return 6, 18, 66, "IPv6 in a VLAN tag (the SDK reads its next header at the IPv4 offset)"
    return None


def walk_records(handle, size: int, start: int = PCAP_HEADER.size) -> tuple[int, int | None]:
    """Follow the record headers from start to the end of the file without reading the packets:
    (records, offset of a record cut short or None). Only the 16-byte headers are read."""
    count, offset = 0, start
    handle.seek(offset)
    while offset < size:
        head = handle.read(PCAP_RECORD.size)
        if len(head) < PCAP_RECORD.size:
            return count, offset
        incl = PCAP_RECORD.unpack(head)[2]
        if offset + PCAP_RECORD.size + incl > size:
            return count, offset
        offset += PCAP_RECORD.size + incl
        handle.seek(offset)
        count += 1
    return count, None


def inspect_recording(path: str, data_port: int, model: Model, limit: int = SCAN_BYTES
                      ) -> tuple[list[str], dict]:
    """Problems with the recording at path (one line each, naming RECORDING_FILE), and what the
    check found. Reads the header and the records up to `limit` bytes into the file, then follows
    the record headers alone to the end."""
    name = f"RECORDING_FILE={shown(path)}"
    problem, handle, info = _open_checked(name, path, "a pcap file")
    if problem:
        return [problem], {}
    with handle:
        header = handle.read(PCAP_HEADER.size)
        kind = MAGICS.get(header[:4], "unknown")
        if kind == "pcapng":
            return [f"{name} is a pcapng file; the driver reads classic pcap only. Convert on the "
                    "host: editcap -F pcap IN.pcapng OUT.pcap"], {}
        if kind == "unknown":
            return [f"{name} is not a pcap file (it starts {header[:4].hex(' ') or 'empty'}); "
                    "accepted: a classic little-endian microsecond pcap file (magic d4 c3 b2 a1)"], {}
        if len(header) < PCAP_HEADER.size:
            return [f"{name} is shorter than a pcap header ({len(header)} of {PCAP_HEADER.size} "
                    "bytes); accepted: a whole classic pcap file"], {}
        if kind != "ok":
            what = {"nanosecond": "a nanosecond-resolution pcap file",
                    "big-endian": "a big-endian pcap file",
                    "modified": "a modified (Kuznetzov) pcap file"}[kind]
            return [f"{name} is {what}; the driver accepts only little-endian microsecond pcap "
                    "(magic d4 c3 b2 a1) and decodes nothing from any other. Rewrite it on the "
                    "host: editcap -F pcap IN OUT"], {}
        linktype = PCAP_HEADER.unpack(header)[6]
        if linktype != LINKTYPE_ETHERNET:
            return [f"{name} has link type {linktype}; the driver reads every record as an Ethernet "
                    "frame and would misread it; accepted: link type 1 (Ethernet). Record on the "
                    "sensor's Ethernet interface (tcpdump -i <interface>, not -i any, which writes "
                    "Linux cooked capture)"], {}
        ports: Counter[int] = Counter()  # UDP destination ports
        protocols: Counter[str] = Counter()  # Hesai packets to DATA_PORT, by protocol
        elsewhere: Counter[int] = Counter()  # Hesai packets to other ports, by port
        misread: Counter[str] = Counter()
        packets = scanned = to_data = truncated = fragments = 0
        offset = PCAP_HEADER.size
        while scanned < limit:
            record = handle.read(PCAP_RECORD.size)
            if len(record) < PCAP_RECORD.size:
                break
            incl = PCAP_RECORD.unpack(record)[2]
            orig = PCAP_RECORD.unpack(record)[3]
            if incl > SDK_BUF or incl <= 14:  # the SDK skips the record
                if offset + PCAP_RECORD.size + incl > info.st_size:
                    break
                handle.seek(incl, os.SEEK_CUR)
                offset += PCAP_RECORD.size + incl
                scanned += PCAP_RECORD.size + incl
                packets += 1
                continue
            frame = handle.read(incl)
            if len(frame) < incl:
                break
            offset += PCAP_RECORD.size + incl
            scanned += PCAP_RECORD.size + incl
            packets += 1
            found = _sdk_udp(frame)
            if found is None:
                continue
            version, ip, sdk_payload, why = found
            if version == 4:
                ihl = (frame[ip] & 0x0F) * 4
                flags = struct.unpack_from("!H", frame, ip + 6)[0]
                if flags & 0x1FFF:
                    continue  # a later fragment: no UDP header
                udp = ip + ihl
                ip_len = struct.unpack_from("!H", frame, ip + 2)[0]
                fragmented = bool(flags & 0x2000)
            else:
                udp = ip + 40
                ip_len = 40 + struct.unpack_from("!H", frame, ip + 4)[0]
                fragmented = False
            if len(frame) < udp + 4:
                continue
            port = struct.unpack_from("!H", frame, udp + 2)[0]
            ports[port] += 1
            protocol = hesai_protocol(frame[sdk_payload:])
            if port != data_port:
                if protocol is not None and decodable(protocol):
                    elsewhere[port] += 1
                continue
            to_data += 1
            if incl < orig or len(frame) < ip + ip_len:
                truncated += 1
            if fragmented:
                fragments += 1
            if why:
                misread[why] += 1
            if protocol is not None:
                protocols[protocol] += 1
        # The rest of the file: record headers only, to find a last record cut short.
        records, cut = walk_records(handle, info.st_size, offset)
    whole = scanned + PCAP_HEADER.size >= info.st_size
    where = "" if whole else f" in its first {scanned // (1024 * 1024)} MiB"
    facts = {"linktype": "1 (Ethernet)", "timestamps": "microsecond", "bytes": info.st_size,
             "scanned_packets": packets, "scanned_whole_file": whole,
             "records": packets + records, "cut_short_at": cut,
             "udp_packets_to_data_port": to_data,
             "hesai_protocols": dict(protocols.most_common()),
             "udp_destination_ports": {str(p): n for p, n in ports.most_common(5)}}
    problems: list[str] = []
    if to_data == 0:
        common = ", ".join(f"{p} ({n} packets)" for p, n in ports.most_common(5))
        held = f"the UDP destination ports it holds: {common}" if ports else \
            "it holds no UDP packets the driver reads"
        return [f"{name} has no UDP packet to DATA_PORT {data_port}{where} ({packets} packets "
                f"read); {held}. Accepted: set DATA_PORT to the port the sensor sent its data to"], facts
    if elsewhere:
        common = ", ".join(f"{p} ({n} packets)" for p, n in elsewhere.most_common(5))
        problems.append(f"{name} also holds Hesai point-cloud packets to other UDP ports{where}: "
                        f"{common}. The driver reads every UDP packet of a file whatever its port, "
                        "so they would be decoded into this sensor's clouds; accepted: a recording "
                        f"of one sensor's data. Cut it on the host: tcpdump -r IN -w OUT 'udp dst "
                        f"port {data_port}'")
    if truncated:
        problems.append(f"{name}: {truncated} of {to_data} packets to DATA_PORT {data_port}{where} "
                        "were captured cut short (snap length below the packet size); the driver "
                        "would decode them short. Record with tcpdump -s 0")
    if fragments:
        problems.append(f"{name}: {fragments} packets to DATA_PORT {data_port}{where} are IP "
                        "fragments, which the driver does not reassemble; accepted: unfragmented "
                        "UDP (the sensor's own packets are never fragmented on a 1500-byte link)")
    for why, n in misread.most_common():
        problems.append(f"{name}: {n} packets to DATA_PORT {data_port}{where} use {why}; the "
                        "driver reads fixed header sizes and would misread them; accepted: plain "
                        "Ethernet, IPv4 or IPv6, at most one 802.1Q tag with IPv4")
    if cut is not None:
        problems.append(f"{name} ends with a record cut short at byte {cut} of {info.st_size}; the "
                        "driver would stop there for ever (no loop, no end). Accepted: a whole "
                        "file; cut the last record on the host: editcap IN OUT (rewrites whole "
                        "records only)")
    if not protocols:
        problems.append(f"{name} has {to_data} UDP packets to DATA_PORT {data_port}{where}, none of "
                        "them a Hesai point-cloud packet (0xEE 0xFF and a protocol version, or a "
                        "Pandar40/Pandar64 packet size); accepted: a recording of the sensor's data")
        return problems, facts
    main = protocols.most_common(1)[0][0]
    expected = MODEL_PROTOCOLS.get(model.config)
    if not decodable(main):
        problems.append(f"{name} holds Hesai packets of protocol {main} to DATA_PORT {data_port}, "
                        "which the SDK of this image has no decoder for; accepted: "
                        + ", ".join(sorted(DECODERS)))
    elif expected is not None and main not in expected:
        problems.append(f"{name} holds Hesai packets of protocol {main} ({DECODERS[main.split(' ')[0]]}) "
                        f"to DATA_PORT {data_port}, and LIDAR_MODEL {model.label} sends "
                        f"{' or '.join(sorted(expected))}; accepted: the LIDAR_MODEL of the sensor "
                        "that made the recording")
    return problems, facts


# --------------------------------------------------------------------------------------------
# The sensor's own angle-correction file (RECORDING_METADATA, rendered as pcap_type's
# correction_file_path). Live, the driver reads it from the sensor over PTC (Lidar::
# LoadCorrectionForUdpParser) and falls back to the configuration's file; from a pcap it only loads
# the file (lidar.cc, DATA_FROM_PCAP). Each decoder parses its own format; the check below is the
# one the decoder of LIDAR_MODEL applies (general_parser.cc / udp1_4_parser.cc for the CSV, the
# AT128 binary of udp4_3_parser.cc), plus the image's own file's channel count, so a file of
# another model is refused. The generic files' facts are pinned here and in the selfcheck.
# --------------------------------------------------------------------------------------------

# model config -> ("csv", channels) | ("at128", channels) | ("binary", (first 4 bytes, size)) |
# ("any", None) where the image has no generic file.
CORRECTION_FORMATS: dict[str, tuple[str, object]] = {
    "AT128E2X": ("at128", 128), "AT128E3X": ("at128", 128),
    "ATX": ("binary", (b"\xee\xff\x04\x02", 641)),
    "ET25": ("binary", (b"\xee\xff\x03\x02", 750)),
    "FT120": ("binary", (b"\xee\xff\x02\x01", 153641)),
    "JT128": ("any", None),
    "OT128": ("csv", 128), "Pandar128E3X": ("csv", 128), "Pandar40P": ("csv", 40),
    "Pandar64": ("csv", 64), "Pandar90E3X": ("csv", 90), "PandarQT": ("csv", 64),
    "PandarXT-16": ("csv", 16), "PandarXT-32": ("csv", 32), "QT128C2X": ("csv", 128),
    "XT32M2X": ("csv", 32),
}
MAX_CORRECTION_BYTES = 4 * 1024 * 1024
MAX_LASER_NUM = 256  # DEFAULT_MAX_LASER_NUM (general_parser.h)
_STOI_RE = re.compile(r"\s*[+-]?[0-9]+")
_STOF_RE = re.compile(r"\s*[+-]?(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][+-]?[0-9]+)?")


def _split(line: str) -> list[str]:
    """split_string (plat_utils.h): std::getline on ',', so a trailing empty field is dropped."""
    if line == "":
        return []
    parts = line.split(",")
    return parts[:-1] if parts[-1] == "" else parts


def csv_channels(data: bytes) -> tuple[int | None, str | None]:
    """(channels, None) as GeneralParser::LoadCorrectionString counts them, or (None, why)."""
    if b"\x00" in data or data[:2] == b"\xee\xff":
        return None, "is not a text (CSV) file"
    text = data.decode("latin-1")  # bytes as the SDK reads them (a UTF-8 BOM is in line 1, skipped)
    lines = text.split("\n")
    first = _split(lines[0]) if lines else []
    rest = lines[1:]
    if first and first[0] in ("EEFF", "eeff"):
        rest = rest[1:]
    count = 0
    for number, line in enumerate(rest, start=2):
        fields = _split(line)
        if len(fields) != 3:
            continue  # the SDK skips the line (a hash line, a blank line)
        count += 1
        if not _STOI_RE.match(fields[0]) or not _STOF_RE.match(fields[1]) or \
                not _STOF_RE.match(fields[2]):
            return None, (f"line {number} ({shown(line.rstrip())}) is not 'channel,elevation,"
                          "azimuth' numbers, where the SDK stops reading the file")
        laser = int(_STOI_RE.match(fields[0]).group())
        if laser <= 0 or laser > MAX_LASER_NUM:
            return None, f"line {number} names channel {laser}; the SDK reads 1-{MAX_LASER_NUM}"
        if laser != count:
            count -= 1  # the SDK warns and skips a channel out of order
    return count, None


def at128_channels(data: bytes) -> tuple[int | None, str | None]:
    """(channels, None) as Udp4_3Parser::LoadCorrectionString reads the binary file, or (None, why)."""
    if len(data) < 32 or data[:2] != b"\xee\xff":
        return None, "is not an AT128 binary correction file (it does not start ee ff)"
    if data[3] != 5:
        return None, f"is AT128 correction format version {data[3]}; the SDK reads version 5"
    channels, mirrors = data[4], data[5]
    if mirrors > 16:
        return None, f"names {mirrors} mirrors; the SDK reads at most 16"
    need = 16 + 4 * mirrors * 2 + 4 * channels * 2 + 128 * 180 * 2 + 32
    if len(data) < need:
        return None, f"is {len(data)} bytes long; its header needs {need}"
    if data[15] == 0:
        return None, "has an angle division of 0"
    return channels, None


def correction_facts(model: Model, data: bytes) -> tuple[dict | None, str | None]:
    """What a correction file is for LIDAR_MODEL's decoder: (facts, None) or (None, why refused)."""
    form, expected = CORRECTION_FORMATS[model.config]
    if form == "csv":
        channels, why = csv_channels(data)
        if why:
            return None, why + f" (the {model.label} decoder reads a 'channel,elevation,azimuth' CSV)"
        if channels != expected:
            return None, (f"has {channels} channels in order; LIDAR_MODEL {model.label} has {expected} "
                          f"(a file of another model, or channels missing)")
        return {"format": "csv", "channels": channels}, None
    if form == "at128":
        channels, why = at128_channels(data)
        if why:
            return None, why
        if channels != expected:
            return None, f"has {channels} channels; LIDAR_MODEL {model.label} has {expected}"
        return {"format": "at128 binary", "channels": channels}, None
    if form == "binary":
        head, size = expected
        if data[:4] != head or len(data) != size:
            return None, (f"is not a {model.label} binary correction file of the image's format "
                          f"(starts {data[:4].hex(' ')}, {len(data)} bytes; the image's own starts "
                          f"{head.hex(' ')} and is {size} bytes)")
        return {"format": "binary", "bytes": len(data)}, None
    # No generic file to compare with: CSV or a binary file starting ee ff.
    if data[:2] == b"\xee\xff":
        return {"format": "binary", "bytes": len(data)}, None
    channels, why = csv_channels(data)
    if why or not channels:
        return None, (why or "has no 'channel,elevation,azimuth' line") + \
            " (accepted: the CSV or the binary file the sensor gives over PTC)"
    return {"format": "csv", "channels": channels}, None


def inspect_correction(path: str, model: Model) -> tuple[list[str], dict]:
    """Problems with RECORDING_METADATA (one line naming it) and its facts."""
    name = f"RECORDING_METADATA={shown(path)}"
    problem, handle, info = _open_checked(name, path, "the sensor's angle-correction file")
    if problem:
        return [problem], {}
    with handle:
        data = handle.read(MAX_CORRECTION_BYTES + 1)
    if len(data) > MAX_CORRECTION_BYTES:
        return [f"{name} is larger than {MAX_CORRECTION_BYTES // (1024 * 1024)} MiB; accepted: the "
                "sensor's angle-correction file (tens of kilobytes)"], {}
    facts, why = correction_facts(model, data)
    if why:
        return [f"{name} {why}; accepted: this sensor's own angle-correction file, as the sensor "
                "gives it over PTC (command 0x05) or as Hesai ships it"], {}
    return [], facts


def inspect(s: Settings) -> list[str]:
    """The recording's files, before the driver starts (run and check). Fills s.recording's facts."""
    if s.recording is None:
        return []
    problems, s.recording.facts = inspect_recording(s.recording.file, s.data_port, s.model)
    if s.recording.metadata:
        found, s.recording.metadata_facts = inspect_correction(s.recording.metadata, s.model)
        problems += found
    return problems


# --------------------------------------------------------------------------------------------
# Rendering: the per-model file, line by line, with the contract's keys replaced. Each replaced
# key must be found exactly once at its path, or the image is broken (selfcheck fails the build).
# --------------------------------------------------------------------------------------------

UDP = ("lidar", "driver", "lidar_udp_type")
DRIVER = ("lidar", "driver")
ROS = ("lidar", "ros")
PCAP = ("lidar", "driver", "pcap_type")
SOURCE_UDP = 1  # source_type (src/manager/source_drive_common.hpp): 1 live UDP, 2 a pcap file
SOURCE_PCAP = 2
PATH_KEYS = ("correction_file_path", "firetimes_path")
SIDE_TOPICS = ("ros_send_packet_topic", "ros_recv_packet_topic", "ros_send_imu_topic",
               "ros_send_packet_loss_topic")

_LINE_RE = re.compile(r"^(?P<indent>[ ]*)(?P<dash>- )?(?P<key>[A-Za-z_][A-Za-z0-9_]*):(?P<rest>.*)$")


def yaml_scalar(value: object) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, str):
        return json.dumps(value)  # a JSON string is a YAML double-quoted scalar
    raise TypeError(f"cannot render {value!r}")


def _scalar_text(rest: str) -> str:
    """The value part of 'key: value  # comment', without quotes."""
    text = rest.strip()
    if text.startswith('"'):
        end = text.find('"', 1)
        return text[1:end]
    return text.split(" #", 1)[0].strip()


def _walk(lines: list[str]):
    """Yield (index, path, indent_text, key, rest) for each 'key: ...' line."""
    stack: list[tuple[int, str]] = []
    items_at_top = 0
    for i, line in enumerate(lines):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        m = _LINE_RE.match(line)
        if not m:
            raise BrokenImage(f"line {i + 1} is not 'key: value': {line!r}")
        column = len(m["indent"]) + (2 if m["dash"] else 0)
        if m["dash"]:
            items_at_top += 1
            if items_at_top > 1:
                raise BrokenImage("more than one sensor in the file")
        while stack and stack[-1][0] >= column:
            stack.pop()
        path = tuple(k for _, k in stack) + (m["key"],)
        yield i, path, line[:column], m["key"], m["rest"]
        if not m["rest"].strip() or m["rest"].strip().startswith("#"):
            stack.append((column, m["key"]))


def read_model_config(model: Model, config_dir: str | None = None) -> str:
    path = os.path.join(config_dir or MODEL_CONFIG_DIR, model.config + ".yaml")
    with open(path, encoding="utf-8") as handle:
        return handle.read()


def sdk_path(value: str, sdk_dir: str | None = None) -> str:
    if value.startswith(CONFIG_SDK_PREFIX):
        return (sdk_dir or SDK_DIR).rstrip("/") + "/" + value[len(CONFIG_SDK_PREFIX):]
    return value


def _relative(topic: str) -> str:
    return topic.lstrip("/")


def model_calibration(source: str, sdk_dir: str | None = None) -> dict[str, str]:
    """The live (lidar_udp_type) correction_file_path and firetimes_path of a model file, with the
    image's SDK path; "" where the file names none."""
    found = {}
    for _, path, _, key, rest in _walk(source.split("\n")):
        if path == UDP + (key,) and key in PATH_KEYS:
            value = _scalar_text(rest)
            found[key] = sdk_path(value, sdk_dir) if value else ""
    return found


def render_config(s: Settings, source: str, sdk_dir: str | None = None) -> tuple[str, list[str]]:
    """Return the rendered YAML and the calibration files it names (to be checked)."""
    lines = source.split("\n")
    host = s.host_ip.partition("/")[0] if s.host_ip else None
    rec = s.recording
    exact: dict[tuple[str, ...], object] = {
        DRIVER + ("source_type",): SOURCE_PCAP if rec else SOURCE_UDP,
        # Not read with source_type 2 (the SDK reads lidar_udp_type only for live UDP).
        UDP + ("device_ip_address",): s.sensor_ip or "",
        UDP + ("udp_port",): s.data_port,
        UDP + ("ptc_port",): s.device_port,
        DRIVER + ("use_timestamp_type",): TIME_MODES[s.time_mode],
        ROS + ("ros_frame_id",): s.frame_id,
        ROS + ("ros_send_point_cloud_topic",): s.topic,
        ROS + ("send_point_cloud_ros",): True,
    }
    if host:
        exact[UDP + ("host_ip_address",)] = host
    if rec:
        live = model_calibration(source, sdk_dir)
        exact.update({
            PCAP + ("pcap_path",): rec.file,
            PCAP + ("correction_file_path",): rec.metadata or live.get("correction_file_path", ""),
            PCAP + ("firetimes_path",): live.get("firetimes_path", ""),
            PCAP + ("pcap_play_synchronization",): True,
            PCAP + ("pcap_play_in_loop",): rec.loop,
        })
    seen: dict[tuple[str, ...], int] = {}
    files: list[str] = []
    for i, path, indent, key, rest in list(_walk(lines)):
        if path in exact:
            seen[path] = seen.get(path, 0) + 1
            if path == DRIVER + ("source_type",):
                if _scalar_text(rest) != "1":
                    raise BrokenImage(f"{s.model.config}.yaml: source_type is {_scalar_text(rest)}, "
                                      "not 1 (UDP)")
                if not rec:
                    continue  # checked, kept as written
            if path == ROS + ("send_point_cloud_ros",):
                if _scalar_text(rest) != "true":
                    raise BrokenImage(f"{s.model.config}.yaml: send_point_cloud_ros is not true")
                continue
            lines[i] = f"{indent}{key}: {yaml_scalar(exact[path])}"
        elif key in PATH_KEYS:
            value = _scalar_text(rest)
            if value:
                real = sdk_path(value, sdk_dir)
                files.append(real)
                lines[i] = f"{indent}{key}: {yaml_scalar(real)}"
        elif path[:2] == ROS and key in SIDE_TOPICS:
            value = _scalar_text(rest)
            lines[i] = f"{indent}{key}: {yaml_scalar(_relative(value))}"
    missing = [".".join(p) for p in exact if seen.get(p, 0) != 1]
    if missing:
        raise BrokenImage(f"{s.model.config}.yaml: expected each of these exactly once: "
                          f"{', '.join(missing)}")
    header = [
        f"# Rendered from the environment by the {PROG} image ({CONTRACT_SWITCH}=1); do not edit.",
        f"# LIDAR_MODEL {s.model.label}: config/{s.model.config}.yaml with the contract's keys set.",
        f"# TIME_MODE {s.time_mode}: " + ("points stamped with the host's receive time "
                                          "(use_timestamp_type 1)" if s.time_mode == "host" else
                                          "points stamped with the sensor's own time "
                                          "(use_timestamp_type 0); the sensor must be synchronised "
                                          "that way, this image does not program it"),
    ]
    if s.host_ip:
        header.append(f"# HOST_IP {s.host_ip}: checked against SENSOR_IP; host_ip_address is used "
                      "by the driver only for SOME/IP, which is off")
    if rec:
        header.append(f"# RECORDING_FILE {rec.file} ({rec.format}, "
                      + ("in a loop" if rec.loop else "played once, then the node stays up and "
                                                    "publishes nothing")
                      + "): source_type 2, the driver reads the file and contacts no sensor "
                        "(lidar_udp_type is not read)")
        header.append("# RECORDING_STATE_FILE " + (f"{rec.state_file}: playback state (playing/ended, "
                      "loops) written there" if rec.state_file else "unset: no state file"))
        header.append("# RECORDING_METADATA " + (f"{rec.metadata}: the sensor's own angle correction"
                      if rec.metadata else "unset: the image's generic angle correction for "
                      f"{s.model.label}"))
        f = rec.facts
        if f:
            protocols = ", ".join(f"{p}: {n}" for p, n in f["hesai_protocols"].items())
            header.append(f"# Found: {f['udp_packets_to_data_port']} UDP packets to DATA_PORT "
                          f"{s.data_port} in " + ("the whole file" if f["scanned_whole_file"] else
                                                   f"the first {SCAN_BYTES // (1024 * 1024)} MiB")
                          + f" (Hesai protocol {protocols}), {f['records']} records, "
                          f"{f['bytes']} bytes")
    return "\n".join(header) + "\n" + "\n".join(lines), files


def render(s: Settings, config_dir: str | None = None, sdk_dir: str | None = None
           ) -> tuple[str, list[str]]:
    return render_config(s, read_model_config(s.model, config_dir), sdk_dir)


def node_argv(s: Settings) -> list[str]:
    argv = [DRIVER_NODE, "--ros-args"]
    if s.sensor_id:
        argv += ["-r", f"__ns:={s.namespace}"]
    argv += ["-p", f"config_path:={s.config_path}"]
    if s.recording:
        # Metrolla parameters of the node (node/hesai_ros_driver_node.cc): with a recording it stays
        # up after a single play, and writes the playback state when given a file.
        argv += ["-p", "metrolla_recording:=true"]
        if s.recording.state_file:
            argv += ["-p", f"recording_state_file:={s.recording.state_file}"]
    return argv


def missing_files(files: list[str]) -> list[str]:
    return [f for f in files if not (os.path.isfile(f) and os.access(f, os.R_OK))]


def describe(s: Settings, files: list[str]) -> dict:
    return {
        "model": {"label": s.model.label, "config": f"config/{s.model.config}.yaml"},
        "sensor_ip": s.sensor_ip,
        "data_port": s.data_port,
        "device_port": s.device_port,
        "host_ip": s.host_ip,
        "frame_id": s.frame_id,
        "pointcloud_topic": s.topic,
        "time_mode": s.time_mode,
        "use_timestamp_type": TIME_MODES[s.time_mode],
        "node": s.node_fqn,
        "config_path": s.config_path,
        "calibration_files": files,
        "recording": None if s.recording is None else {
            "file": s.recording.file, "format": s.recording.format, "loop": s.recording.loop,
            "metadata": s.recording.metadata, "state_file": s.recording.state_file,
            "found": s.recording.facts,
            "metadata_found": s.recording.metadata_facts or None,
            "sensor_contacted": False,
        },
        "argv": node_argv(s),
        "sources": dict(sorted(s.sources.items())),
    }


# --------------------------------------------------------------------------------------------
# Command line.
# --------------------------------------------------------------------------------------------


def refuse(problems: list[str], as_json: bool = False) -> int:
    if as_json:
        print(json.dumps({"refused": problems}, indent=2))
    for problem in problems:
        print(f"{PROG}: refusing to start: {problem}", file=sys.stderr)
    return EXIT_REFUSED


def broken(message: str) -> int:
    print(f"{PROG}: broken image: {message}", file=sys.stderr)
    return EXIT_REFUSED


def write_config(s: Settings, text: str) -> None:
    os.makedirs(s.run_dir, mode=0o700, exist_ok=True)
    tmp = s.config_path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(text)
    os.replace(tmp, s.config_path)


def rfc3339(when: float) -> str:
    """UTC, whole seconds: 2026-12-04T23:10:05Z (the node writes the same form)."""
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(when))


def write_state(path: str, doc: dict) -> None:
    """Write the playback state atomically: a temporary file in the same directory, then rename,
    so a reader sees the old or the new file, never a part. The node (C++) does the same."""
    fs_path = STATE_FS_ROOT.rstrip("/") + "/" + path[len(STATE_DIR):]
    directory = os.path.dirname(fs_path)
    fd, tmp = tempfile.mkstemp(prefix="." + os.path.basename(fs_path) + ".", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(json.dumps(doc) + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(tmp, 0o644)
        os.replace(tmp, fs_path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def exec_env(env: Mapping[str, str]) -> dict[str, str]:
    out = dict(env)
    out.setdefault("ROS_HOME", DEFAULT_ROS_HOME)
    out.setdefault("ROS_LOG_DIR", out["ROS_HOME"].rstrip("/") + "/log")
    return out


def _missing_problem(missing: list[str], s: Settings) -> list[str]:
    return [f"the calibration file '{f}' named by config/{s.model.config}.yaml is not in "
            "this image; accepted: an image whose SDK has it (a build problem: rebuild with "
            "the SDK submodule checked out)" for f in missing]


def cmd_run(env: Mapping[str, str]) -> int:
    try:
        s = parse(env)
        problems = inspect(s)
        if problems:
            raise Refused(problems)
        text, files = render(s)
    except Refused as exc:
        return refuse(exc.problems)
    except (BrokenImage, OSError) as exc:
        return broken(str(exc))
    missing = missing_files(files)
    if missing:
        return refuse(_missing_problem(missing, s))
    child_env = exec_env(env)
    if s.recording and s.recording.state_file:
        started = rfc3339(time.time())
        try:
            write_state(s.recording.state_file, {"state": "playing", "loops_done": 0,
                                                 "started_at": started})
        except OSError as exc:
            return refuse([f"RECORDING_STATE_FILE={shown(s.recording.state_file)} cannot be written "
                           f"({exc.strerror}) as uid {os.getuid()}; accepted: a writable directory "
                           f"mounted at {STATE_DIR} (for example a tmpfs or a volume)"])
        child_env[STARTED_AT_ENV] = started
    try:
        write_config(s, text)
        os.makedirs(child_env["ROS_LOG_DIR"], exist_ok=True)
    except OSError as exc:
        return refuse([f"cannot write {exc.filename or s.run_dir} ({exc.strerror}) as uid "
                       f"{os.getuid()}; accepted: a writable /tmp, for example docker run "
                       "--tmpfs /tmp or compose 'tmpfs: [/tmp]' with a read-only root filesystem "
                       "(or point HESAI_RUN_DIR and ROS_LOG_DIR at a writable volume)"])
    if s.recording:
        rec = s.recording
        print(f"{PROG}: Hesai {s.model.label} recording {rec.file} ({rec.format}, "
              f"{'loop' if rec.loop else 'once'}), data port {s.data_port}, correction "
              f"{rec.metadata or 'of the image'}, no sensor contacted, node {s.node_fqn}, topic "
              f"{s.topic}, time {s.time_mode}, configuration {s.config_path}", file=sys.stderr,
              flush=True)
    else:
        print(f"{PROG}: Hesai {s.model.label} at {s.sensor_ip}, data port {s.data_port}, PTC port "
              f"{s.device_port}, node {s.node_fqn}, topic {s.topic}, time {s.time_mode}, "
              f"configuration {s.config_path}", file=sys.stderr, flush=True)
    argv = node_argv(s)
    try:
        os.execve(argv[0], argv, child_env)
    except OSError as exc:
        print(f"{PROG}: cannot start the driver {argv[0]}: {exc.strerror} (a broken image)",
              file=sys.stderr)
    return EXIT_REFUSED


def cmd_check(env: Mapping[str, str], as_json: bool) -> int:
    try:
        s = parse(env)
        problems = inspect(s)
        if problems:
            raise Refused(problems)
        text, files = render(s)
    except Refused as exc:
        return refuse(exc.problems, as_json)
    except (BrokenImage, OSError) as exc:
        return broken(str(exc))
    missing = missing_files(files)
    if missing:
        return refuse(_missing_problem(missing, s), as_json)
    if as_json:
        out = describe(s, files)
        out["config_yaml"] = text
        print(json.dumps(out, indent=2))
    else:
        sys.stdout.write(text)
        print("# exec: " + " ".join(node_argv(s)))
    return EXIT_OK


def cmd_selfcheck(config_dir: str | None = None, sdk_dir: str | None = None,
                  node: str | None = None) -> int:
    """Build-time check: every model renders and every file it names is in the image."""
    problems = []
    for model in MODELS.values():
        env = {CONTRACT_SWITCH: "1", "LIDAR_MODEL": model.label, "SENSOR_IP": "192.168.1.201"}
        try:
            s = parse(env)
            _, files = render(s, config_dir, sdk_dir)
        except (Refused, BrokenImage, OSError) as exc:
            problems.append(f"{model.label}: {exc}")
            continue
        for f in missing_files(files):
            problems.append(f"{model.label}: calibration file missing: {f}")
        for f in files:
            # The contract runs as any uid (97000 in the product): every file must be world-readable.
            if os.path.isfile(f) and not os.stat(f).st_mode & 0o004:
                problems.append(f"{model.label}: calibration file not world-readable: {f}")
        # Recording playback: the model file has the pcap_type keys, and the image's own angle
        # correction is what CORRECTION_FORMATS says (so a unit's file is compared with the truth).
        try:
            source = read_model_config(model, config_dir)
            s.recording = Recording(file=RECORDINGS_DIR + "selfcheck.pcap", format="pcap", loop=True,
                                    metadata=RECORDINGS_DIR + "selfcheck.csv"
                                    if model.key in NEEDS_METADATA else None)
            render_config(s, source, sdk_dir)
            generic = model_calibration(source, sdk_dir).get("correction_file_path", "")
        except (BrokenImage, OSError) as exc:
            problems.append(f"{model.label}: recording mode: {exc}")
            continue
        if model.config not in MODEL_PROTOCOLS or model.config not in CORRECTION_FORMATS:
            problems.append(f"{model.label}: no recording protocol or correction format entry")
        elif generic and os.path.isfile(generic):
            with open(generic, "rb") as handle:
                _, why = correction_facts(model, handle.read())
            if why:
                problems.append(f"{model.label}: the image's correction file {generic} {why}")
        elif not generic and model.key not in NEEDS_METADATA:
            problems.append(f"{model.label}: names no correction file and is not in NEEDS_METADATA")
        print(f"{PROG}: selfcheck {model.label}: renders (live and recording), {len(files)} "
              "calibration file(s) present")
    node = node or DRIVER_NODE
    if not os.access(node, os.X_OK):
        problems.append(f"driver binary missing or not executable: {node}")
    for p in problems:
        print(f"{PROG}: selfcheck FAILED: {p}", file=sys.stderr)
    return EXIT_REFUSED if problems else EXIT_OK


# The image's default CMD (legacy). With the contract switched on it means "run".
LEGACY_DEFAULT_CMD = ["ros2", "launch", "hesai_ros_driver", "start.py"]
USAGE = f"usage: {PROG} [run | check [--json] | selfcheck]  (with {CONTRACT_SWITCH}=1; see AGENTS.md)"


def main(argv: list[str], env: Mapping[str, str]) -> int:
    if not argv or argv == ["run"] or argv == LEGACY_DEFAULT_CMD:
        return cmd_run(env)
    if argv[0] == "check" and argv[1:] in ([], ["--json"]):
        return cmd_check(env, argv[1:] == ["--json"])
    if argv == ["selfcheck"]:
        return cmd_selfcheck()
    if argv[0] in ("-h", "--help", "help"):
        print(USAGE)
        return EXIT_OK
    print(f"{PROG}: refusing to start: unknown command {shown(' '.join(argv))} with "
          f"{CONTRACT_SWITCH}=1; accepted: run (the default), check, check --json. The contract "
          "renders the configuration from the environment; to run something else, unset "
          f"{CONTRACT_SWITCH} or override the entrypoint", file=sys.stderr)
    return EXIT_USAGE


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:], os.environ))
