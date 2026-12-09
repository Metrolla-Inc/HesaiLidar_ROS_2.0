"""sensor-tool's reading code against the answers of two real sensors (the lab AT128P and PandarXT-32,
9 Dec 2026, tests/fixtures/sensor_tool/). No sensor is contacted: a recorded answer stands in for the
PTC session or the HTTP body. These pin the layouts the fake sensor (fake_hesai_sensor.py) was only
guessing before: the AT128P's part number and its 24-byte PTP diagnostics, and the XT32's device_info
keys ("SW_Ver", "ProdName")."""

from __future__ import annotations

import json
import types
from pathlib import Path

import sensor_tool

FIXTURES = Path(__file__).resolve().parents[1] / "fixtures" / "sensor_tool"


def fixture(name: str) -> dict:
    return json.loads((FIXTURES / name).read_text())


class Recorded:
    """Stands in for a PTC session: answers each read with the recorded bytes, refuses what the sensor
    refused, and records the codes it was asked for (reads only: it has no write path)."""

    def __init__(self, answers: dict) -> None:
        self.answers, self.asked = answers, []

    def read(self, code: int, payload: bytes = b"") -> bytes:
        assert code in sensor_tool.PTC_READS
        key = f"0x{code:02x}" + (f"/{payload.hex()}" if payload else "")
        self.asked.append(key)
        answer = self.answers[key]
        if answer.startswith("refused"):
            raise sensor_tool.PtcRefused(code, int(answer.split()[1]))
        return bytes.fromhex(answer)


def run_stub() -> types.SimpleNamespace:
    return types.SimpleNamespace(warn=lambda text: None)


def test_at128p_identity_from_its_inventory():
    session = Recorded(fixture("at128p-ptc.json")["no_grandmaster"])
    identity = sensor_tool.ptc_identity(session)
    assert identity == {"vendor": "hesai", "model": "AT128P", "serial": "AT37C657963ECF54",
                        "mac": "ec:9f:0d:0c:97:17", "firmware": "4.50.19"}


def test_at128p_configuration_and_ptp():
    session = Recorded(fixture("at128p-ptc.json")["no_grandmaster"])
    config = sensor_tool.ptc_config(session)
    assert (config["ip"], config["netmask"], config["gateway"]) == ("192.168.1.201", "255.255.255.0", "192.168.1.1")
    assert (config["dest_ip"], config["data_port"], config["gps_port"]) == ("192.168.1.100", 2368, 0)
    state = sensor_tool.blank_state()
    sensor_tool.ptc_ptp(run_stub(), session, state, config)
    ptp = state["ptp"]
    assert (ptp["clock_source"], ptp["profile"], ptp["transport"], ptp["domain"]) == ("ptp", "802.1AS AUTOSAR", "L2", 0)
    assert ptp["status"] == "uncalibrated"  # 8, read at bytes 16-19 of its 24-byte answer, not 8-11 (always 0 there)


def test_at128p_follows_a_grandmaster():
    session = Recorded(fixture("at128p-ptc.json")["under_grandmaster"])
    state = sensor_tool.blank_state()
    sensor_tool.ptc_ptp(run_stub(), session, state, sensor_tool.ptc_config(session))
    assert state["ptp"]["status"] == "slave"


def test_xt32_identity_from_device_info():
    body = fixture("xt32-device_info.json")["Body"]
    identity = sensor_tool.http_identity(body)
    assert identity == {"vendor": "hesai", "model": "PandarXT", "serial": "XT4DBB23E54DBB57",
                        "mac": "ec:9f:0d:03:1f:4c", "firmware": "1.0.15"}


def test_the_guide_spelling_still_reads():
    identity = sensor_tool.http_identity({"SN": "S1", "Mac": "EC:9F:0D:00:00:01", "Model": "XT32M2X", "SW Ver": "2.1.7"})
    assert (identity["model"], identity["firmware"]) == ("XT32M2X", "2.1.7")


def test_xt32_lidar_config():
    state = sensor_tool.blank_state()
    sensor_tool.http_state(state, fixture("xt32-lidar_config.json")["Body"], "192.168.1.202")
    assert (state["dest"]["ip"], state["dest"]["data_port"], state["dest"]["gps_port"]) == ("192.168.1.100", 2369, 10110)
    ptp = state["ptp"]
    assert (ptp["clock_source"], ptp["profile"], ptp["transport"], ptp["domain"], ptp["status"]) == (
        "ptp", "1588v2", "UDPv4", 0, "Free Run")


def test_xt32_ptc_state_and_layout():
    session = Recorded(fixture("xt32-ptc.json")["no_grandmaster"])
    config = sensor_tool.ptc_config(session)
    assert (config["ip"], config["dest_ip"], config["data_port"], config["gps_port"]) == ("192.168.1.202", "192.168.1.100", 2369, 10110)
    state = sensor_tool.blank_state()
    sensor_tool.ptc_ptp(run_stub(), session, state, config)
    assert state["ptp"]["status"] == "listening"  # 4: its 16-byte answer, the state at bytes 8-11
    assert (state["ptp"]["profile"], state["ptp"]["transport"]) == ("1588v2", "UDPv4")
