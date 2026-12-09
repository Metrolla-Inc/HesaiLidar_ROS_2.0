"""sensor-tool (docker/sensor_tool.py) against a fake Hesai sensor on loopback: the interface's
rules, each with its test. No real sensor is contacted."""

from __future__ import annotations

import io
import json
import struct
import subprocess
import sys
from pathlib import Path

import pytest

import sensor_tool
from fake_hesai_sensor import FakeHesai

TOOL = Path(__file__).resolve().parents[2] / "docker" / "sensor_tool.py"
A, B = "127.0.50.1", "127.0.50.2"
KEYS = {"sensor_tool", "vendor", "command", "ip", "outcome", "exit_code", "message", "identity", "before", "wanted", "after",
        "changed", "unsupported", "reboot", "verified", "answers_at", "sessions", "warnings"}
NET = ["--new-ip", B, "--netmask", "255.0.0.0", "--gateway", "127.0.0.254"]
DEST = ["--dest-ip", "127.0.0.77", "--data-port", "2369"]
PTP = ["--transport", "L2", "--domain", "3", "--delay-mechanism", "E2E", "--timescale", "TAI", "--profile", "1588v2", "--clock-source", "ptp"]
SETS = {"set-net": NET, "set-dest": DEST, "set-ptp": PTP, "set-time": ["--source", "ptp"]}


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    monkeypatch.setattr(sensor_tool, "PAUSE", 0.05)
    monkeypatch.setattr(sensor_tool, "LIVE_GRACE", 0.4)
    monkeypatch.setattr(sensor_tool, "ALLOW_LOOPBACK", True)


def run(fake, *argv, expect=None):
    """One tool run against `fake`: (answer, exit status). The answer's shape is checked every time."""
    sensor_tool.PORTS.update(ptc=fake.ptc_port, http=fake.http_port)
    printed = io.StringIO()
    status = sensor_tool.main([str(word) for word in argv] + ["--timeout", "1"], stdout=printed)
    lines = printed.getvalue().splitlines()
    assert len(lines) == 1, lines
    answer = json.loads(lines[0])
    assert set(answer) == KEYS and answer["sensor_tool"] == 1 and answer["vendor"] == "hesai" and answer["command"] == argv[0]
    assert answer["exit_code"] == status == sensor_tool.EXIT[answer["outcome"]]
    assert answer["sessions"]["max_concurrent"] <= 1 and fake.max_open <= 1  # never two PTC sessions at once
    assert answer["sessions"]["ptc"] >= fake.ptc_sessions - getattr(fake, "_seen", 0)
    fake._seen = fake.ptc_sessions
    if expect is not None:
        assert answer["outcome"] == expect, answer
    return answer, status


def writes(fake):
    return [code for code in fake.codes if code not in sensor_tool.PTC_READS], [q for q in fake.queries if "action=get" not in q]


# --- reading ----------------------------------------------------------------------------------------


def test_probe_and_get_net_over_ptc():
    with FakeHesai() as fake:
        answer, status = run(fake, "probe", "--ip", A, "--driver-stopped", expect="reported")
        assert status == 0
        assert answer["identity"] == {"vendor": "hesai", "model": None, "serial": "XT0000000000001", "mac": "ec:9f:0d:a1:28:01", "firmware": "2.1.7"}
        answer, _ = run(fake, "get-net", "--ip", A, "--driver-stopped", expect="reported")
        assert answer["after"] == {
            "net": {"ip": A, "netmask": "255.0.0.0", "gateway": "127.0.0.254"},
            "dest": {"ip": "127.0.0.9", "data_port": 2368, "gps_port": 10110},
            "ptp": {"clock_source": "gps", "profile": "1588v2", "transport": "UDPv4", "domain": 0, "status": "listening"},
            "channel": "ptc"}
        assert answer["sessions"] == {"ptc": 1, "http": 1, "max_concurrent": 1}  # one HTTP try, refused; one PTC session
        assert fake.ptc_sessions == 2 and writes(fake) == ([], [])


def test_the_at128p_inventory_layout():
    with FakeHesai(layout="at128p") as fake:
        answer, _ = run(fake, "probe", "--ip", A, "--driver-stopped", "--channel", "ptc", expect="reported")
        assert answer["identity"]["serial"] == "XT0000000000001" and answer["identity"]["mac"] == "ec:9f:0d:a1:28:01"
        assert answer["sessions"]["http"] == 0  # --channel ptc: HTTP is not even tried


def test_a_ptc_read_needs_the_driver_stopped():
    with FakeHesai() as fake:
        for command in ("probe", "get-net"):
            answer, status = run(fake, command, "--ip", A, expect="refused")
            assert status == 1 and "--driver-stopped" in answer["message"]
        assert fake.ptc_sessions == 0 and fake.codes == []


def test_no_answer():
    with FakeHesai() as fake:
        answer, status = run(fake, "probe", "--ip", B, "--driver-stopped", expect="no-answer")  # the sensor is at A
        assert status == 1 and B in answer["message"]
        fake.alive = False
        run(fake, "get-net", "--ip", A, "--driver-stopped", expect="no-answer")


def test_reads_and_dry_runs_send_no_write():
    """Read-only code cannot write: over every read and every dry run, on both kinds of sensor,
    only read codes and `action=get` reach the sensor."""
    for http in (False, True):
        with FakeHesai(http=http) as fake:
            for flags in ((), ("--driver-stopped",)):
                run(fake, "probe", "--ip", A, *flags)
                run(fake, "get-net", "--ip", A, *flags)
                for command, values in SETS.items():
                    answer, status = run(fake, command, "--ip", A, *values, "--dry-run", *flags)
                    assert answer["outcome"] in ("changes", "refused"), answer
            assert writes(fake) == ([], [])
            assert set(fake.codes) <= set(sensor_tool.PTC_READS)
            assert (fake.ip, fake.dest_ip, fake.clock_source, fake.network) == (A, "127.0.0.9", 0, 0)


def test_the_read_functions_refuse_to_write():
    with FakeHesai(http=True) as fake:
        sensor_tool.PORTS.update(ptc=fake.ptc_port, http=fake.http_port)
        args = sensor_tool.parse_arguments(["get-net", "--ip", A, "--driver-stopped"], sensor_tool._extra)
        tool_run = sensor_tool.Run(args, sensor_tool.blank("hesai"), sensor_tool.Sessions(("ptc",), ("http",)))
        with sensor_tool.Ptc(tool_run, A) as session:
            for code in list(sensor_tool.PTC_WRITES) + list(sensor_tool.PTC_NEVER) + [0x99]:
                with pytest.raises(ValueError):
                    session.read(code)
            for code in sensor_tool.PTC_NEVER:  # the factory reset and the firmware upgrade among them
                with pytest.raises(ValueError):
                    session._exchange(code, b"")
        with pytest.raises(ValueError):
            sensor_tool.http_get(tool_run, A, "lidar&key=clock_source&value=1")
        with pytest.raises(sensor_tool.Stop):  # a run that reads cannot make a Writer
            sensor_tool.Writer(tool_run)
        assert fake.codes == [] and fake.queries == []
        assert {0x25, 0x83} <= set(sensor_tool.PTC_NEVER) and not set(sensor_tool.PTC_NEVER) & (set(sensor_tool.PTC_READS) | set(sensor_tool.PTC_WRITES))


# --- writing ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("http", [False, True])
def test_every_write_needs_the_driver_stopped(http):
    with FakeHesai(http=http) as fake:
        for command, values in SETS.items():
            answer, status = run(fake, command, "--ip", A, *values, expect="refused")
            assert status == 1 and "--driver-stopped" in answer["message"]
        assert fake.ptc_sessions == 0 and fake.codes == [] and fake.queries == []  # nothing was sent at all


def test_set_dest_changes_only_the_destination_and_is_idempotent():
    with FakeHesai() as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", "--driver-stopped", expect="changes")
        assert status == 2 and answer["changed"] == ["dest.ip", "dest.data_port"] and fake.dest_ip == "127.0.0.9"
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, "--driver-stopped", expect="set")
        assert status == 0 and answer["verified"] is True and answer["answers_at"] == A and answer["reboot"] == "none"
        assert answer["before"]["dest"]["ip"] == "127.0.0.9" and answer["after"]["dest"] == {"ip": "127.0.0.77", "data_port": 2369, "gps_port": 10110}
        assert fake.payloads[0x20] == [bytes([127, 0, 0, 77]) + struct.pack(">HH", 2369, 10110)]  # the GPS port is kept
        assert answer["sessions"]["ptc"] == 1
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, "--driver-stopped", expect="unchanged")
        assert status == 0 and answer["changed"] == [] and fake.codes.count(0x20) == 1  # nothing sent the second time


def test_set_net_taken_live():
    with FakeHesai() as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--verify-timeout", "5", "--driver-stopped", expect="set")
        assert status == 0 and answer["changed"] == ["net.ip"] and answer["answers_at"] == B and answer["reboot"] == "none"
        assert answer["after"]["net"] == {"ip": B, "netmask": "255.0.0.0", "gateway": "127.0.0.254"} and answer["verified"] is True
        assert fake.payloads[0x21] == [bytes([127, 0, 50, 2, 255, 0, 0, 0, 127, 0, 0, 254]) + b"\x01\x00\x07"]  # the VLAN is kept
        assert 0x10 not in fake.codes
        run(fake, "set-net", "--ip", B, *NET, "--driver-stopped", expect="unchanged")
        assert fake.codes.count(0x21) == 1


@pytest.mark.parametrize("http", [False, True])
def test_set_net_on_a_sensor_that_moves_without_answering_is_set(http):
    """The lab PandarXT-32 (9 Dec 2026): 0x21 gets no answer, the sensor is at the new address at once."""
    with FakeHesai(http=http, mute_on_move=True) as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--verify-timeout", "5", "--driver-stopped", expect="set")
        assert status == 0 and answer["answers_at"] == B and fake.ip == B and answer["reboot"] == "none"
        assert 0x10 not in fake.codes and fake.codes.count(0x21) == 1
        assert any("ended the PTC session" in w for w in answer["warnings"])
        run(fake, "set-net", "--ip", B, *NET, "--driver-stopped", expect="unchanged")


def test_a_cut_session_without_a_new_address_stays_unverified():
    with FakeHesai(vanish=0x21) as fake:
        run(fake, "set-net", "--ip", A, "--new-ip", A, "--netmask", "255.255.0.0", "--gateway", "127.0.0.254",
            "--verify-timeout", "1", "--driver-stopped", expect="unverified")


def test_set_net_restarts_a_sensor_that_does_not_take_the_address_live():
    with FakeHesai(live=False) as fake:
        answer, _ = run(fake, "set-net", "--ip", A, *NET, "--verify-timeout", "5", "--driver-stopped", expect="set")
        assert answer["reboot"] == "sent" and answer["answers_at"] == B and fake.codes.count(0x10) == 1 and fake.ip == B


def test_set_net_without_the_restart_is_unverified():
    with FakeHesai(live=False) as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--no-reboot", "--verify-timeout", "5", "--driver-stopped", expect="unverified")
        assert status == 5 and answer["reboot"] == "needed" and answer["answers_at"] == A and answer["verified"] is False
        assert 0x10 not in fake.codes


def test_set_net_of_the_netmask_alone_stays_in_one_session():
    with FakeHesai() as fake:
        answer, _ = run(fake, "set-net", "--ip", A, "--new-ip", A, "--netmask", "255.255.0.0", "--gateway", "127.0.0.254",
                        "--driver-stopped", expect="set")
        assert answer["changed"] == ["net.netmask"] and answer["sessions"]["ptc"] == 1 and fake.netmask == "255.255.0.0"


def test_a_sensor_that_vanishes_after_the_change_is_unverified():
    with FakeHesai(vanish=0x21) as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--verify-timeout", "1", "--driver-stopped", expect="unverified")
        assert status == 5 and answer["answers_at"] is None and "neither address" in answer["message"]


def test_another_sensor_at_the_new_address_fails():
    with FakeHesai() as fake:
        original = fake._inventory

        def other():
            return original() if fake.ip == A else original().replace(b"XT0000000000001", b"XT9999999999999")
        fake._inventory = other
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--verify-timeout", "3", "--driver-stopped", expect="failed")
        assert status == 1 and "another sensor" in answer["message"]


def test_an_address_the_host_could_not_reach_is_refused_before_anything_is_sent():
    with FakeHesai() as fake:
        for values in (["--new-ip", "10.99.99.9", "--netmask", "255.255.255.0", "--gateway", "0.0.0.0"],  # no host address in that network
                       ["--new-ip", "127.255.255.255", "--netmask", "255.0.0.0", "--gateway", "0.0.0.0"],  # the broadcast address
                       ["--new-ip", B, "--netmask", "255.0.0.0", "--gateway", "10.0.0.1"]):  # a gateway outside the network
            answer, status = run(fake, "set-net", "--ip", A, *values, "--driver-stopped", expect="refused")
            assert status == 1
            run(fake, "set-net", "--ip", A, *values, "--dry-run", "--driver-stopped", expect="refused")
        assert writes(fake) == ([], []) and fake.ip == A


def test_a_refused_write_is_failed():
    with FakeHesai(refuse={0x21: 1}) as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--driver-stopped", expect="failed")
        assert status == 1 and "0x21" in answer["message"] and "invalid input parameter" in answer["message"]


def test_a_write_the_sensor_does_not_take_is_unverified():
    with FakeHesai(deaf=(0x20,)) as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, "--verify-timeout", "0.3", "--driver-stopped", expect="unverified")
        assert status == 5 and answer["answers_at"] == A and answer["verified"] is False and "dest.ip" in answer["message"]


@pytest.mark.parametrize("extended", [False, True])
def test_set_ptp_over_ptc(extended):
    with FakeHesai(extended_ptp=extended) as fake:
        fake.intervals = (0, -3, -1)
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="set")
        assert status == 0 and answer["changed"] == ["ptp.clock_source", "ptp.transport", "ptp.domain"] and answer["unsupported"] == []
        assert answer["before"]["ptp"]["clock_source"] == "gps"  # the clock source before, for the caller's record
        assert answer["after"]["ptp"] == {"clock_source": "ptp", "profile": "1588v2", "transport": "L2", "domain": 3, "status": "slave"}
        assert fake.payloads[0x1F] == [b"\x01"]
        # profile 0, domain 3, network 1 (L2), the sensor's own intervals kept, the reserved byte where the sensor has one
        assert fake.payloads[0x24] == [struct.pack(">BBBbbb", 0, 3, 1, 0, -3, -1) + (b"\0" if extended else b"")]
        assert answer["sessions"]["ptc"] == 1
        run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="unchanged")
        assert fake.codes.count(0x24) == 1 and fake.codes.count(0x1F) == 1


def test_peer_to_peer_delay_is_said_and_the_rest_is_set():
    with FakeHesai() as fake:
        values = [word if word != "E2E" else "P2P" for word in PTP]
        answer, status = run(fake, "set-ptp", "--ip", A, *values, "--driver-stopped", expect="set")
        assert status == 0 and [u["setting"] for u in answer["unsupported"]] == ["ptp.delay_mechanism"] and fake.clock_source == 1


def test_a_sensor_without_a_readable_ptp_configuration_gets_the_clock_source_only():
    with FakeHesai(no_ptp_config=True) as fake:
        answer, _ = run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="set")
        assert answer["changed"] == ["ptp.clock_source"] and [u["setting"] for u in answer["unsupported"]] == ["ptp.transport", "ptp.domain"]
        assert 0x24 not in fake.codes and answer["warnings"]


# --- the XT32 class: HTTP first ------------------------------------------------------------------------


def test_an_http_sensor_is_read_over_http_alone_with_the_driver_running():
    with FakeHesai(http=True) as fake:
        answer, _ = run(fake, "probe", "--ip", A, expect="reported")
        assert answer["identity"] == {"vendor": "hesai", "model": "XT32M2X", "serial": "XT0000000000001", "mac": "ec:9f:0d:a1:28:01", "firmware": "2.1.7"}
        answer, _ = run(fake, "get-net", "--ip", A, expect="reported")
        state = answer["after"]
        assert state["channel"] == "http" and state["net"] == {"ip": A, "netmask": None, "gateway": None}
        assert state["dest"] == {"ip": "127.0.0.9", "data_port": 2368, "gps_port": 10110}
        assert state["ptp"]["clock_source"] == "gps" and state["ptp"]["status"] == "Free Run" and state["ptp"]["transport"] == "UDPv4"
        assert "ClockSource" in state["http_keys"] and any("net.netmask" in w for w in answer["warnings"])
        for command in ("set-dest", "set-ptp", "set-time"):  # their dry runs need no PTC session either
            run(fake, command, "--ip", A, *SETS[command], "--dry-run", expect="changes")
        assert fake.ptc_sessions == 0 and answer["sessions"]["ptc"] == 0
        assert fake.queries and all(query.startswith("action=get&object=") for query in fake.queries)


def test_an_http_sensor_with_the_driver_stopped_gets_one_ptc_session_for_netmask_and_gateway():
    with FakeHesai(http=True) as fake:
        answer, _ = run(fake, "get-net", "--ip", A, "--driver-stopped", expect="reported")
        assert answer["after"]["channel"] == "http+ptc" and answer["after"]["net"] == {"ip": A, "netmask": "255.0.0.0", "gateway": "127.0.0.254"}
        assert fake.ptc_sessions == 1 and fake.codes == [0x08]
        run(fake, "get-net", "--ip", A, "--driver-stopped", "--channel", "http", expect="reported")
        assert fake.ptc_sessions == 1  # --channel http: never a PTC session


def test_set_ptp_on_an_http_sensor_is_http_only():
    with FakeHesai(http=True) as fake:
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="set")
        assert status == 0 and answer["changed"] == ["ptp.clock_source", "ptp.transport", "ptp.domain"]
        assert answer["before"]["ptp"]["clock_source"] == "gps" and answer["after"]["ptp"]["clock_source"] == "ptp"
        assert fake.ptc_sessions == 0 and fake.codes == []
        assert [q for q in fake.queries if "action=set" in q] == [
            "action=set&object=lidar&key=clock_source&value=1",
            "action=set&object=lidar&key=ptp_configuration&value={%22Profile%22:0,%22Domain%22:3,%22Network%22:1,"
            "%22LogAnnounceInterval%22:1,%22LogSyncInterval%22:1,%22LogMinDelayReqInterval%22:0,%22tsn_switch%22:0}"]
        assert (fake.clock_source, fake.domain, fake.network) == (1, 3, 1)
        run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="unchanged")
        assert len([q for q in fake.queries if "action=set" in q]) == 2


def test_an_http_sensor_that_does_not_show_its_ptp_configuration_gets_the_clock_source_only():
    with FakeHesai(http=True, http_ptp=False) as fake:
        answer, _ = run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="set")
        assert answer["changed"] == ["ptp.clock_source"] and [u["setting"] for u in answer["unsupported"]] == ["ptp.transport", "ptp.domain"]
        assert [q for q in fake.queries if "action=set" in q] == ["action=set&object=lidar&key=clock_source&value=1"]


def test_an_http_write_the_sensor_does_not_take_is_unverified():
    with FakeHesai(http=True, deaf=("http:clock_source",)) as fake:
        fake.network, fake.domain = 1, 3
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, "--verify-timeout", "0.3", "--driver-stopped", expect="unverified")
        assert status == 5 and answer["answers_at"] == A


def test_set_dest_on_an_http_sensor_uses_one_ptc_session():
    with FakeHesai(http=True) as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, "--driver-stopped", expect="set")
        assert fake.ptc_sessions == 1 and answer["sessions"]["ptc"] == 1 and fake.dest_ip == "127.0.0.77"
        assert not [q for q in fake.queries if "action=set" in q]  # no HTTP key for the destination is known: none is tried
        run(fake, "set-dest", "--ip", A, *DEST, "--driver-stopped", expect="unchanged")
        assert fake.ptc_sessions == 1  # already right by HTTP: no PTC session at all


def test_set_dest_dry_run_needs_ptc_when_http_does_not_show_the_destination():
    with FakeHesai(http=True, http_dest=False) as fake:
        run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", expect="refused")
        run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", "--driver-stopped", expect="changes")
        assert fake.ptc_sessions == 1


@pytest.mark.parametrize("live", [True, False])
def test_set_net_on_an_http_sensor_uses_one_ptc_session(live):
    with FakeHesai(http=True, live=live) as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--verify-timeout", "5", "--driver-stopped", expect="set")
        assert status == 0 and answer["answers_at"] == B and fake.ip == B
        assert fake.ptc_sessions == 1 and answer["sessions"]["ptc"] == 1  # also when it had to be restarted
        assert answer["reboot"] == ("none" if live else "sent")
        assert not [q for q in fake.queries if "action=set" in q]
        assert answer["after"]["net"]["ip"] == B and answer["after"]["channel"] == "http+ptc"


def test_a_model_known_to_answer_http_is_never_read_over_ptc_instead():
    """An XT32 whose web server does not answer is "no answer", not a reason for a PTC session."""
    with FakeHesai(http=False) as fake:
        for command, values in (("probe", []), ("get-net", []), ("set-ptp", PTP), ("set-time", SETS["set-time"])):
            run(fake, command, "--ip", A, "--model", "PandarXT-32", *values, "--driver-stopped", expect="no-answer")
        run(fake, "probe", "--ip", A, "--model", "PandarXT-32", "--driver-stopped", "--channel", "ptc", expect="refused")
        assert fake.ptc_sessions == 0 and fake.codes == []
        run(fake, "probe", "--ip", A, "--model", "AT128E2X", "--driver-stopped", expect="reported")  # any other model: PTC


def test_ptp_settings_the_sensor_does_not_show_are_unsupported():
    with FakeHesai(http=True, http_ptp=False, http_clock=False) as fake:
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="unsupported")
        assert status == 3 and answer["unsupported"][0]["setting"] == "ptp" and answer["changed"] == []
        assert not [q for q in fake.queries if "action=set" in q] and fake.ptc_sessions == 0


def test_channel_http_refuses_what_needs_ptc():
    with FakeHesai(http=True) as fake:
        for command in ("set-net", "set-dest"):
            answer, _ = run(fake, command, "--ip", A, *SETS[command], "--driver-stopped", "--channel", "http", expect="refused")
        assert fake.ptc_sessions == 0


# --- set-time: the clock source alone ------------------------------------------------------------------
#
# A command beside interface version 1: the same answer, the same rules. `SETS` has it too, so the
# tests above of "reads and dry runs send no write" and "every write needs --driver-stopped" cover it.

SET = "action=set&object=lidar&key="


def http_writes(fake):
    return [query for query in fake.queries if "action=set" in query]


def ptp_settings(fake):
    return fake.profile, fake.domain, fake.network, fake.intervals


def test_set_time_over_ptc_sets_the_clock_source_both_ways_and_is_idempotent():
    with FakeHesai() as fake:
        fake.domain, fake.network, fake.intervals = 5, 1, (0, -3, -1)
        kept = ptp_settings(fake)
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--driver-stopped", expect="set")
        assert status == 0 and answer["changed"] == ["ptp.clock_source"] and answer["wanted"] == {"ptp": {"clock_source": "ptp"}}
        assert answer["before"]["ptp"]["clock_source"] == "gps" and answer["after"]["ptp"]["clock_source"] == "ptp"
        assert answer["verified"] is True and answer["answers_at"] == A and answer["reboot"] == "none" and answer["unsupported"] == []
        assert answer["identity"]["serial"] == "XT0000000000001" and answer["after"]["channel"] == "ptc" and answer["warnings"] == []
        assert fake.clock_source == 1 and fake.payloads[0x1F] == [b"\x01"] and answer["sessions"]["ptc"] == 1
        run(fake, "set-time", "--ip", A, "--source", "ptp", "--driver-stopped", expect="unchanged")
        assert fake.codes.count(0x1F) == 1  # nothing sent the second time
        answer, status = run(fake, "set-time", "--ip", A, "--source", "gps", "--driver-stopped", expect="set")  # and back
        assert status == 0 and answer["changed"] == ["ptp.clock_source"] and answer["sessions"]["ptc"] == 1
        assert answer["before"]["ptp"]["clock_source"] == "ptp" and answer["after"]["ptp"]["clock_source"] == "gps"
        assert fake.clock_source == 0 and fake.payloads[0x1F] == [b"\x01", b"\x00"]
        answer, status = run(fake, "set-time", "--ip", A, "--source", "gps", "--driver-stopped", expect="unchanged")
        assert status == 0 and answer["changed"] == [] and answer["verified"] is True and fake.codes.count(0x1F) == 2
        # only the clock source: the PTP configuration is never written, and is as it was
        assert writes(fake) == ([0x1F, 0x1F], []) and ptp_settings(fake) == kept and fake.queries == []
        assert fake.max_open == 1


def test_set_time_over_http_sets_the_clock_source_both_ways_and_is_idempotent():
    with FakeHesai(http=True) as fake:
        fake.domain, fake.network, fake.intervals = 5, 1, (0, -3, -1)
        kept = ptp_settings(fake)
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--driver-stopped", expect="set")
        assert status == 0 and answer["changed"] == ["ptp.clock_source"] and answer["wanted"] == {"ptp": {"clock_source": "ptp"}}
        assert answer["before"]["ptp"]["clock_source"] == "gps" and answer["after"]["ptp"]["clock_source"] == "ptp"
        assert answer["verified"] is True and answer["answers_at"] == A and answer["after"]["channel"] == "http"
        assert answer["identity"]["model"] == "XT32M2X" and fake.clock_source == 1
        assert http_writes(fake) == [SET + "clock_source&value=1"]
        run(fake, "set-time", "--ip", A, "--source", "ptp", "--driver-stopped", expect="unchanged")
        assert len(http_writes(fake)) == 1  # nothing sent the second time
        answer, status = run(fake, "set-time", "--ip", A, "--source", "gps", "--driver-stopped", expect="set")  # and back
        assert status == 0 and answer["changed"] == ["ptp.clock_source"]
        assert answer["before"]["ptp"]["clock_source"] == "ptp" and answer["after"]["ptp"]["clock_source"] == "gps"
        assert fake.clock_source == 0 and http_writes(fake) == [SET + "clock_source&value=1", SET + "clock_source&value=0"]
        answer, status = run(fake, "set-time", "--ip", A, "--source", "gps", "--driver-stopped", expect="unchanged")
        assert status == 0 and answer["changed"] == [] and len(http_writes(fake)) == 2
        # HTTP alone: never a PTC session, never ptp_configuration, and the PTP configuration is as it was
        assert fake.ptc_sessions == 0 and fake.codes == [] and answer["sessions"]["ptc"] == 0 and ptp_settings(fake) == kept


def test_set_time_undoes_the_clock_source_of_set_ptp_and_leaves_the_rest():
    for http in (False, True):
        with FakeHesai(http=http) as fake:
            answer, _ = run(fake, "set-ptp", "--ip", A, *PTP, "--driver-stopped", expect="set")
            before = answer["before"]["ptp"]["clock_source"]
            assert before == "gps" and fake.clock_source == 1
            answer, _ = run(fake, "set-time", "--ip", A, "--source", before, "--driver-stopped", expect="set")
            assert answer["after"]["ptp"]["clock_source"] == "gps" and fake.clock_source == 0
            assert (fake.profile, fake.domain, fake.network) == (0, 3, 1)  # what set-ptp set of PTP stays


@pytest.mark.parametrize("http", [False, True])
def test_set_time_dry_run_says_what_would_change_and_writes_nothing(http):
    with FakeHesai(http=http) as fake:
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--dry-run", "--driver-stopped", expect="changes")
        assert status == 2 and answer["changed"] == ["ptp.clock_source"] and answer["before"]["ptp"]["clock_source"] == "gps"
        assert answer["after"] is None and answer["verified"] is None
        answer, status = run(fake, "set-time", "--ip", A, "--source", "gps", "--dry-run", "--driver-stopped", expect="unchanged")
        assert status == 0 and answer["changed"] == []
        assert writes(fake) == ([], []) and fake.clock_source == 0


@pytest.mark.parametrize("http", [False, True])
def test_set_time_without_the_driver_stopped_is_refused_and_nothing_is_sent(http):
    with FakeHesai(http=http) as fake:
        for source in ("gps", "ptp"):
            answer, status = run(fake, "set-time", "--ip", A, "--source", source, expect="refused")
            assert status == 1 and "--driver-stopped" in answer["message"] and answer["changed"] == []
        assert fake.ptc_sessions == 0 and fake.codes == [] and fake.queries == [] and fake.clock_source == 0
        assert answer["sessions"] == {"ptc": 0, "http": 0, "max_concurrent": 0}


def test_set_time_dry_run_over_ptc_needs_the_driver_stopped_and_over_http_does_not():
    with FakeHesai() as fake:
        answer, _ = run(fake, "set-time", "--ip", A, "--source", "ptp", "--dry-run", expect="refused")  # the read is a PTC session
        assert "--driver-stopped" in answer["message"] and fake.ptc_sessions == 0
    with FakeHesai(http=True) as fake:
        run(fake, "set-time", "--ip", A, "--source", "ptp", "--dry-run", expect="changes")
        assert fake.ptc_sessions == 0 and writes(fake) == ([], [])


def test_set_time_on_a_sensor_that_shows_no_clock_source_is_unsupported():
    with FakeHesai(http=True, http_clock=False) as fake:
        for flags in ((), ("--dry-run",)):
            answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", *flags, "--driver-stopped", expect="unsupported")
            assert status == 3 and answer["changed"] == [] and [u["setting"] for u in answer["unsupported"]] == ["ptp.clock_source"]
            assert answer["before"]["ptp"]["clock_source"] is None and answer["wanted"] is None
        assert http_writes(fake) == [] and fake.ptc_sessions == 0 and fake.clock_source == 0


def test_set_time_that_the_sensor_does_not_take_is_unverified():
    with FakeHesai(deaf=(0x1F,)) as fake:
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--verify-timeout", "0.3", "--driver-stopped", expect="unverified")
        assert status == 5 and answer["verified"] is False and answer["answers_at"] == A and "ptp.clock_source" in answer["message"]
        assert answer["after"]["ptp"]["clock_source"] == "gps" and fake.codes.count(0x1F) == 1 and answer["sessions"]["ptc"] == 1
    with FakeHesai(http=True, deaf=("http:clock_source",)) as fake:
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--verify-timeout", "0.3", "--driver-stopped", expect="unverified")
        assert status == 5 and answer["verified"] is False and answer["answers_at"] == A and "ptp.clock_source" in answer["message"]
        assert answer["after"]["ptp"]["clock_source"] == "gps" and len(http_writes(fake)) == 1 and fake.ptc_sessions == 0


def test_set_time_that_the_sensor_refuses_is_failed():
    with FakeHesai(refuse={0x1F: 1}) as fake:
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--driver-stopped", expect="failed")
        assert status == 1 and "0x1f" in answer["message"] and "invalid input parameter" in answer["message"] and fake.clock_source == 0
    with FakeHesai(http=True, http_refuse=("clock_source",)) as fake:
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--driver-stopped", expect="failed")
        assert status == 1 and "clock_source" in answer["message"] and fake.clock_source == 0 and fake.ptc_sessions == 0


def test_set_time_on_a_sensor_that_vanishes_after_the_write_is_unverified():
    with FakeHesai(vanish=0x1F) as fake:
        answer, status = run(fake, "set-time", "--ip", A, "--source", "ptp", "--verify-timeout", "0.3", "--driver-stopped", expect="unverified")
        assert status == 5 and fake.codes.count(0x1F) == 1


def test_set_time_uses_at_most_one_ptc_session_and_none_on_an_http_sensor():
    with FakeHesai() as fake:
        for source in ("ptp", "ptp", "gps"):
            answer, _ = run(fake, "set-time", "--ip", A, "--source", source, "--driver-stopped")
            assert answer["sessions"] == {"ptc": 1, "http": 1, "max_concurrent": 1}  # one HTTP try, refused; one PTC session
        assert fake.ptc_sessions == 3 and fake.max_open == 1
        answer, _ = run(fake, "set-time", "--ip", A, "--source", "ptp", "--driver-stopped", "--channel", "ptc", expect="set")
        assert answer["sessions"] == {"ptc": 1, "http": 0, "max_concurrent": 1}
    with FakeHesai(http=True) as fake:
        for source in ("ptp", "gps"):
            answer, _ = run(fake, "set-time", "--ip", A, "--source", source, "--driver-stopped", expect="set")
            assert answer["sessions"]["ptc"] == 0 and answer["sessions"]["max_concurrent"] == 0
        assert fake.ptc_sessions == 0


def test_set_time_warns_when_the_source_before_is_one_it_cannot_put_back():
    for http in (False, True):
        with FakeHesai(http=http) as fake:
            fake.clock_source = 2
            answer, _ = run(fake, "set-time", "--ip", A, "--source", "gps", "--dry-run", "--driver-stopped", expect="changes")
            assert answer["before"]["ptp"]["clock_source"] == "unknown(2)" and any("unknown(2)" in w for w in answer["warnings"])
            assert writes(fake) == ([], [])


def test_set_time_takes_only_gps_or_ptp_and_none_of_set_ptps_options():
    with FakeHesai(http=True) as fake:
        for words in (["--source", "ntp"], ["--source", "host"], [], ["--source", "ptp", "--domain", "3"],
                      ["--source", "ptp", "--transport", "L2"], ["--source", "gps", "--source-x", "1"]):
            answer, status = run(fake, "set-time", "--ip", A, *words, "--driver-stopped", expect="refused")
            assert status == 1 and answer["message"].startswith("usage:")
        assert fake.queries == [] and fake.ptc_sessions == 0


def test_set_time_is_beside_the_interface_and_the_never_send_table_is_as_it_was():
    assert "set-time" not in sensor_tool.COMMANDS and "set-time" not in sensor_tool.STEP and sensor_tool.INTERFACE == 1
    assert sensor_tool.SOURCES == {"gps": 0, "ptp": 1}
    assert sensor_tool.PTC_NEVER[0x25] == "factory reset" and sensor_tool.PTC_NEVER[0x83] == "firmware upgrade"
    assert 0x1F in sensor_tool.PTC_WRITES and 0x1F not in sensor_tool.PTC_NEVER


# --- the program ------------------------------------------------------------------------------------


def test_it_prints_one_json_object_also_for_a_usage_error():
    for argv in (["set-net", "--ip", "1.2.3.4"], ["probe", "--ip", "not-an-address"], ["format-disk"], [],
                 ["set-ptp", "--ip", "1.2.3.4", "--transport", "carrier-pigeon"], ["probe", "--ip", "1.2.3.4", "--help"],
                 ["set-time", "--ip", "1.2.3.4"], ["set-time", "--ip", "1.2.3.4", "--source", "ntp", "--driver-stopped"],
                 ["set-time", "--source", "gps"], ["set-time", "--ip", "1.2.3.4", "--source", "gps", "--domain", "3"]):
        done = subprocess.run([sys.executable, "-I", str(TOOL), *argv], capture_output=True, text=True, timeout=30)
        answer = json.loads(done.stdout)
        assert done.returncode == 1 and answer["outcome"] == "refused" and answer["exit_code"] == 1 and set(answer) == KEYS
        assert len(done.stdout.splitlines()) == 1 and answer["sessions"]["ptc"] == 0


def test_a_fault_of_the_tool_is_one_json_object_too(monkeypatch):
    with FakeHesai() as fake:
        monkeypatch.setitem(sensor_tool.HANDLERS, "probe", lambda _run: 1 / 0)
        answer, status = run(fake, "probe", "--ip", A, expect="failed")
        assert status == 1 and "ZeroDivisionError" in answer["message"]


def test_a_second_control_connection_is_refused_by_the_tool_itself():
    sessions = sensor_tool.Sessions(("ptc",), ("http",))
    sessions.opening("ptc")
    sessions.opening("http")  # HTTP is not a control session
    with pytest.raises(RuntimeError):
        sessions.opening("ptc")
    sessions.closed("ptc")
    sessions.opening("ptc")
    assert sessions.report() == {"ptc": 2, "http": 1, "max_concurrent": 1}
