"""Unit tier: recording playback (RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP,
RECORDING_METADATA) in docker/hesai_env.py: the variables, the render, the pcap check and the
angle-correction check, on tiny pcaps built here (docker/smoke/xt32_pcap.py)."""

from __future__ import annotations

import json
import os
import struct
from pathlib import Path

import pytest
import yaml

import hesai_env as h
import xt32_pcap

REC = h.RECORDINGS_DIR
BASE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "hesai-xt32",
        "RECORDING_FILE": REC + "xt32.pcap", "RECORDING_FORMAT": "pcap"}


def env(**kw):
    out = dict(BASE)
    for k, v in kw.items():
        if v is None:
            out.pop(k, None)
        else:
            out[k] = v
    return out


def refused(e) -> list[str]:
    with pytest.raises(h.Refused) as exc:
        h.parse(e)
    return exc.value.problems


def rendered(e) -> dict:
    s = h.parse(e)
    text, _ = h.render(s)
    return yaml.safe_load(text)["lidar"][0]


def inspected(name: str, model: str = "xt32", port: int = 2368) -> tuple[list[str], dict]:
    return h.inspect_recording(REC + name, port, h.lookup_model(model))


# ---------------------------------------------------------------- the variables


def test_recording_needs_no_sensor_ip():
    s = h.parse(BASE)
    assert s.sensor_ip is None
    assert (s.recording.file, s.recording.format, s.recording.loop, s.recording.metadata) == \
        (REC + "xt32.pcap", "pcap", True, None)


def test_sensor_ip_still_required_live():
    assert any(p.startswith("SENSOR_IP is not set") for p in
               refused({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32"}))


def test_sensor_ip_accepted_and_checked_with_a_recording():
    assert h.parse(env(SENSOR_IP="10.0.0.5")).sensor_ip == "10.0.0.5"
    assert any(p.startswith("SENSOR_IP=") for p in refused(env(SENSOR_IP="10.0.0")))


@pytest.mark.parametrize("value,loop", [("1", True), ("0", False)])
def test_loop(value, loop):
    assert h.parse(env(RECORDING_LOOP=value)).recording.loop is loop


@pytest.mark.parametrize("value", ["true", "2", "yes", " 1", "01"])
def test_bad_loop(value):
    assert any(p.startswith(f"RECORDING_LOOP={value!r} is not 1 or 0") for p in
               refused(env(RECORDING_LOOP=value)))


@pytest.mark.parametrize("value", ["pcap", "PCAP", "Pcap"])
def test_format_pcap_any_case(value):
    assert h.parse(env(RECORDING_FORMAT=value)).recording.format == "pcap"


def test_pcapng_format_refused_by_name():
    (problem,) = refused(env(RECORDING_FORMAT="pcapng"))
    assert "classic pcap only" in problem and "editcap -F pcap" in problem


@pytest.mark.parametrize("value", ["erf", "bag", "mcap", "pcap.gz"])
def test_other_formats_refused(value):
    (problem,) = refused(env(RECORDING_FORMAT=value))
    assert problem.startswith(f"RECORDING_FORMAT={value!r} is not a recording format")


def test_format_required_with_a_file():
    assert refused(env(RECORDING_FORMAT=None)) == ["RECORDING_FORMAT is not set; accepted with "
                                                   "RECORDING_FILE: pcap"]


@pytest.mark.parametrize("name,value", [("RECORDING_FORMAT", "pcap"), ("RECORDING_LOOP", "1"),
                                        ("RECORDING_METADATA", REC + "xt32.csv")])
def test_companions_refused_without_a_file(name, value):
    live = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32", "SENSOR_IP": "192.168.1.201",
            name: value}
    (problem,) = refused(live)
    assert problem.startswith(f"{name}=") and "without RECORDING_FILE" in problem


@pytest.mark.parametrize("name", ["RECORDING_FILE", "RECORDING_FORMAT", "RECORDING_LOOP",
                                  "RECORDING_METADATA"])
def test_empty_values_refused(name):
    problems = refused(env(**{name: ""}))
    assert any(p.startswith(f"{name} is set but empty") for p in problems)


@pytest.mark.parametrize("name", ["RECORDING_FILE", "RECORDING_METADATA"])
@pytest.mark.parametrize("value", [
    "xt32.pcap", "/tmp/xt32.pcap", "/var/lib/metrolla/recordings", "/var/lib/metrolla/recordings/",
    "/var/lib/metrolla/recordings/../x.pcap", "/var/lib/metrolla/recordings/./x.pcap",
    "/var/lib/metrolla/recordings/a b.pcap", "/var/lib/metrolla/recordings//x.pcap",
    "/var/lib/metrolla/recordings/x.pcap/", "/var/lib/metrolla/recordingsx/x.pcap",
    "/var/lib/metrolla/recordings/" + "a" * 230 + ".pcap",
])
def test_path_rules(name, value):
    problems = refused(env(**{name: value}))
    assert any(p.startswith(name) for p in problems), problems


@pytest.mark.parametrize("value", ["host", "HOST"])
def test_host_time_refused_with_a_recording(value):
    (problem,) = refused(env(TIME_MODE=value))
    assert "as fast as it can" in problem


@pytest.mark.parametrize("value", ["sensor", "ptp", "gps", "ntp"])
def test_sensor_time_modes_accepted_with_a_recording(value):
    assert h.parse(env(TIME_MODE=value)).time_mode == value


def test_jt128_recording_needs_the_sensors_correction():
    (problem,) = refused(env(LIDAR_MODEL="jt128"))
    assert problem.startswith("RECORDING_METADATA is not set; LIDAR_MODEL='jt128' has no angle-correction")
    assert h.parse(env(LIDAR_MODEL="jt128", RECORDING_METADATA=REC + "jt128.csv")).recording.metadata


@pytest.mark.parametrize("name,hint", [("RECORDING_FIEL", "RECORDING_FILE"),
                                       ("RECORDING_STAMPS", "TIME_MODE"),
                                       ("RECORDING_CORRECTION", "RECORDING_METADATA"),
                                       ("RECORDING_LOOPS", "RECORDING_LOOP"),
                                       ("RECORDING_PATH", "RECORDING_FILE")])
def test_recording_typos_refused_with_a_hint(name, hint):
    problems = refused(env(**{name: "1"}))
    assert any(p.startswith(f"{name} is not a variable") and f"did you mean {hint}?" in p
               for p in problems), problems


def test_every_problem_at_once():
    problems = refused(env(RECORDING_FORMAT="pcapng", RECORDING_LOOP="yes", TIME_MODE="host",
                           RECORDING_METADATA="x.csv"))
    assert [p.split("=")[0] for p in problems] == ["TIME_MODE", "RECORDING_FORMAT", "RECORDING_LOOP",
                                                   "RECORDING_METADATA"]


# ---------------------------------------------------------------- the render


def test_render_reads_the_file_and_contacts_nothing(needs_sdk):
    d = rendered(env(RECORDING_LOOP="0"))
    drv = d["driver"]
    assert drv["source_type"] == 2
    assert drv["pcap_type"] == {
        "pcap_path": REC + "xt32.pcap",
        "correction_file_path": h.SDK_DIR + "/correction/angle_correction/PandarXT_Angle Correction File.csv",
        "firetimes_path": h.SDK_DIR + "/correction/firetime_correction/PandarXT-32_Firetime Correction File.csv",
        "pcap_play_synchronization": True,
        "pcap_play_in_loop": False,
    }
    assert drv["lidar_udp_type"]["device_ip_address"] == ""


def test_metadata_replaces_the_generic_correction_only(needs_sdk):
    pcap = rendered(env(RECORDING_METADATA=REC + "xt32.csv"))["driver"]["pcap_type"]
    assert pcap["correction_file_path"] == REC + "xt32.csv"
    assert pcap["firetimes_path"].endswith("PandarXT-32_Firetime Correction File.csv")
    assert pcap["pcap_play_in_loop"] is True


def test_same_topic_frame_and_namespace_as_live(needs_sdk):
    common = dict(SENSOR_ID="east", FRAME_ID="hesai_east", POINTCLOUD_TOPIC="points", SENSOR_IP="192.168.1.201")
    live = {k: v for k, v in env(**common).items() if not k.startswith("RECORDING_")}
    s_live, s_rec = h.parse(live), h.parse(env(**common))
    assert h.node_argv(s_live) + ["-p", "metrolla_recording:=true"] == h.node_argv(s_rec)
    assert rendered(live)["ros"] == rendered(env(**common))["ros"]
    rec_driver, live_driver = rendered(env(**common))["driver"], rendered(live)["driver"]
    differs = {k for k in rec_driver if rec_driver[k] != live_driver[k]}
    assert differs == {"source_type", "pcap_type"}


def test_every_model_renders_in_recording_mode(needs_sdk):
    for model in h.MODELS.values():
        e = env(LIDAR_MODEL=model.config)
        if model.key in h.NEEDS_METADATA:
            e["RECORDING_METADATA"] = REC + "unit.csv"
        text, files = h.render(h.parse(e))
        drv = yaml.safe_load(text)["lidar"][0]["driver"]
        assert drv["source_type"] == 2 and drv["pcap_type"]["pcap_path"] == REC + "xt32.pcap"
        assert drv["pcap_type"]["correction_file_path"], model.config
        assert not h.missing_files(files)
        assert "# RECORDING_FILE " in text


# ---------------------------------------------------------------- the pcap check


def test_fixture_files_are_deterministic(tmp_path, recordings_dir):
    xt32_pcap.write_fixtures(tmp_path)
    for name in xt32_pcap.FIXTURES:
        assert (tmp_path / name).read_bytes() == (recordings_dir / name).read_bytes(), name


def test_a_good_recording(recordings):
    problems, facts = inspected("xt32.pcap")
    assert problems == []
    assert facts["hesai_protocols"] == {"6.1 (32 channels, 8 blocks)": 30}
    assert facts["udp_packets_to_data_port"] == 30 and facts["records"] == 30
    assert facts["scanned_whole_file"] and facts["cut_short_at"] is None


def test_vlan_tagged_ipv4_is_read(recordings):
    assert inspected("xt32-vlan.pcap")[0] == []


@pytest.mark.parametrize("name,needle", [
    ("xt32.pcapng", "is a pcapng file; the driver reads classic pcap only. Convert on the host: editcap -F pcap"),
    ("xt32-ns.pcap", "is a nanosecond-resolution pcap file"),
    ("xt32-sll.pcap", "has link type 113"),
    ("xt32-cut.pcap", "ends with a record cut short at byte"),
    ("xt32-two-sensors.pcap", "also holds Hesai point-cloud packets to other UDP ports"),
])
def test_refused_files(recordings, name, needle):
    (problem,) = inspected(name)[0]
    assert problem.startswith(f"RECORDING_FILE='{REC}{name}'") and needle in problem


def test_wrong_data_port_names_the_ports_in_the_file(recordings):
    (problem,) = inspected("xt32-2369.pcap")[0]
    assert "has no UDP packet to DATA_PORT 2368" in problem
    assert "the UDP destination ports it holds: 2369 (30 packets)" in problem
    assert inspected("xt32-2369.pcap", port=2369)[0] == []


def write(directory: Path, name: str, data: bytes) -> str:
    (directory / name).write_bytes(data)
    return REC + name


def pcap_of(frames: list[bytes], magic: bytes = b"\xd4\xc3\xb2\xa1", linktype: int = 1,
            lengths: list[tuple[int, int]] | None = None) -> bytes:
    out = magic + struct.pack("<HHiIII", 2, 4, 0, 0, 65535, linktype)
    for i, f in enumerate(frames):
        incl, orig = lengths[i] if lengths else (len(f), len(f))
        out += struct.pack("<IIII", 1, i, incl, orig) + f[:incl]
    return out


def xt_payload(i: int = 0) -> bytes:
    stream = xt32_pcap.fake_xt32.stream()
    for _ in range(i):
        next(stream)
    return next(stream)


@pytest.fixture
def tmp_recordings(monkeypatch, tmp_path):
    monkeypatch.setattr(h, "RECORDINGS_FS_ROOT", str(tmp_path) + "/")
    return tmp_path


def test_ports_named_most_common_first(tmp_recordings):
    frames = [xt32_pcap.frame(b"x" * 20, 5000, i) for i in range(3)] + \
             [xt32_pcap.frame(b"x" * 20, 6000, i) for i in range(5)]
    path = write(tmp_recordings, "p.pcap", pcap_of(frames))
    (problem,) = h.inspect_recording(path, 2368, h.lookup_model("xt32"))[0]
    assert "ports it holds: 6000 (5 packets), 5000 (3 packets)" in problem


@pytest.mark.parametrize("magic,needle", [
    (b"\xa1\xb2\xc3\xd4", "is a big-endian pcap file"),
    (b"\xa1\xb2\x3c\x4d", "is a big-endian pcap file"),
    (b"\x34\xcd\xb2\xa1", "is a modified (Kuznetzov) pcap file"),
    (b"PK\x03\x04", "is not a pcap file (it starts 50 4b 03 04)"),
])
def test_other_magics(tmp_recordings, magic, needle):
    path = write(tmp_recordings, "m.pcap", pcap_of([xt32_pcap.frame(xt_payload(), 2368, 0)], magic=magic))
    (problem,) = h.inspect_recording(path, 2368, h.lookup_model("xt32"))[0]
    assert needle in problem


def test_big_endian_from_the_writer(tmp_recordings):
    xt32_pcap.write_pcap(tmp_recordings / "be.pcap", 3, fmt="pcap-be")
    (problem,) = h.inspect_recording(REC + "be.pcap", 2368, h.lookup_model("xt32"))[0]
    assert "big-endian" in problem


@pytest.mark.parametrize("data,needle", [(b"", "is not a pcap file (it starts empty)"),
                                         (b"\xd4\xc3\xb2\xa1\x02\x00", "is shorter than a pcap header")])
def test_empty_and_short(tmp_recordings, data, needle):
    path = write(tmp_recordings, "s.pcap", data)
    assert needle in h.inspect_recording(path, 2368, h.lookup_model("xt32"))[0][0]


def test_missing_directory_link_and_unreadable(tmp_recordings, tmp_path_factory):
    model = h.lookup_model("xt32")
    assert "does not exist" in h.inspect_recording(REC + "none.pcap", 2368, model)[0][0]
    (tmp_recordings / "dir.pcap").mkdir()
    assert "is not a regular file" in h.inspect_recording(REC + "dir.pcap", 2368, model)[0][0]
    outside = tmp_path_factory.mktemp("outside") / "x.pcap"
    xt32_pcap.write_pcap(outside, 3)
    (tmp_recordings / "link.pcap").symlink_to(outside)
    assert "is a link out of" in h.inspect_recording(REC + "link.pcap", 2368, model)[0][0]
    xt32_pcap.write_pcap(tmp_recordings / "inside.pcap", 3)
    (tmp_recordings / "link2.pcap").symlink_to(tmp_recordings / "inside.pcap")
    assert h.inspect_recording(REC + "link2.pcap", 2368, model)[0] == []
    if os.getuid() != 0:
        (tmp_recordings / "inside.pcap").chmod(0)
        assert "cannot be read" in h.inspect_recording(REC + "inside.pcap", 2368, model)[0][0]


def test_cut_short_by_the_snap_length(tmp_recordings):
    frames = [xt32_pcap.frame(xt_payload(i), 2368, i) for i in range(4)]
    lengths = [(200, len(f)) for f in frames]
    path = write(tmp_recordings, "snap.pcap", pcap_of(frames, lengths=lengths))
    problems = h.inspect_recording(path, 2368, h.lookup_model("xt32"))[0]
    assert any("4 of 4 packets to DATA_PORT 2368 were captured cut short" in p and "tcpdump -s 0" in p
               for p in problems)


def test_ip_options_and_fragments_and_vlan_ipv6(tmp_recordings):
    good = xt32_pcap.frame(xt_payload(), 2368, 0)
    ip = bytearray(good[14:34])
    ip[0] = 0x46  # 24-byte header: four bytes of options
    ip[2:4] = struct.pack("!H", len(good) - 14 + 4)
    options = good[:14] + bytes(ip) + b"\x01\x01\x01\x01" + good[34:]
    frag = bytearray(good)
    frag[20:22] = struct.pack("!H", 0x2000)  # more fragments
    v6 = good[:12] + b"\x81\x00\x00\x07\x86\xdd" + struct.pack("!IHBB", 0x60000000, len(good) - 34, 17, 64) \
        + b"\0" * 32 + good[34:]
    path = write(tmp_recordings, "odd.pcap", pcap_of([options, bytes(frag), v6, good]))
    problems = h.inspect_recording(path, 2368, h.lookup_model("xt32"))[0]
    text = "\n".join(problems)
    assert "1 packets to DATA_PORT 2368 are IP fragments" in text
    assert "use IPv4 options (header 24 bytes)" in text
    assert "use IPv6 in a VLAN tag" in text


def test_ipv6_untagged_is_read(tmp_recordings):
    good = xt32_pcap.frame(xt_payload(), 2368, 0)
    v6 = good[:12] + b"\x86\xdd" + struct.pack("!IHBB", 0x60000000, len(good) - 34, 17, 64) + \
        b"\0" * 32 + good[34:]
    path = write(tmp_recordings, "v6.pcap", pcap_of([v6]))
    problems, facts = h.inspect_recording(path, 2368, h.lookup_model("xt32"))
    assert problems == [] and facts["hesai_protocols"] == {"6.1 (32 channels, 8 blocks)": 1}


def test_records_the_sdk_skips(tmp_recordings):
    big = xt32_pcap.frame(b"\xee\xff\x06\x01" + b"\0" * 3200, 2368, 0)
    path = write(tmp_recordings, "big.pcap", pcap_of([big, xt32_pcap.frame(xt_payload(), 2368, 1)]))
    problems, facts = h.inspect_recording(path, 2368, h.lookup_model("xt32"))
    assert problems == [] and facts["udp_packets_to_data_port"] == 1 and facts["records"] == 2


def test_not_hesai_data(tmp_recordings):
    path = write(tmp_recordings, "dns.pcap", pcap_of([xt32_pcap.frame(b"hello world", 2368, 0)]))
    (problem,) = h.inspect_recording(path, 2368, h.lookup_model("xt32"))[0]
    assert "none of them a Hesai point-cloud packet" in problem


def test_other_udp_traffic_is_fine(tmp_recordings):
    frames = [xt32_pcap.frame(b"ptp" * 10, 319, 0), xt32_pcap.frame(xt_payload(), 2368, 1)]
    path = write(tmp_recordings, "mix.pcap", pcap_of(frames))
    assert h.inspect_recording(path, 2368, h.lookup_model("xt32"))[0] == []


@pytest.mark.parametrize("model,ok", [("xt32", True), ("xt16", False), ("xt32m2x", False),
                                      ("at128e2x", False), ("ot128", False), ("jt128", True),
                                      ("et25", True)])
def test_protocol_must_match_the_model(recordings, model, ok):
    problems = inspected("xt32.pcap", model=model)[0]
    if ok:
        assert problems == []
    else:
        (problem,) = problems
        assert "holds Hesai packets of protocol 6.1 (32 channels, 8 blocks)" in problem
        assert "accepted: the LIDAR_MODEL of the sensor that made the recording" in problem


def test_protocol_without_a_decoder(tmp_recordings):
    payload = b"\xee\xff\x05\x01" + b"\0" * 600
    path = write(tmp_recordings, "five.pcap", pcap_of([xt32_pcap.frame(payload, 2368, 0)]))
    (problem,) = h.inspect_recording(path, 2368, h.lookup_model("et25"))[0]
    assert "protocol 5.1" in problem and "no decoder" in problem


@pytest.mark.parametrize("size,proto", [(1262, "Pandar40"), (1194, "Pandar64"), (1388, "Pandar64")])
def test_pandar40_and_64_by_size(size, proto):
    assert h.hesai_protocol(b"\0" * size) == proto


def test_scan_is_bounded_and_the_rest_is_walked(tmp_recordings):
    xt32_pcap.write_pcap(tmp_recordings / "long.pcap", 2000)
    problems, facts = h.inspect_recording(REC + "long.pcap", 2368, h.lookup_model("xt32"), limit=11000)
    assert problems == []
    assert not facts["scanned_whole_file"] and facts["scanned_packets"] == 10
    assert facts["records"] == 2000
    xt32_pcap.write_pcap(tmp_recordings / "long-2369.pcap", 2000, port=2369)
    (problem,) = h.inspect_recording(REC + "long-2369.pcap", 2368, h.lookup_model("xt32"), limit=11000)[0]
    assert "in its first 0 MiB (10 packets read)" in problem
    xt32_pcap.write_pcap(tmp_recordings / "long-cut.pcap", 2000, cut=True)
    (problem,) = h.inspect_recording(REC + "long-cut.pcap", 2368, h.lookup_model("xt32"), limit=11000)[0]
    assert "ends with a record cut short" in problem


# ---------------------------------------------------------------- the angle-correction check


def test_correction_formats_cover_every_model():
    assert set(h.CORRECTION_FORMATS) == set(h.MODEL_PROTOCOLS) == {m.config for m in h.MODELS.values()}


def test_the_images_own_corrections_pass_their_check(needs_sdk):
    """Pins CORRECTION_FORMATS (channels, binary headers and sizes) to the SDK's generic files."""
    for model in h.MODELS.values():
        live = h.model_calibration(h.read_model_config(model), h.SDK_DIR)["correction_file_path"]
        if model.key in h.NEEDS_METADATA:
            assert live == ""
            continue
        facts, why = h.correction_facts(model, Path(live).read_bytes())
        assert why is None, (model.config, why)


def check_correction(directory: Path, data: bytes, model: str = "xt32"):
    path = write(directory, "c.csv", data)
    return h.inspect_correction(path, h.lookup_model(model))


def test_csv_variants(tmp_recordings):
    ok = xt32_pcap.correction_csv(32)
    assert check_correction(tmp_recordings, ok)[1] == {"format": "csv", "channels": 32}
    assert check_correction(tmp_recordings, b"\xef\xbb\xbf" + ok)[0] == []  # a UTF-8 BOM
    assert check_correction(tmp_recordings, ok.replace(b"\r\n", b"\n"))[0] == []
    eeff = b"EEFF,1,0\r\n" + ok  # the "eeff" header line: the SDK skips the next line too
    assert check_correction(tmp_recordings, eeff)[0] == []
    hashed = ok + b"a" * 64 + b"\r\n"  # a hash line (one field): skipped
    assert check_correction(tmp_recordings, hashed)[0] == []


@pytest.mark.parametrize("data,needle", [
    (xt32_pcap.correction_csv(16), "has 16 channels in order; LIDAR_MODEL PandarXT-32 has 32"),
    (xt32_pcap.correction_csv(32).replace(b"\r\n5,", b"\r\n7,"), "has 4 channels in order"),  # the SDK stops counting at the gap
    (b"Laser id,Elevation,Azimuth\nfirst,1,2\n", "line 2 ('first,1,2') is not 'channel,elevation,azimuth'"),
    (b"Laser id,Elevation,Azimuth\n0,1,2\n", "line 2 names channel 0"),
    (b"Laser id,Elevation,Azimuth\n300,1,2\n", "line 2 names channel 300"),
    (b"\xee\xff\x01\x05" + b"\0" * 100, "is not a text (CSV) file"),
    (b"", "has 0 channels in order"),
])
def test_csv_refusals(tmp_recordings, data, needle):
    (problem,) = check_correction(tmp_recordings, data)[0]
    assert problem.startswith(f"RECORDING_METADATA='{REC}c.csv' ") and needle in problem


def at128(version: int = 5, channels: int = 128, mirrors: int = 3, division: int = 2, size: int | None = None):
    need = 16 + 8 * mirrors + 8 * channels + 128 * 180 * 2 + 32
    data = bytearray(b"\xee\xff\x01" + bytes([version, channels, mirrors, 3]) + b"\0" * 8 + bytes([division]))
    data += b"\0" * (need - len(data))
    return bytes(data[:size] if size else data)


@pytest.mark.parametrize("data,needle", [
    (at128(), None),
    (at128(version=4), "is AT128 correction format version 4; the SDK reads version 5"),
    (at128(channels=64), "has 64 channels; LIDAR_MODEL AT128E2X has 128"),
    (at128(mirrors=17), "names 17 mirrors"),
    (at128(division=0), "has an angle division of 0"),
    (at128(size=40000), "is 40000 bytes long; its header needs 47176"),
    (xt32_pcap.correction_csv(128), "is not an AT128 binary correction file"),
])
def test_at128_binary(tmp_recordings, data, needle):
    problems, facts = check_correction(tmp_recordings, data, "at128p")
    if needle is None:
        assert problems == [] and facts == {"format": "at128 binary", "channels": 128}
    else:
        (problem,) = problems
        assert needle in problem


def test_binary_models_compare_with_the_images_file(tmp_recordings):
    head, size = h.CORRECTION_FORMATS["ATX"][1]
    assert check_correction(tmp_recordings, head + b"\0" * (size - 4), "atx")[0] == []
    (problem,) = check_correction(tmp_recordings, head + b"\0" * 10, "atx")[0]
    assert "is not a ATX binary correction file of the image's format" in problem


@pytest.mark.parametrize("data,ok", [(xt32_pcap.correction_csv(128), True), (b"\xee\xff\x01\x08" + b"\0" * 60, True),
                                     (b"junk", False), (b"", False)])
def test_jt128_any_correction(tmp_recordings, data, ok):
    problems = check_correction(tmp_recordings, data, "jt128")[0]
    assert (problems == []) is ok


def test_correction_size_limit(tmp_recordings):
    (problem,) = check_correction(tmp_recordings, b"1" * (h.MAX_CORRECTION_BYTES + 1))[0]
    assert "is larger than 4 MiB" in problem


# ---------------------------------------------------------------- check and run


def test_check_json_reports_recording_mode(recordings, capsys, needs_sdk):
    assert h.main(["check", "--json"], env(RECORDING_METADATA=REC + "xt32.csv", RECORDING_LOOP="0")) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["sensor_ip"] is None
    rec = out["recording"]
    assert (rec["file"], rec["format"], rec["loop"], rec["metadata"], rec["sensor_contacted"]) == \
        (REC + "xt32.pcap", "pcap", False, REC + "xt32.csv", False)
    assert rec["found"]["hesai_protocols"] == {"6.1 (32 channels, 8 blocks)": 30}
    assert rec["metadata_found"] == {"format": "csv", "channels": 32}
    assert "source_type: 2" in out["config_yaml"]


def test_check_live_json_has_no_recording(capsys, needs_sdk):
    live = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32", "SENSOR_IP": "192.168.1.201"}
    assert h.main(["check", "--json"], live) == 0
    assert json.loads(capsys.readouterr().out)["recording"] is None


def test_check_text_names_the_recording(recordings, capsys, needs_sdk):
    assert h.main(["check"], BASE) == 0
    out = capsys.readouterr().out
    assert "# RECORDING_FILE /var/lib/metrolla/recordings/xt32.pcap (pcap, in a loop): source_type 2" in out
    assert "# RECORDING_METADATA unset: the image's generic angle correction for PandarXT-32" in out
    assert "# Found: 30 UDP packets to DATA_PORT 2368 in the whole file (Hesai protocol 6.1 (32 " \
           "channels, 8 blocks): 30), 30 records, 34164 bytes" in out


def test_check_refuses_a_bad_file(recordings, capsys):
    assert h.main(["check", "--json"], env(RECORDING_FILE=REC + "xt32.pcapng")) == 1
    refusal = json.loads(capsys.readouterr().out)["refused"]
    assert len(refusal) == 1 and "pcapng" in refusal[0]


def test_run_execs_the_node_on_the_rendered_file(recordings, monkeypatch, tmp_path, capsys, needs_sdk):
    calls = []
    monkeypatch.setattr(h.os, "execve", lambda path, argv, envp: calls.append(argv))
    e = env(SENSOR_ID="east", HESAI_RUN_DIR=str(tmp_path / "run"), ROS_HOME=str(tmp_path))
    h.main(["run"], e)
    (argv,) = calls
    assert argv[-3:] == [f"config_path:={tmp_path}/run/config.yaml", "-p", "metrolla_recording:=true"]
    assert "__ns:=/east" in argv
    doc = yaml.safe_load((tmp_path / "run" / "config.yaml").read_text())
    assert doc["lidar"][0]["driver"]["source_type"] == 2
    err = capsys.readouterr().err
    assert (f"hesai-driver: Hesai PandarXT-32 recording {REC}xt32.pcap (pcap, loop), data port 2368, "
            "correction of the image, no sensor contacted, node /east/hesai_ros_driver_node") in err


@pytest.mark.parametrize("name", ["xt32.pcapng", "missing.pcap", "xt32-cut.pcap"])
def test_run_never_starts_the_driver_on_a_file_it_cannot_read(recordings, monkeypatch, tmp_path, capsys, name):
    calls = []
    monkeypatch.setattr(h.os, "execve", lambda path, argv, envp: calls.append(argv))
    assert h.main(["run"], env(RECORDING_FILE=REC + name, HESAI_RUN_DIR=str(tmp_path / "run"))) == 1
    assert calls == [] and not (tmp_path / "run").exists()
    (line,) = capsys.readouterr().err.splitlines()
    assert line.startswith(f"hesai-driver: refusing to start: RECORDING_FILE='{REC}{name}'")


# ---------------------------------------------------------------- RECORDING_STATE_FILE

STATE = h.STATE_DIR


@pytest.fixture
def state_dir(monkeypatch, tmp_path):
    directory = tmp_path / "state"
    directory.mkdir()
    monkeypatch.setattr(h, "STATE_FS_ROOT", str(directory) + "/")
    return directory


def test_state_file_accepted_and_passed_to_the_node():
    s = h.parse(env(RECORDING_STATE_FILE=STATE + "east.json"))
    assert s.recording.state_file == STATE + "east.json"
    assert h.node_argv(s)[-4:] == ["-p", "metrolla_recording:=true", "-p",
                                   f"recording_state_file:={STATE}east.json"]
    assert h.parse(BASE).recording.state_file is None
    assert "recording_state_file" not in " ".join(h.node_argv(h.parse(BASE)))


def test_state_file_refused_without_a_recording():
    live = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32", "SENSOR_IP": "192.168.1.201",
            "RECORDING_STATE_FILE": STATE + "east.json"}
    (problem,) = refused(live)
    assert problem.startswith("RECORDING_STATE_FILE=") and "without RECORDING_FILE" in problem


@pytest.mark.parametrize("value", [
    "east.json", "/run/metrolla/recording-state/east", "/run/metrolla/recording-state/east.txt",
    "/run/metrolla/recording-state/.json", "/run/metrolla/recording-state/../east.json",
    "/run/metrolla/recording-state/a/east.json", "/run/metrolla/east.json", "/tmp/east.json",
    "/run/metrolla/recording-state/.hidden.json", "/run/metrolla/recording-state/a b.json",
    "/run/metrolla/recording-state/" + "a" * 130 + ".json",
])
def test_state_file_path_rules(value):
    problems = refused(env(RECORDING_STATE_FILE=value))
    assert any(p.startswith("RECORDING_STATE_FILE=") and "is not a state file path" in p for p in problems)


def test_state_file_empty_refused():
    assert any(p.startswith("RECORDING_STATE_FILE is set but empty") for p in
               refused(env(RECORDING_STATE_FILE="")))


def test_write_state_is_atomic(state_dir, monkeypatch):
    h.write_state(STATE + "east.json", {"state": "playing", "loops_done": 0, "started_at": "x"})
    assert json.loads((state_dir / "east.json").read_text())["state"] == "playing"
    assert oct((state_dir / "east.json").stat().st_mode & 0o777) == "0o644"
    # The new content goes to a temporary file in the same directory, then one rename.
    renames = []
    real = os.replace
    monkeypatch.setattr(h.os, "replace", lambda a, b: (renames.append((a, b)), real(a, b)))
    h.write_state(STATE + "east.json", {"state": "ended", "loops_done": 1})
    ((src, dst),) = renames
    assert os.path.dirname(src) == str(state_dir) and dst == str(state_dir / "east.json")
    assert json.loads((state_dir / "east.json").read_text()) == {"state": "ended", "loops_done": 1}
    assert sorted(p.name for p in state_dir.iterdir()) == ["east.json"]


def test_write_state_failure_leaves_the_old_file_and_no_temporary(state_dir, monkeypatch):
    h.write_state(STATE + "east.json", {"state": "playing"})

    def boom(a, b):
        raise OSError(28, "No space left on device")
    monkeypatch.setattr(h.os, "replace", boom)
    with pytest.raises(OSError):
        h.write_state(STATE + "east.json", {"state": "ended"})
    assert json.loads((state_dir / "east.json").read_text()) == {"state": "playing"}
    assert sorted(p.name for p in state_dir.iterdir()) == ["east.json"]


def test_run_writes_the_first_state_and_tells_the_node(recordings, state_dir, monkeypatch, tmp_path, needs_sdk):
    calls = []
    monkeypatch.setattr(h.os, "execve", lambda path, argv, envp: calls.append((argv, envp)))
    monkeypatch.setattr(h.time, "time", lambda: 1796425805.7)
    h.main(["run"], env(RECORDING_STATE_FILE=STATE + "east.json", HESAI_RUN_DIR=str(tmp_path / "run"),
                        ROS_HOME=str(tmp_path)))
    ((argv, envp),) = calls
    doc = json.loads((state_dir / "east.json").read_text())
    assert doc == {"state": "playing", "loops_done": 0, "started_at": "2026-12-04T23:10:05Z"}
    assert envp[h.STARTED_AT_ENV] == "2026-12-04T23:10:05Z"
    assert f"recording_state_file:={STATE}east.json" in argv


def test_run_refuses_an_unwritable_state_directory(recordings, monkeypatch, tmp_path, capsys, needs_sdk):
    monkeypatch.setattr(h, "STATE_FS_ROOT", str(tmp_path / "absent") + "/")
    calls = []
    monkeypatch.setattr(h.os, "execve", lambda path, argv, envp: calls.append(argv))
    assert h.main(["run"], env(RECORDING_STATE_FILE=STATE + "east.json",
                               HESAI_RUN_DIR=str(tmp_path / "run"))) == 1
    assert calls == []
    (line,) = capsys.readouterr().err.splitlines()
    assert "RECORDING_STATE_FILE='/run/metrolla/recording-state/east.json' cannot be written" in line


def test_check_writes_no_state(recordings, state_dir, capsys, needs_sdk):
    assert h.main(["check", "--json"], env(RECORDING_STATE_FILE=STATE + "east.json")) == 0
    assert json.loads(capsys.readouterr().out)["recording"]["state_file"] == STATE + "east.json"
    assert list(state_dir.iterdir()) == []
