"""Unit tier: the contract against the source it relies on, read as text (no ROS, no build).

If a vendor update or a Dockerfile change moves any of these, the contract would silently stop
working; these tests turn that into a failure.
"""

from __future__ import annotations

import re
from pathlib import Path

import hesai_env as h

REPO = Path(__file__).resolve().parents[2]
NODE_CC = (REPO / "node" / "hesai_ros_driver_node.cc").read_text()
CMAKE = (REPO / "CMakeLists.txt").read_text()
YAML_READER = (REPO / "src" / "manager" / "source_drive_common.hpp").read_text()
START_PY = (REPO / "launch" / "start.py").read_text()
DOCKERFILE = (REPO / "Dockerfile").read_text()
GITMODULES = (REPO / ".gitmodules").read_text()


def yaml_reads(node: str) -> set[str]:
    """Keys read with YamlRead<...>(<node>, "key", ...) in source_drive_common.hpp."""
    return set(re.findall(r'YamlRead<[^>]+>\(\s*' + re.escape(node) + r'\s*,\s*"([a-z_]+)"', YAML_READER))


def test_every_key_the_contract_sets_is_read_by_the_driver():
    udp = yaml_reads('driver_config["lidar_udp_type"]')
    assert {"device_ip_address", "udp_port", "ptc_port", "host_ip_address", "correction_file_path",
            "firetimes_path"} <= udp
    assert {"source_type", "use_timestamp_type"} <= yaml_reads("driver_config")
    assert {"ros_frame_id", "ros_send_point_cloud_topic", "ros_send_packet_topic", "ros_recv_packet_topic",
            "ros_send_imu_topic", "ros_send_packet_loss_topic", "send_point_cloud_ros"} <= yaml_reads('config["ros"]')


def test_the_driver_reads_a_bounded_ptc_connect_timeout():
    """With use_ptc_connected true the node waited for the sensor's PTC port for ever: the SDK's
    InputParam.ptc_connect_timeout (seconds; below 0 for ever) was never read from config.yaml, so a
    sensor that streams but does not answer PTC gave a running driver and no clouds (found by
    metrolla-edge's C16 replay). It is read now, beside use_ptc_connected, with the SDK's default."""
    assert "ptc_connect_timeout" in yaml_reads('driver_config["lidar_udp_type"]')
    assert re.search(r'YamlRead<float>\(\s*driver_config\["lidar_udp_type"\],\s*"ptc_connect_timeout",\s*'
                     r'driver_param\.input_param\.ptc_connect_timeout,\s*-1\)', YAML_READER)


def test_the_udp_block_is_read_only_for_source_type_1():
    assert re.search(r"if \(source_type == 1\) \{\s*YamlRead<std::string>\(driver_config\[\"lidar_udp_type\"\], \"device_ip_address\"",
                     YAML_READER)


def test_use_timestamp_type_0_is_the_sensors_time():
    types = (REPO / "src/driver/HesaiLidar_SDK_2.0/libhesai/lidar_types.h")
    if types.exists():  # submodule
        assert "use_timestamp_type;  // 0: point cloud time, other: local time" in types.read_text()
    assert h.TIME_MODES["host"] == 1 and all(v == 0 for k, v in h.TIME_MODES.items() if k != "host")


# ---- the mechanism behind "the Hesai driver ignores its rendered config" (past bug) ----

def test_node_default_config_is_the_compiled_in_source_directory():
    """Without config_path the node reads PROJECT_PATH/config/config.yaml, PROJECT_PATH being the
    package source directory at build time (/hesai_ws/src in the image)."""
    assert 'add_definitions(-DPROJECT_PATH="${PROJECT_SOURCE_DIR}")' in CMAKE
    assert "config_path = (std::string)PROJECT_PATH;" in NODE_CC
    assert 'config_path += "/config/config.yaml";' in NODE_CC
    # RUN_IN_ROS_WORKSPACE (look the package up instead) is defined once, in the ROS 1 block.
    assert CMAKE.count("-DRUN_IN_ROS_WORKSPACE") == 1
    start = CMAKE.index('if($ENV{ROS_VERSION} MATCHES "1")')
    assert start < CMAKE.index("-DRUN_IN_ROS_WORKSPACE") < CMAKE.index("endif", start)


def test_node_takes_config_path_from_a_ros_parameter():
    assert re.search(r'declare_parameter<std::string>\("config_path", ""\)', NODE_CC)
    assert "config_path = path;" in NODE_CC


def test_the_legacy_launch_file_passes_no_config_path():
    """So the legacy entrypoint's rendered file (install space) is never read by the node."""
    assert "config_path" not in START_PY


def test_the_contract_hands_the_rendered_file_to_the_node():
    s = h.parse({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "xt32", "SENSOR_IP": "192.168.1.201"})
    argv = h.node_argv(s)
    assert argv[argv.index("-p") + 1] == f"config_path:={s.config_path}"
    assert s.config_path.startswith(s.run_dir)


def test_dockerfile_layout_matches_the_contracts_paths():
    assert "WORKDIR /hesai_ws" in DOCKERFILE
    assert "COPY . src/" in DOCKERFILE  # so the package source (PROJECT_PATH) is /hesai_ws/src
    assert "path = src/driver/HesaiLidar_SDK_2.0" in GITMODULES  # -> /hesai_ws/src/src/driver/...
    assert "COPY docker/hesai_env.py docker/contract-entrypoint.sh /opt/metrolla/hesai/" in DOCKERFILE
    assert "hesai_env.py selfcheck" in DOCKERFILE
    assert 'ENTRYPOINT ["/entrypoint.sh"]' in DOCKERFILE
    assert 'CMD ["ros2", "launch", "hesai_ros_driver", "start.py"]' in DOCKERFILE
    assert h.LEGACY_DEFAULT_CMD == ["ros2", "launch", "hesai_ros_driver", "start.py"]


def test_the_model_configs_name_an_sdk_path_that_is_not_in_the_image():
    """VENDOR_DIFF.md 5.4.1 (the copy-path doubt): the per-model configs point at
    /hesai_ws/src/driver/HesaiLidar_SDK_2.0, but COPY . src/ puts the SDK one level deeper. The
    contract rewrites the prefix; legacy keeps the configs as they are."""
    text = (REPO / "config" / "PandarXT-32.yaml").read_text()
    assert h.CONFIG_SDK_PREFIX + "correction/firetime_correction/" in text
    assert not h.CONFIG_SDK_PREFIX.startswith("/hesai_ws/src/src/")


def test_the_cmake_install_ships_config():
    ros2 = CMAKE[CMAKE.index("#Ros2#"):]
    assert re.search(r"install\(DIRECTORY\s+launch\s+rviz\s+config\s+DESTINATION share/\$\{PROJECT_NAME\}\)", ros2)


# ---- recording playback (RECORDING_FILE): what the SDK does with a pcap source ----

SDK = REPO / "src/driver/HesaiLidar_SDK_2.0/libhesai"


def sdk(path: str) -> str:
    return (SDK / path).read_text()


def test_the_pcap_keys_are_read_only_for_source_type_2():
    block = YAML_READER.split("else if (source_type == 2) {", 1)[1].split("else if (source_type == 3)", 1)[0]
    keys = set(re.findall(r'driver_config\["pcap_type"\], "([a-z_]+)"', block))
    assert keys == {"pcap_path", "correction_file_path", "firetimes_path", "pcap_play_synchronization",
                    "pcap_play_in_loop"}
    # use_ptc_connected, udp_port, device_ip_address are read in the source_type 1 block only.
    assert "use_ptc_connected" not in block and "udp_port" not in block


def test_a_pcap_source_opens_no_socket_and_no_ptc(needs_sdk):
    lidar = sdk("Lidar/lidar.cc")
    pcap = lidar.split("if (param.input_param.source_type == DATA_FROM_PCAP) {", 1)[1].split("else if", 1)[0]
    assert "PcapSource" in pcap and "SocketSource" not in pcap
    # PTC client, SOME/IP and the fault-message socket are made for DATA_FROM_LIDAR only.
    assert re.search(r"if \(param\.input_param\.source_type == DATA_FROM_LIDAR\) \{\s*ptc_client_ = "
                     r"std::make_shared<PtcClient>", lidar)
    assert "param.input_param.source_type == DATA_FROM_LIDAR && param.input_param.use_someip" in lidar
    # From a pcap, the correction and firetimes come from the files only.
    case = lidar.split("case DATA_FROM_PCAP: {", 1)[1].split("} break;", 1)[0]
    assert case.split() == ["LoadCorrectionFile(param.input_param.correction_file_path);",
                            "LoadFiretimesFile(param.input_param.firetimes_path);"]
    ros2 = (REPO / "src/manager/source_driver_ros2.hpp").read_text()
    assert ros2.count("if (driver_param.input_param.source_type == DATA_FROM_LIDAR) {") == 2  # PTP, correction


def test_the_pcap_reader_is_what_the_check_assumes(needs_sdk):
    src = sdk("Source/src/pcap_source.cc")
    assert "static constexpr uint32_t pcap_magic_number = 0xa1b2c3d4;" in src
    assert "if (pcap_header_.magic_number != pcap_magic_number)" in src
    assert "linktype" not in src.split("bool PcapSource::Open()", 1)[1]  # the link type is never read
    # No destination-port filter: distinationPort() is defined and never called.
    every = "\n".join(p.read_text(errors="replace") for p in SDK.rglob("*.c*"))
    every += "\n".join(p.read_text(errors="replace") for p in (REPO / "src" / "manager").glob("*"))
    assert every.count("distinationPort()") == 1
    assert "static const uint16_t kBufSize = 3000;" in sdk("Common/include/inner_com.h")
    assert h.SDK_BUF == 3000
    # Loop: rewind to just after the header at the end of the file; else the play ends.
    assert re.search(r"if\(_p->eof\(\)\) \{\s*if \(is_loop\) \{\s*_p->fpos\(begin_pos\);", src)


def test_pacing_uses_the_packets_own_time(needs_sdk):
    parser = sdk("UdpParser/udp_parser.cc")
    assert "source_type_ == DATA_FROM_PCAP && frame.fParam.pcap_time_synchronization == true" in parser
    assert "uint64_t sensor_timestamp = frame.frame_end_timestamp * kMicrosecondToSecond;" in parser
    # With use_timestamp_type 1 the "sensor" time is the receive time, so pacing has nothing to do.
    xt = sdk("UdpParser/src/udp6_1_parser.cc")
    assert "frame.packetData[packet_index_use].t.sensor_timestamp = udpPacket.recv_timestamp;" in xt


def test_the_vendor_node_ends_with_the_pcap_unless_metrolla_recording_is_set():
    node = NODE_CC
    assert "while (!demo_ptr->IsPlayEnded() && sig_recv == false)" in node
    manager = (REPO / "src/manager/node_manager.cc").read_text()
    assert "pcap(s) end, we will close the node(s)" in manager


def test_the_decoder_is_chosen_from_the_packets(needs_sdk):
    parser = sdk("UdpParser/udp_parser.cc")
    found = set(re.findall(r"case (\d+):", parser.split("void UdpParser<T_Point>::CreatGeneralParser(const UdpPacket& packet)", 1)[1]
                           .split("void UdpParser<T_Point>::CreatGeneralParser(const std::string", 1)[0]))
    assert {"1", "3", "4", "6", "7", "8"} <= found
    for size in ("PKT_SIZE_40P (1262)", "PKT_SIZE_AC (1256)"):
        assert size in sdk("UdpProtocol/udp_protocol_p40.h")
    for size in ("PKT_SIZE_64_B6 (1194)", "PKT_SIZE_20_B7 (1388)"):
        assert size in sdk("UdpProtocol/udp_protocol_p64.h")
    assert {d.split(" ")[0] for d in h.DECODERS} == {"1.4", "1.8", "3.1", "3.2", "4.1", "4.3", "4.7", "6.1",
                                                     "7.2", "Pandar40", "Pandar64"}


def test_the_sdks_pacing_loses_every_other_sleep(needs_sdk):
    """Why the Metrolla cloud callback paces a recording itself (recording_state.hpp): the SDK
    stores the host time of a window before sleeping, so the next window counts that sleep against
    itself and sleeps nothing; a file plays at about twice real time. If the vendor fixes this,
    this test fails and the extra pacing can be reviewed."""
    parser = sdk("UdpParser/udp_parser.cc")
    window = parser.split("if (packet_count_ >= kPcapPlaySynchronizationCount) {", 1)[1].split("}\n      }", 1)[0]
    assert window.index("last_host_timestamp_ = frame.host_timestamp;") < \
        window.index("std::this_thread::sleep_for(std::chrono::microseconds(reset_time));")
