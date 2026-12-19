"""Unit tier: the driver's log at info level (v2.0.10-metrolla.7).

1. One summary line a minute instead of the vendor's "frame:..." line for every cloud
   (src/manager/frame_summary.hpp, driven by tests/unit/cpp/frame_summary_test.cc).
2. Fault messages (0xCD 0xDC) on the data port are skipped quietly before the decoder exists
   (patches/sdk/0001 on the vendor's UdpParser, src/manager/fault_message.hpp): the SDK's own
   UdpParser, copied from the submodule with and without the patch, compiled with the host's C++
   compiler and driven by tests/unit/cpp/sdk_fault_message_test.cc.
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
SDK = REPO / "src" / "driver" / "HesaiLidar_SDK_2.0"
PATCHES = sorted((REPO / "patches" / "sdk").glob("*.patch"))
FAULT_PATCH = REPO / "patches" / "sdk" / "0001-skip-fault-messages-before-the-decoder.patch"
DRIVER = (REPO / "src" / "manager" / "source_driver_ros2.hpp").read_text()
DOCKERFILE = (REPO / "Dockerfile").read_text()


# ---- 1. the periodic summary ----------------------------------------------------------------

@pytest.fixture
def summary(frame_summary_lines) -> dict[str, str]:
    return frame_summary_lines


def test_first_cloud_is_one_line_with_the_fault_messages_skipped_before_it(summary):
    assert summary["first"] == ("hesai-driver: first cloud: frame 193, 160000 points, 625 packets; "
                                "6 fault-message packets skipped before it; then a summary once a minute")


def test_nothing_is_printed_for_the_rest_of_the_minute(summary):
    assert summary["printed-in-first-minute"] == "0"
    assert summary["printed-in-second-minute"] == "0"


def test_one_line_a_minute_with_clouds_packets_loss_and_fault_messages(summary):
    assert summary["minute-1"] == ("hesai-driver: last 60 s: 601 clouds (frames 193-793, 0 missing), "
                                   "375625 packets, 0 lost, 12000 fault messages")
    # Skipped frame numbers are "missing", the SDK's sequence-number loss is "lost"; the counts
    # start again with each line.
    assert summary["minute-2"] == ("hesai-driver: last 60 s: 591 clouds (frames 796-1396, 12 missing), "
                                   "369375 packets, 5 lost, 0 fault messages")


def test_a_restarted_frame_count_is_not_missing_frames(summary):
    assert summary["restart"] == ("hesai-driver: last 61 s: 1 clouds (frames 1-1, 0 missing), "
                                  "625 packets, 0 lost, 0 fault messages")


def test_a_decoder_without_sequence_numbers_says_loss_not_counted(summary):
    assert summary["uncounted-first"].startswith("hesai-driver: first cloud: frame 1, 1000 points, 250 packets; 0 ")
    assert summary["uncounted-minute"] == ("hesai-driver: last 60 s: 2 clouds (frames 1-2, 0 missing), "
                                           "500 packets, loss not counted, 0 fault messages")


def test_fault_delimiter_at_byte_0_or_after_a_someip_header_only(summary):
    # 0xCD 0xDC; 0xEE 0xFF (data); after 21 bytes; cut short there; 1 byte; swapped; no packet.
    assert summary["is-fault"] == "1 0 1 0 0 0 0"


def test_the_vendor_frame_line_is_at_debug_level_only():
    assert 'printf("frame:%d' not in DRIVER
    assert re.search(r'RCLCPP_DEBUG\(node_ptr_->get_logger\(\), "frame:%d points:%u packet:%d start time:%lf '
                     r'end time:%lf", frame\.frame_index', DRIVER)
    # The ROS 1 file is not built (jazzy); it keeps the vendor line.


def test_the_cloud_callback_logs_the_summary_and_the_fault_callback_counts():
    callback = DRIVER.split("driver_ptr_->RegRecvCallback([this, from_pcap]", 1)[1].split("});", 1)[0]
    assert callback.index("this->SendPointCloud(frame);") < callback.index("this->LogSummary(frame);")
    assert "driver_ptr_->RegRecvCallback([this](const hesai::lidar::FaultMessageInfo&) { summary_.OnFaultMessage(); });" in DRIVER
    body = DRIVER.split("inline void SourceDriver::LogSummary(", 1)[1].split("\n}\n", 1)[0]
    assert "std::chrono::steady_clock::now()" in body  # host time: a recording goes back at each loop
    assert "metrolla::FaultMessagesBeforeDecoder().load()" in body
    assert "seqnum_loss_message_.total_packet_count" in body and "seqnum_loss_message_.total_loss_count" in body


# ---- 2. fault messages before the decoder (the vendor's UdpParser) ---------------------------

@pytest.fixture
def sdk_vendor(sdk_vendor_steps):
    return sdk_vendor_steps


@pytest.fixture
def sdk_patched(sdk_patched_steps):
    return sdk_patched_steps


def test_the_vendor_sdk_warns_for_every_fault_message(sdk_vendor):
    """The bug, pinned on the unpatched SDK: 5 fault messages and 1 after a SOME/IP header give 6
    "Packet with invaild delimiter" warnings (a real AT128P: 6 to 8 at each start)."""
    assert sdk_vendor["after-faults"] == {"warnings": "6", "skipped": "0", "decoder": "none"}
    assert sdk_vendor["after-garbage"]["warnings"] == "8"


def test_the_patched_sdk_skips_fault_messages_quietly_and_counts_them(sdk_patched):
    assert sdk_patched["after-faults"] == {"warnings": "0", "skipped": "6", "decoder": "none"}


def test_the_patched_sdk_still_warns_for_a_packet_without_any_delimiter(sdk_patched):
    assert sdk_patched["after-garbage"] == {"warnings": "2", "skipped": "6", "decoder": "none"}


def test_the_first_data_packet_still_chooses_the_decoder(sdk_vendor, sdk_patched):
    """The decoder is chosen exactly as before: the skipped packets never could choose one."""
    assert sdk_patched["after-data"] == {"warnings": "2", "skipped": "6", "decoder": "AT128", "other-warnings": "0"}
    assert sdk_vendor["after-data"]["decoder"] == "AT128"


def test_every_sdk_patch_applies_to_the_pinned_submodule(needs_sdk):
    assert PATCHES == [FAULT_PATCH]
    for patch in PATCHES:
        subprocess.run(["git", "apply", "--check", str(patch)], cwd=SDK, check=True)


def test_the_patch_changes_only_the_delimiter_branch_of_create_parser():
    text = FAULT_PATCH.read_text()
    assert re.findall(r"^\+\+\+ b/(\S+)", text, re.M) == ["libhesai/UdpParser/udp_parser.cc"]
    added = [line[1:] for line in text.splitlines() if line.startswith("+") and not line.startswith("+++")]
    removed = [line for line in text.splitlines() if line.startswith("-") and not line.startswith("---")]
    assert removed == []
    code = [line.strip() for line in added if line.strip() and not line.strip().startswith("//")]
    assert code == ['#include "manager/fault_message.hpp"  // Metrolla: patches/sdk/0001',
                    "if (metrolla::IsFaultMessage(packet.buffer, packet.packet_len, SOMEIP_OFFSET)) {",
                    "metrolla::FaultMessagesBeforeDecoder()++;",
                    "return;",
                    "}"]
    assert ' LogWarning("Packet with invaild delimiter");' in text  # context: still there


def test_the_image_applies_every_patch_to_its_copy_before_the_build():
    run = DOCKERFILE.index("RUN for p in src/patches/sdk/*.patch; do")
    assert DOCKERFILE.index("COPY . src/") < run < DOCKERFILE.index("colcon build")
    assert ("patch -d src/src/driver/HesaiLidar_SDK_2.0 -p1 --forward --fuzz=0 --no-backup-if-mismatch "
            '< "$p" || exit 1') in DOCKERFILE


# ---- 3. the image can record (A-98) ----------------------------------------------------------

def test_the_image_has_ros2_bag_with_the_mcap_storage():
    """Certification needed a second image to record a bag: ros2 bag and the mcap plugin ship here."""
    assert "ros-jazzy-ros2bag" in DOCKERFILE
    assert "ros-jazzy-rosbag2-storage-mcap" in DOCKERFILE
