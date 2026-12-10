# AGENTS.md — HesaiLidar_ROS_2.0 (Metrolla fork)

## What this repo is

The **Hesai lidar ROS 2 driver** (vendor `HesaiTechnology/HesaiLidar_ROS_2.0`, base commit
`0f5a1be`, SDK submodule `bae81f2`, "V2.0.10"), forked for Metrolla, and the source of the fleet
image **`ghcr.io/metrolla-inc/hesai_driver:<tag>`** (balena-fleets `DRIVER_VERSION`, today
`v1.0.5` = `4b55ba0`). `Metrolla-Inc/HesaiDriver` is a different repo that nothing builds from
(its `docs/VENDOR_DIFF.md` compares the two with the vendor).

| Path | Whose | What |
|---|---|---|
| `src/`, `node/`, `msg/`, `launch/`, `CMakeLists.txt`, `package.xml` | vendor + Metrolla | driver; Metrolla changed `start.py`, `source_driver_ros2.hpp` (topic/frame parameters; recording loops; the per-cloud line to debug level and a summary a minute), `hesai_ros_driver_node.cc` (SIGTERM; recording playback end), added `src/manager/recording_state.hpp`, `frame_summary.hpp`, `fault_message.hpp`, and the CMake install |
| `patches/sdk/` | Metrolla | patches to the vendor SDK, applied by the Dockerfile to the image's copy (below, "Vendor SDK patches"); the submodule stays at the vendor's commit |
| `config/<model>.yaml` | Metrolla | one configuration per sensor model; `config.yaml` is what the legacy node reads |
| `Dockerfile`, `entrypoint.sh` | Metrolla | the image; `entrypoint.sh` is the v1.0.5 entrypoint plus the opt-in block |
| `docker/` | Metrolla | the environment contract (`hesai_env.py`, `contract-entrypoint.sh`) and the smoke test |
| `docker/sensor_tool.py` | Metrolla | `sensor-tool`: reads and sets the sensor's own address, destination and clock source (below) |
| `tests/`, `pytest.ini`, `.github/workflows/` | Metrolla | the three CI tiers (`TESTING.md`) and the image release |

## Two modes, one image

The image runs in one of two modes, chosen per container by **`METROLLA_DRIVER_CONTRACT`**:

| `METROLLA_DRIVER_CONTRACT` | Mode | Who |
|---|---|---|
| unset, empty or `0` | **legacy**: exactly the v1.0.5 behaviour | every existing fleet (they do not set it) |
| `1` | **contract**: the environment contract below | metrolla-edge (its generator sets it), new deployments |
| anything else (`true`, `2`, ...) | refused: exit 1, one line naming the variable and `1` | — |

`entrypoint.sh` starts with a 3-line block that execs `/opt/metrolla/hesai/contract-entrypoint.sh`
when the switch is set and not `0`; everything after the block is the v1.0.5 entrypoint byte for
byte (`tests/legacy` checks this against the tag's git blob). The default command, entrypoint path
and user (root) of the image are unchanged.

### Legacy mode (unchanged, documented)

`LIDAR_MODEL`, `SENSOR_IP`/`DEVICE_IP`, `SENSOR_PORT`/`UDP_PORT`, `HOST_IP`, `CONFIG_PATH`,
`OVERWRITE_CONFIG`, `POINT_CLOUD_TOPIC`, `PACKET_TOPIC`, `IMU_TOPIC`, `PACKET_LOSS_TOPIC`,
`FRAME_ID` as in `DOCKER_README.md`. **What it really does** (found for C9, kept as it is):

- With `OVERWRITE_CONFIG=true` (or no `config.yaml` in the install space, which never happens: the
  CMake install ships one) it copies `config/<LIDAR_MODEL>.yaml` (unknown or empty model:
  `PandarXT-16.yaml`, with a warning on stdout) to
  `/hesai_ws/install/hesai_ros_driver/share/hesai_ros_driver/config/config.yaml` and rewrites it
  with `sed`.
- **The node never reads that file.** `hesai_ros_driver_node` reads the ROS parameter
  `config_path`, else `PROJECT_PATH + "/config/config.yaml"`, and `PROJECT_PATH` is compiled in as
  the package *source* directory (`CMakeLists.txt`: `-DPROJECT_PATH="${PROJECT_SOURCE_DIR}"`),
  `/hesai_ws/src` in the image. `launch/start.py` passes no `config_path`. So the legacy node always
  runs `/hesai_ws/src/config/config.yaml` (the repo's `config/config.yaml`: sensor
  `192.168.1.201`, UDP 2368, PTC 9347, frame `hesai_lidar`, `/lidar_points`, `send_packet_ros:
  false`, calibration from the sensor over PTC, **no firetime file**), whatever `LIDAR_MODEL`,
  `SENSOR_IP`, `SENSOR_PORT`, `HOST_IP`, `FRAME_ID` or `POINT_CLOUD_TOPIC` say. Only the
  `start.py` launch arguments (`frame_id:=` ...) reach the node. Verified by reading the code, by
  `strings` on a local build (its source directory is compiled in), and by `tests/legacy`.
- The fleets work because their values equal `config.yaml`'s (partner1-dev: `192.168.1.201`,
  2368, `hesai_lidar`, `/lidar_points`). A JT128 unit set to `LIDAR_MODEL=JT128` also runs
  `config.yaml`, not `JT128.yaml`.
- Why legacy is not fixed: making the node read the rendered file would change every fleet unit
  at once (for example `PandarXT-32.yaml` has `send_packet_ros: true`, and firetime correction
  would switch on), and refusing unknown models would crash-loop units that run today. Fleets get
  the fix by opting in, one at a time.

### Contract mode (`METROLLA_DRIVER_CONTRACT=1`)

The same contract as the LSLiDAR and Quanergy images (`Metrolla-Inc/lslidar_ros2_driver`,
`Metrolla-Inc/quanergy_client_ros`) and the Seyond image (`Metrolla-Inc/seyond_ros_driver`).
`docker/hesai_env.py` checks the environment, renders `config/<model>.yaml` with the contract's
values to **`$HESAI_RUN_DIR/config.yaml`** (`/tmp/hesai/config.yaml`), and execs
`hesai_ros_driver_node --ros-args [-r __ns:=/<SENSOR_ID>] -p config_path:=<that file>`: **the file
it renders is the file the node reads**, and the node is PID 1 (SIGTERM reaches it).
Subcommands: none or `run`; `check` / `check --json` (print what would be written and executed,
start nothing); the image's default command `ros2 launch hesai_ros_driver start.py` means `run`.
Anything else is refused.

**Any value the image does not understand stops it**: exit code 1, one line per problem on stderr,
naming the variable and what it accepts, for example

```
hesai-driver: refusing to start: LIDAR_MODEL='PandarXT32-v2' is not a Hesai model this image has a configuration for; accepted (any case, optional 'hesai-' prefix, '-' and '_' ignored): at128e2x, at128e3x, ...
```

| Variable | Required | Accepted | Default | Becomes |
|---|---|---|---|---|
| `METROLLA_DRIVER_CONTRACT` | yes | `1` | — | contract mode |
| `LIDAR_MODEL` | yes | a model below, any case, optional `hesai-` prefix, `-`/`_` ignored | — | `config/<model>.yaml` as the base |
| `SENSOR_IP` | yes (optional with `RECORDING_FILE`) | the sensor's IPv4 address, dotted decimal, unicast | — | `device_ip_address` (PTC target); with a recording `""` when unset, never contacted |
| `SENSOR_ID` | no | `^[a-z][a-z0-9_]{0,30}$` without `__` | none | node namespace `/<id>`; relative topics follow it |
| `DATA_PORT` | no | 1024-65535 | 2368 | `udp_port` |
| `DEVICE_PORT` | no | 1024-65535 | 9347 | `ptc_port` (the sensor's PTC TCP port) |
| `HOST_IP` | no | IPv4, optionally `/1`-`/32`; not the sensor; with a prefix the sensor must be inside | model file (`192.168.1.100`) | a check, and `host_ip_address` (used by the SDK for SOME/IP only, which is off) |
| `FRAME_ID` | no | 1-64 of letters, digits, `_`, not starting with a digit | `hesai_lidar` | `ros_frame_id` |
| `POINTCLOUD_TOPIC` | no | a ROS topic name, absolute or relative | `lidar_points` (relative: `/lidar_points` without `SENSOR_ID`) | `ros_send_point_cloud_topic` |
| `TIME_MODE` | no | `host`, `sensor`, `gps`, `ptp`, `ntp` (any case); `host` refused with `RECORDING_FILE` | `sensor` | `use_timestamp_type`: 1 for `host` (receive time), else 0 (the sensor's time; the sensor must be synchronised that way, the image does not program it) |
| `PUBLISH_SCAN` | no | false values only | — | the driver has no LaserScan |
| `HESAI_RUN_DIR` | no | an absolute path | `/tmp/hesai` | where `config.yaml` is written |
| `DUAL_LIDAR` | no | unset, empty or false | — | one container per sensor |
| `RECORDING_FILE` | no | an absolute path under `/var/lib/metrolla/recordings/` (letters, digits, `_ . - /`, no `.`/`..` components, at most 255 characters), a readable regular file there that passes the check below | unset = live sensor | `source_type: 2`, `pcap_type.pcap_path` (recording playback, below) |
| `RECORDING_FORMAT` | with `RECORDING_FILE` | `pcap` (any case); `pcapng` refused by name ("convert on the host: editcap -F pcap") | — | a check; refused without `RECORDING_FILE` |
| `RECORDING_LOOP` | no | `1` or `0` | `1` | `pcap_play_in_loop: true` / `false`; refused without `RECORDING_FILE` |
| `RECORDING_METADATA` | for `jt128` | the sensor's own angle-correction file: `RECORDING_FILE`'s path rules, a file of the format the model's decoder parses (below) | unset = the image's generic file for the model | `pcap_type.correction_file_path`; refused without `RECORDING_FILE` |
| `RECORDING_STATE_FILE` | no | `/run/metrolla/recording-state/<name>.json` (name of letters, digits, `_ . -`) in a writable directory | unset = no state file | the playback state (below); refused without `RECORDING_FILE` |

- **Empty values are refused** (`DATA_PORT=`), except `DUAL_LIDAR=`.
- **Legacy variables are refused** in contract mode with the contract's name: `SENSOR_PORT` and
  `UDP_PORT` (use `DATA_PORT`), `DEVICE_IP` (`SENSOR_IP`), `POINT_CLOUD_TOPIC`
  (`POINTCLOUD_TOPIC`), `OVERWRITE_CONFIG`, `CONFIG_PATH`, `PACKET_TOPIC`, `IMU_TOPIC`,
  `PACKET_LOSS_TOPIC` (remove).
- **Typos are refused** with "did you mean": any other variable starting with `HESAI_`, `LIDAR_`,
  `SENSOR_`, `DATA_`, `DEVICE_`, `HOST_`, `TIME_`, `FRAME_`, `POINTCLOUD_`, `POINT_`, `PUBLISH_`,
  `PACKET_`, `IMU_`, `UDP_`, `PTC_`, `CONFIG_`, `OVERWRITE_`, `DUAL_` or `RECORDING_`
  (`RECORDING_STAMPS`, the Seyond image's variable, is refused with "did you mean TIME_MODE?"). `METROLLA_*`, `ROS_*`,
  `RMW_*`, `FASTRTPS_*`, `TZ` pass through.
- **Calibration files must exist.** The per-model configs name files under
  `/hesai_ws/src/driver/HesaiLidar_SDK_2.0/`, but `COPY . src/` puts the SDK at
  `/hesai_ws/src/src/driver/HesaiLidar_SDK_2.0/` (the copy-path doubt of `VENDOR_DIFF.md` 5.4.1:
  confirmed by the Dockerfile; in legacy mode it does not matter because the node reads
  `config.yaml`, which names no file). The contract rewrites that prefix and **refuses to start**
  if a named angle-correction or firetime file is missing or unreadable; the image build runs
  `hesai_env.py selfcheck`, which fails the build if any model's files are missing. So in contract
  mode **firetime correction is on** for the models whose config names a firetime file (it is off in
  legacy mode): points differ from legacy by up to centimetres (22.8 mm in C13's synthetic XT32
  run). This is the vendor's intended behaviour, not yet compared on a real sensor.
- The rendered file keeps every other value of the model file (PTC on, `send_packet_ros`,
  `send_imu_ros`, ...). Packet, IMU and packet-loss topics are made relative (`lidar_packets`,
  `lidar_imu`, `lidar_packets_loss`) so they follow `SENSOR_ID`; without it they are the same
  absolute names as before.
- Models: `at128e2x` (alias `at128p`), `at128e3x`, `atx`, `et25`, `ft120`, `jt128`, `ot128`,
  `pandar128e3x`, `pandar40p`, `pandar64`, `pandar90e3x`, `pandarqt`, `pandarxt-16` (alias `xt16`),
  `pandarxt-32` (alias `xt32`), `qt128c2x`, `xt32m2x`. Refused: `at128` (ambiguous: AT128E2X or
  AT128E3X), `jt16` (serial RS-485 in this image; run it in legacy mode), the two `dual_*`
  configurations (one container per sensor).
- **Runs as any uid** (97000 in the product): everything is world-readable, it writes only
  `$HESAI_RUN_DIR` and `ROS_HOME`/`ROS_LOG_DIR` (default `/tmp/ros`, `/tmp/ros/log`).
  **Read-only root** works with a writable `/tmp` (`read_only: true`, `tmpfs: [/tmp]`); without one
  it refuses with "cannot write". Host network (UDP from the sensor, PTC to it), host IPC (Fast DDS
  shared memory), `cap_drop: [ALL]`, `no-new-privileges`. No health check is built into the image
  (adding one would change legacy containers); the product compose can use
  `grep -qsx hesai_ros_drive /proc/[0-9]*/comm` (liveness only).
- With PTC on (every model config), the v2.0.10 SDK **waits without a timeout** for the PTC
  connection before it decodes anything: a sensor that does not answer PTC gives a running node
  with no cloud (as in legacy mode).

A metrolla-edge driver template would pass:

```yaml
    user: {{ ids.dds }}
    read_only: true
    tmpfs: [/tmp]
    network_mode: host
    ipc: host
    cap_drop: [ALL]
    security_opt: ["no-new-privileges:true"]
    environment:
      METROLLA_DRIVER_CONTRACT: 1
      SENSOR_ID: {{ sensor.id }}
      LIDAR_MODEL: {{ sensor.model }}      # hesai-xt32, hesai-jt128; hesai-at128 must become at128e2x or at128e3x
      SENSOR_IP: {{ sensor.ip }}
      DATA_PORT: {{ sensor.data_port }}
      POINTCLOUD_TOPIC: /lidar_points       # or leave the default: /<sensor.id>/lidar_points
      TIME_MODE: ptp
      ROS_LOCALHOST_ONLY: 1
```

### Recording playback (`RECORDING_FILE`, from v2.0.10-metrolla.4)

Contract mode only. With `RECORDING_FILE` the driver replays a classic pcap recording of a Hesai's
UDP stream instead of a sensor, publishing on the same topic, frame and namespace as live
(`SENSOR_ID`, `FRAME_ID`, `POINTCLOUD_TOPIC` as above). Legacy mode passes every `RECORDING_*`
variable through untouched, as the v1.0.5 entrypoint does with any variable it does not know
(`tests/legacy/cases/partner1-dev-xt32-recording-vars.env`).

```yaml
    volumes:
      - /var/lib/metrolla/recordings:/var/lib/metrolla/recordings:ro
      - <a writable host or tmpfs directory>:/run/metrolla/recording-state   # only with RECORDING_STATE_FILE
    environment:
      METROLLA_DRIVER_CONTRACT: 1
      LIDAR_MODEL: hesai-xt32
      SENSOR_ID: east
      DATA_PORT: 2369                        # the port the sensor sent to in the recording
      RECORDING_FILE: /var/lib/metrolla/recordings/east.pcap
      RECORDING_FORMAT: pcap
      RECORDING_LOOP: 1                      # default; 0 = play once, then stay up idle
      RECORDING_METADATA: /var/lib/metrolla/recordings/east-correction.csv   # optional (required for jt128)
      RECORDING_STATE_FILE: /run/metrolla/recording-state/east.json          # optional
```

What the SDK does (v2.0.10, `src/driver/HesaiLidar_SDK_2.0`; the tests in
`tests/unit/test_vendor_contract.py` pin each point as text):

- **No sensor contact.** `source_type: 2` makes `source_drive_common.hpp` read only the `pcap_type`
  block (`lidar_udp_type`, with `use_ptc_connected`, `udp_port` and the addresses, is read for
  `source_type 1` only). `Lidar::Init` (`libhesai/Lidar/lidar.cc:127-136`) makes a `PcapSource`
  and no `SocketSource` (no UDP bind), the `PtcClient` (TCP 9347) and SOME/IP only for
  `DATA_FROM_LIDAR` (l.114, 174-187), and loads correction and firetimes from the files
  (l.257-260). The ROS 2 driver makes the PTP and correction publishers for live only. No HTTP
  anywhere in the SDK. The smoke tier runs the image with `--network none` and finds no socket on
  UDP 2368 or TCP 9347.
- **Streaming.** `PcapSource` maps the file 64 MiB at a time (`pcap_source.cc:99` `CHUNK_SIZE`,
  `mmap` l.339, remapped as the position moves, l.230) and reads one 16-byte record header and one
  packet per call (`next()`, l.497 and 500), called once per packet by the receive thread
  (`lidar.cc:550` `source_->Receive`, `pcap_source.cc:753-764`). The file is never read whole.
- **Pacing** (`pcap_play_synchronization: true`, fixed): `udp_parser.cc` (l.381-398) sleeps every 50
  packets so the packets' own time (the sensor's clock in each packet) keeps pace with the host
  clock; the pcap records' timestamps are never read. But it takes the host time for the next
  window before it sleeps, so every other window sleeps nothing: **the vendor's file playback runs at
  about twice real time** (measured here with the v2.0.10 SDK built natively: a real XT32 capture
  gave 19 clouds/s for a 10 Hz sensor). The Metrolla cloud callback therefore holds each cloud of a
  recording until the host clock reaches its recorded start (`RecordingState::OnFrame`, anchored at
  the first cloud and again after a rewind or a jump over 1 s); it runs in the SDK's decoding
  thread, so decoding waits with it. Measured natively: 9.7-10.1 clouds/s for the real XT32 and
  AT128P captures and the synthetic file; the smoke tier requires at most 15 Hz. With
  `use_timestamp_type 1` (`TIME_MODE=host`) the "packet time" would be the receive time and neither
  pacing could work, so `host` is refused with a recording. Clouds carry the recorded time (each
  loop goes back in time).
- **No port filter.** The SDK decodes every UDP datagram of the file whatever its port or source
  (`PcapSource::distinationPort()` is never called); the decoder is chosen from the first packet
  (`UdpParser::CreatGeneralParser`). `udp_port` is not read. So `DATA_PORT` is a check here, the
  port the recording's data went to (default 2368), and Hesai packets to any other port are refused.
- **Side files.** The angle correction: live, the driver reads the sensor's own over PTC (0x05) and
  falls back to the configuration's file; from a file it can only load a file. Unset
  `RECORDING_METADATA` renders the image's generic file for the model (points differ from live by
  the unit's calibration; a real AT128P's PTC file differs from the generic one), set it renders
  the unit's own file. `jt128` has no generic file in the image and needs `RECORDING_METADATA`.
  The firetimes: live, every model but ATX loads the configuration's firetime file too (only ATX
  asks the sensor, `lidar.cc:242-249`), so the image's generic file gives the same points as live and
  no override is offered. For an exact ATX replay a `RECORDING_FIRETIMES` would be needed (not
  built; ATX is not deployed).
- **End and loop.** The SDK has no hook for either: `next()` rewinds silently at the end with
  `pcap_play_in_loop` and only sets `is_pcap_end` (read by `Lidar::IsPlayEnded()`) when it stops;
  its source is private to `Lidar` and the SDK is the vendor's submodule. Re-opening the file from
  the node would race the SDK's receive thread (`Open()` unmaps what it reads), so the SDK loops
  and the node (Metrolla code, `node/hesai_ros_driver_node.cc` with `-p metrolla_recording:=true`,
  `src/manager/recording_state.hpp`) counts a loop when a cloud's start time is earlier than the
  last one's. With `RECORDING_LOOP=0`, at the end the node logs once `recording ended (played
  once)`, writes the `ended` state and **stays up** publishing nothing (the vendor node would exit 0
  and a restart policy would replay the file); `docker stop` ends it. Without
  `metrolla_recording` (legacy mode, live) the vendor loop runs unchanged.
- **Playback state** (`RECORDING_STATE_FILE`): `{"state": "playing"|"ended", "loops_done": N,
  "started_at": "<RFC 3339 UTC>", "ended_at": "<only when ended>"}`, written atomically (temporary
  file in the same directory, fsync, rename): by the contract at start (`playing`, 0; it refuses to
  start when it cannot write there), by the node after each loop (at most once a second) and once at
  the end of a single play (`ended`, `loops_done` 1). Unset: nothing is written. A recording whose
  sensor clock steps back inside the file would count a loop there.
- Known SDK limit: its pacing casts a 64-bit microsecond difference to `int`, so at the loop seam
  of a recording longer than about 35 minutes it may sleep instead of continuing (read from the
  source, not seen; for Lane 1 to check with a long file). A single play of `RECORDING_LOOP=0` ends when the reader reaches
  the end of the file, up to the receive buffer before the last cloud is published.

The start-up check (`inspect_recording` and `inspect_correction` in `docker/hesai_env.py`, before
the driver starts; also run by `check`, whose output names the recording and what was found, and
whose `--json` has `recording`: file, format, loop, metadata, state file, `found`). The content scan
reads at most the first 64 MiB, then follows the record headers alone to the end (about 1 s for a
440 MB file). Refused, one line naming the variable, exit 1:

| File | Why |
|---|---|
| missing, not a regular file, unreadable by the driver's uid, a link out of the directory | the SDK logs "open pcap file error" and the node runs with no cloud |
| pcapng (`0a 0d 0d 0a`) | not classic pcap: `editcap -F pcap IN.pcapng OUT.pcap` |
| nanosecond (`4d 3c b2 a1`), big-endian, modified pcap, anything not `d4 c3 b2 a1` | `PcapSource::Open` accepts the magic `0xa1b2c3d4` only ("Not a valid .pcap file") |
| link type other than 1 (Ethernet; `tcpdump -i any` writes Linux cooked capture) | the SDK never reads the link type and parses every record as Ethernet |
| no UDP packet to `DATA_PORT` in the first 64 MiB (the ports it holds are named, most common first) | wrong `DATA_PORT`, or not this sensor's data |
| Hesai packets to other UDP ports too | the SDK would decode them into this sensor's cloud (two sensors in one file) |
| packets to `DATA_PORT` cut short by the snap length, IP fragments, IPv4 options, IPv6 in a VLAN tag | the SDK reads fixed header sizes and does not reassemble |
| a last record cut short (a capture killed mid-write) | the reader stops there for ever: no loop, no end |
| no Hesai packet to `DATA_PORT`, a protocol the SDK has no decoder for, or one another model sends (`xt32` file with `LIDAR_MODEL=at128e2x`) | no cloud, or the wrong decoder for the correction file |

Accepted: plain Ethernet with IPv4 or IPv6, one 802.1Q tag with IPv4, other UDP traffic (PTP,
fault messages) beside the data, records over 3000 bytes (skipped by the SDK as by the check).
The protocol per model: AT128E2X/E3X 4.1 or 4.3, ATX 4.7, FT120 7.2, OT128, Pandar128E3X and
Pandar90E3X 1.4, PandarQT 3.1, QT128C2X 3.2, XT16 6.1 with 16 channels and 8 blocks, XT32 6.1 with
32 and 8, XT32M2X 6.1 with 32 and 6, Pandar40P and Pandar64 by packet size; ET25 and JT128 are not
named by this SDK, any packet it decodes is accepted for them.

`RECORDING_METADATA` is checked as the model's decoder parses it: the CSV models (XT, QT, OT128,
Pandar*) as `GeneralParser::LoadCorrectionString` does (first line skipped, an `EEFF` line skips the
next, `channel,elevation,azimuth` rows, channels 1-256 in order) with the channel count of the
image's own file (32 for XT32, 128 for OT128, ...); AT128E2X/E3X as the binary of
`Udp4_3Parser` (`ee ff`, version 5, 128 channels, the length its header needs); ATX, ET25 and FT120
must have the image's file's first four bytes and size; JT128 any CSV of that form or a binary
starting `ee ff`. A file at most 4 MiB.

Real captures (25 Nov 2026, C16, read-only): the AT128P 60 s file passes as `at128e2x` (protocol
4.3, 386,761 records, its PTC 0x05 file passes as `RECORDING_METADATA`); the XT32 60 s file passes
as `xt32` with `DATA_PORT=2369` (the port it was recorded on; with the default 2368 it is refused
naming 2369), and its PTC 0x05 CSV passes (32 channels).

## sensor-tool: the sensor's own settings

`docker/sensor_tool.py` is installed as `/usr/local/bin/sensor-tool`. The driver never runs it.
The host does (`metrolla-hostd`, verb `sensor.program`; metrolla-edge `docs/sensor-program.md`
has the interface, version 1, and the job around it), in its own container with
`--entrypoint sensor-tool`, the host's network, and this sensor's driver stopped for anything that
needs PTC.

```
sensor-tool probe|get-net --ip A [--driver-stopped]
sensor-tool set-net  --ip A --new-ip B --netmask M --gateway G [--no-reboot] [--dry-run] --driver-stopped
sensor-tool set-dest --ip A --dest-ip H --data-port P [--dry-run] --driver-stopped
sensor-tool set-ptp  --ip A --transport L2|UDPv4 --domain N --delay-mechanism E2E|P2P --timescale UTC|TAI [--dry-run] --driver-stopped
sensor-tool set-time --ip A --source gps|ptp [--model M] [--dry-run] [--verify-timeout S] --driver-stopped   (beside interface version 1)
```

One JSON object per run; exit 0 reported/set/unchanged, 2 a dry run that would change, 1
refused/failed/no answer, 3 unsupported, 5 a change sent and not read back.

| | A sensor that answers `pandar.cgi` (the XT32 class) | Any other (AT128, JT) |
|---|---|---|
| identity, destination, clock and PTP settings | HTTP, driver running | PTC, driver stopped |
| netmask, gateway | one PTC session, driver stopped | PTC |
| `set-ptp` | HTTP only: `clock_source`, `ptp_configuration` | PTC 0x1f, 0x24 |
| `set-time` | HTTP only: `clock_source` (0 GPS, 1 PTP) | PTC 0x1f (one byte: 0 GPS, 1 PTP) |
| `set-dest`, `set-net` | one PTC session (0x20, 0x21; restart 0x10 only if the address is not taken live) | the same |

- **Never two PTC sessions.** Extra PTC sessions dropped an XT32's Ethernet link in the fleet.
  The tool opens one at a time, waits for the sensor's side to close before the next, and on an
  HTTP sensor opens at most one per run. Every PTC session and every write needs
  `--driver-stopped`.
- Reading and writing are separate code (`Ptc.read` / `http_get` against `Writer`); the factory
  reset (0x25) and the firmware upgrade (0x83) are in `PTC_NEVER` and cannot be sent.
- **`set-time` puts the clock source back.** `set-ptp` makes PTP the clock source and says in
  `before.ptp.clock_source` what it was; `set-time --source gps|ptp` sets the clock source alone,
  so that change can be undone from the unit. It writes `ptp.clock_source` and nothing else (the
  PTP profile, transport, domain and intervals stay), reads first, sends nothing when the source
  is already so (`unchanged`), and reads back. It needs `--driver-stopped` on both kinds of
  sensor, as `set-ptp` does. A sensor whose `lidar_config` shows no `ClockSource` is
  `unsupported` and nothing is written. A source that reads as neither GPS nor PTP
  (`unknown(N)`) can be changed, with a warning that `set-time` cannot put that value back.
- No HTTP key for the address or the destination is in any source, so none is tried.
- The sources of every code and key are in the module's text. `--channel ptc|http` forces one
  channel for a bench check; the host never passes it.
- **Not run against a real sensor yet.** What `lidar_config` holds on a real XT32 beyond
  `ClockSource`, `PTPStatus`, `PTPProfile` and `PTPConfig` is taken from second-hand sources; a
  read-only `get-net` on the bench shows it (`http_keys`, `ptp.raw`).

Tests: `tests/unit/test_sensor_tool.py`, against `tests/unit/fake_hesai_sensor.py` (a PTC server
and the HTTP interface on loopback).

## Driver log (from v2.0.10-metrolla.7)

At info level the driver no longer prints a line for every cloud. The vendor's
`frame:N points:P packet:K start time:S end time:E` (10 lines a second for a 10 Hz sensor) is at
ROS debug level (`--ros-args --log-level hesai_ros_driver_node:=debug` shows it). Instead
(`src/manager/frame_summary.hpp`, called from the cloud callback, live and recording):

```
hesai-driver: first cloud: frame 1, 159744 points, 624 packets; 6 fault-message packets skipped before it; then a summary once a minute
hesai-driver: last 60 s: 601 clouds (frames 1-601, 0 missing), 375625 packets, 0 lost, 12000 fault messages
```

- "missing": frame numbers skipped since the line before (frames the SDK dropped or did not
  publish, e.g. under its minimum point count); a frame count that starts again is not counted.
- "lost": the SDK's sequence-number count (`enable_packet_loss_tool`, on in the model
  configurations); `loss not counted` when the SDK counted nothing.
- "fault messages": the ones the SDK decoded (`RegRecvCallback(FaultMessageInfo)`: AT128 and ATX
  decode them, the other decoders ignore them); the first line counts the ones skipped before the
  decoder existed (below).
- The window is host time (steady clock), so a recording's loops do not confuse it; a summary is
  printed with a cloud, so a stream that stops prints nothing until it comes back. ROS 1
  (`source_driver_ros1.hpp`, not built) keeps the vendor line.

**Fault messages on the data port.** An AT128 sends its fault messages to the data port (a real
AT128P, firmware 4.50.19, 9 Dec 2026: 60,327 packets of 99 bytes beside 1,885,283 data packets of
1118 bytes in 302 s, about 200 a second, all from port 10000 to 2368; `set-dest` does not move
them). Each starts `cd dc 03 00` and is laid out as the SDK's `FaultMessageVersion4_3`
(`udp_protocol_v4_3.h`: rolling counter at byte 16, CRC-32 (zlib) of bytes 0-62 little-endian at
63-66, checked on every one of the 60,327). After the decoder exists the SDK's processing thread
already routes them (99 bytes, or `0xCD 0xDC` at byte 0 or after a SOME/IP header) to its fault
parser, quietly. Before it exists, `Lidar::Init` hands every packet to
`UdpParser::CreatGeneralParser`, which warned `Packet with invaild delimiter` for each (6 and 8
times at the two starts of that run). The rule now (`metrolla::IsFaultMessage`, patch 0001): a
packet starting `0xCD 0xDC` (at byte 0 or after the SOME/IP header) is a fault message, skipped
without a warning and counted (reported once, in the first-cloud line); any other packet without
a data delimiter (`0xEE 0xFF`) is still warned, every time, as before (it happens only before the
first data packet). The decoder is chosen by the first data packet, as before, and nothing after
that changes: the clouds are the same.

## Vendor SDK patches (`patches/sdk/`)

The submodule (`src/driver/HesaiLidar_SDK_2.0`) stays at the vendor's commit `bae81f2`; Metrolla
cannot push to the vendor's repository. Where a change has to be inside the SDK, it is a patch in
`patches/sdk/`, applied by the Dockerfile to the image's copy before the build
(`patch -p1 --forward --fuzz=0`: a patch that no longer fits a new SDK fails the build), kept as
small as the change allows, with the logic in Metrolla's own header under `src/manager/`. A
native build from the checkout (colcon outside Docker) does not apply them.

| Patch | File | What | Why |
|---|---|---|---|
| `0001-skip-fault-messages-before-the-decoder.patch` | `libhesai/UdpParser/udp_parser.cc` (`CreatGeneralParser`) | `#include "manager/fault_message.hpp"`; before the "invaild delimiter" warning, a fault message (`metrolla::IsFaultMessage`) is counted and skipped | the warning fired for every AT128 fault message before the first data packet; only the SDK sees the packet there (its log callback gets the text only) |

Tests: `tests/unit/test_quiet_logs.py` compiles the vendor's `UdpParser` from a copy of the
submodule with and without the patch (the host's C++ compiler, no ROS) and drives it with fault
messages in the real layout, one after a SOME/IP header, packets without a delimiter and an AT128
data packet; every patch must apply to the pinned submodule (`git apply --check`).

## Image and release

- Base: `ros:jazzy-ros-core-noble` as before, pinned by its multi-arch index digest
  `sha256:d0b8e70ceecc98a1d475c6b9ca96de9c90bf4e91e7163bf4c7543b794ff7d1f2` (Docker Hub,
  2026-11-21; tag updated 2026-11-20 06:18 UTC). A build from the bare tag that day used exactly
  this image. v1.0.5 was built from whatever the tag was then; that cannot be reproduced.
- Build steps unchanged otherwise (colcon Release, rviz2, `/entrypoint.sh`, default command); the
  contract adds `/opt/metrolla/hesai/` and the build-time `selfcheck`; `patches/sdk/` is applied
  to the copied SDK before colcon.
- **Release:** `.github/workflows/docker-build.yml` pushes
  `ghcr.io/metrolla-inc/hesai_driver:<tag>` (amd64 + arm64) **only for a pushed `v*` git tag**,
  refuses to overwrite a tag that already exists in the registry, and records the digest (job
  summary and the `image-digest` artifact). Pull requests build both platforms without logging in
  or pushing. Branch pushes no longer push anything (before: `ROS2/main`, `ROS2/dev` and `v*`
  branches pushed `:ros2-main`, `:ros2-dev`, `:v...`).

## Rules for agents working here

- Legacy mode must not change: `tests/legacy` compares every fleet environment with goldens made
  from the v1.0.5 entrypoint. Add a fleet environment there when a fleet's compose changes.
- A change of the contract changes a golden: regenerate on purpose (`REGEN=1`), read the diff,
  update the table above in the same commit.
- Vendor files: minimal changes, one commit each, with the reason. Recording playback changed the
  node's main loop and the ROS 2 cloud callback (only with `metrolla_recording` / a pcap source);
  the SDK submodule's commit is never changed: an SDK change is a patch in `patches/sdk/` (above),
  applied by the Dockerfile to its copy, and listed in the table.
- Every bug fix adds a regression test. Never push an image except through a tag.
