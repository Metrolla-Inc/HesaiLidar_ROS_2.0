# Changelog

All notable changes to the Hesai Lidar ROS2 Driver project will be documented in this file.

## [Unreleased] (next tag: v2.0.10-metrolla.4)

### Added
- **Recording playback in the contract** (`METROLLA_DRIVER_CONTRACT=1`): `RECORDING_FILE` (a classic little-endian microsecond pcap under `/var/lib/metrolla/recordings/`) makes the driver read the file (`source_type: 2`) instead of a sensor: no UDP socket, no PTC, no HTTP; same topic, frame and namespace as live; `SENSOR_IP` optional. `RECORDING_FORMAT` (`pcap` only, pcapng refused naming `editcap -F pcap`), `RECORDING_LOOP` (`1` default / `0`), `RECORDING_METADATA` (the unit's own angle-correction file, checked in the format the model's decoder parses; required for `jt128`), `RECORDING_STATE_FILE` (`/run/metrolla/recording-state/<name>.json`: `playing`/`ended`, loops done, start and end time, written atomically). The file is checked before the driver starts (magic, link type, a 64 MiB scan for packets to `DATA_PORT` naming the ports found, other sensors' packets, cut-short packets and records, the protocol against `LIDAR_MODEL`). With `RECORDING_LOOP=0` the node stays up after one play and logs `recording ended (played once)`. `TIME_MODE=host` is refused with a recording (the SDK would play it as fast as it can). The vendor SDK plays a file at about twice real time (its pacing loses every other sleep); the Metrolla cloud callback holds each cloud to its recorded time. `check`/`check --json` report recording mode. Legacy mode is unchanged. `RECORDING_` joins the strict "did you mean" prefixes.
- **sensor-tool `set-time`**: `sensor-tool set-time --ip A --source gps|ptp [--dry-run] --driver-stopped` sets the sensor's clock source alone (`ptp.clock_source`), so a clock source changed by `set-ptp` can be put back from the unit. HTTP `clock_source` where the sensor answers `pandar.cgi` (the XT32 class), PTC 0x1f elsewhere, in one PTC session; the PTP profile, transport and domain are left as they are. It reads first, sends nothing when the source is already as asked, reads back, and answers with the same JSON object and exit codes as the other commands.

## [1.5.1] - 2024-03-21

### Added
- **Multi-Arch Docker Build**: Added GitHub Actions workflow for building and pushing Docker images for both `linux/amd64` and `linux/arm64`.
- **Dynamic Configuration**: Added `entrypoint.sh` to dynamically configure the driver using environment variables (`SENSOR_IP`, `SENSOR_PORT`, `HOST_IP`, `LIDAR_MODEL`).
- **New Lidar Model Support**: Added dedicated configuration files and correction mapping for:
  - `JT128`
  - `XT32M2X`
  - `Pandar90E3X`
  - `QT128C2X`
  - `ATX`
  - `FT120`
  - `ET25`
  - `PandarQT`
  - `AT128E3X`
- **Docker Documentation**: Created `DOCKER_README.md` with detailed model mapping and deployment instructions.

### Changed
- **Config Baseline**: Synchronized `config/config.yaml` with `OT128.yaml` as the new baseline for Ethernet-based sensors.
- **Network Defaults**: Standardized `ptc_port` (9347) and `host_ip_address` (192.168.1.100) across all configuration files.
- **Correction Paths**: Updated all dedicated configuration files to use absolute paths pointing to the SDK's correction files within the Docker environment.
- **Dockerfile Improvements**: Added `libboost-all-dev` and `libyaml-cpp-dev` dependencies to the Docker image for reliable builds.

### Removed
- **Multicast Support**: Removed `multicast_ip_address` from all configuration files to focus on stable unicast communication.
- **Placeholders**: Removed custom placeholders from YAML files to ensure they remain valid and compatible with the standard ROS driver.
