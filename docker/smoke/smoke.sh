#!/usr/bin/env bash
# Smoke tier of the Hesai driver image (TESTING.md). Needs Docker, python3 and sudo (one loopback
# address). Usage: docker/smoke/smoke.sh IMAGE [OLD_IMAGE]
#
#   1. Image facts: entrypoint, command and user are what the fleets run today.
#   2. Legacy mode: each fleet environment of tests/legacy/cases gives, in the real image, the
#      entrypoint output, rendered config.yaml and node-read config.yaml of its golden. With
#      OLD_IMAGE (the released image, e.g. hesai_driver:v1.0.5) the same is compared with it.
#   3. Contract refusals and checks: stdout/stderr byte-identical to tests/regression/golden (the
#      synthetic recordings of xt32_pcap.py mounted at /var/lib/metrolla/recordings for the
#      recording cases, as the regression tier builds them).
#   4. Contract run as the product does it (uid 97000, read-only root, tmpfs /tmp, cap-drop ALL,
#      no-new-privileges, host network and IPC) with a synthetic PandarXT-32 (fake_xt32.py):
#      PointCloud2 on /east/lidar_points, calibration and firetime files loaded, clean stop. The
#      stream starts with 10 s of fault messages (0xCD 0xDC, 200 a second, as an AT128 sends them
#      to the data port) and two packets a second without a delimiter: the fault messages are
#      skipped without a warning (counted in the first-cloud line), the others still warn; one
#      "first cloud" line and no line per cloud.
#   5. sensor-tool is in the image and answers a usage error with its one JSON object, run with
#      the host's own container options. No sensor is contacted.
#   6. Recording playback (RECORDING_FILE): fake_xt32.py's packets written as a classic pcap
#      (xt32_pcap.py), the image run as the product runs it but with --network none: PointCloud2
#      on the live topic at the recording's own pace across loops, no socket on the data or PTC
#      port, the rendered file equal to check's, the state file (RECORDING_STATE_FILE) counting
#      loops; a single play (RECORDING_LOOP=0) logs "recording ended (played once)" once, writes
#      the "ended" state and the container keeps running; a pcapng file is refused with exit 1.
set -euo pipefail

IMAGE=${1:?usage: smoke.sh IMAGE [OLD_IMAGE]}
OLD_IMAGE=${2:-}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
SENSOR_IP=192.168.1.201
WORK=$(mktemp -d)
NAME=hesai-smoke-$$
FAILED=0

fail() { echo "SMOKE FAIL: $*" >&2; FAILED=1; }
ok() { echo "ok: $*"; }
# expect MESSAGE COMMAND...: ok when the command succeeds, a failure otherwise.
expect() { local msg=$1; shift; if "$@"; then ok "$msg"; else fail "$msg"; fi; }
cleanup() {
    docker rm -f "$NAME" "$NAME-replay" "$NAME-once" >/dev/null 2>&1 || true
    sudo ip addr del "$SENSOR_IP/32" dev lo >/dev/null 2>&1 || true
    rm -rf "$WORK"
}
trap cleanup EXIT

# Read KEY=VALUE lines of a case file into docker -e arguments (skips comments and "argv:").
env_args() {
    local line
    ENV_ARGS=()
    while IFS= read -r line; do
        [[ -z "$line" || "$line" == \#* || "$line" == argv:* ]] && continue
        ENV_ARGS+=(-e "$line")
    done < "$1"
}

# ---------------------------------------------------------------------------------------------
echo "== 1. image facts"
facts=$(docker image inspect "$IMAGE" --format '{{json .Config.Entrypoint}} {{json .Config.Cmd}} user={{.Config.User}}')
echo "$facts"
[[ "$facts" == '["/entrypoint.sh"] ["ros2","launch","hesai_ros_driver","start.py"] user=' ]] \
    || fail "entrypoint, command or user changed: $facts"

# ---------------------------------------------------------------------------------------------
echo "== 2. legacy mode, fleet environments"
SHARE=/hesai_ws/install/hesai_ros_driver/share/hesai_ros_driver/config/config.yaml
# shellcheck disable=SC2016  # expanded by the shell inside the container
DUMP='echo "@@@ exec: $0 $*"; echo "@@@ LD_LIBRARY_PATH=$LD_LIBRARY_PATH"; echo "@@@ live"; cat '"$SHARE"'; echo "@@@ node-reads"; cat /hesai_ws/src/config/config.yaml'
legacy_dump() {  # IMAGE CASE -> stdout of entrypoint + dump
    env_args "$2"
    docker run --rm "${ENV_ARGS[@]}" "$1" bash -c "$DUMP" ros2 launch hesai_ros_driver start.py
}
for case in "$REPO"/tests/legacy/cases/*.env; do
    stem=$(basename "$case" .env)
    legacy_dump "$IMAGE" "$case" > "$WORK/$stem.new" 2>&1 || fail "$stem: exit $?"
    python3 - "$WORK/$stem.new" "$REPO/tests/legacy/golden/$stem.json" "$stem" <<'PY' || FAILED=1
import json, sys
out = open(sys.argv[1]).read()
golden = json.load(open(sys.argv[2]))
stem = sys.argv[3]
head, _, rest = out.partition("@@@ exec: ")
live = rest.split("@@@ live\n", 1)[1].split("@@@ node-reads\n", 1)
problems = []
if head != golden["stdout"] + golden["stderr"]:
    problems.append(f"entrypoint output {head!r} != golden {golden['stdout'] + golden['stderr']!r}")
if live[0] != golden["live_config_yaml"]:
    problems.append("rendered config.yaml differs from the golden")
if live[1] != golden["node_reads_config_yaml"]:
    problems.append("the config.yaml the node reads differs from the golden")
ld = rest.split("@@@ LD_LIBRARY_PATH=", 1)[1].split("\n", 1)[0]
if not ld.endswith(golden["exec"]["env"]["LD_LIBRARY_PATH"].lstrip(":")):
    problems.append(f"LD_LIBRARY_PATH {ld!r} does not end like the golden's")
for p in problems:
    print(f"SMOKE FAIL: legacy {stem}: {p}", file=sys.stderr)
if not problems:
    print(f"ok: legacy {stem}: entrypoint output and both config.yaml files equal the golden")
sys.exit(1 if problems else 0)
PY
    if [[ -n "$OLD_IMAGE" ]]; then
        legacy_dump "$OLD_IMAGE" "$case" > "$WORK/$stem.old" 2>&1 || true
        if diff -u "$WORK/$stem.old" "$WORK/$stem.new"; then
            ok "legacy $stem identical to $OLD_IMAGE"
        else
            fail "legacy $stem differs from $OLD_IMAGE (diff above)"
        fi
    fi
done

# ---------------------------------------------------------------------------------------------
echo "== 3. contract: check and refusals in the image equal the host-side goldens"
mkdir -m 0755 "$WORK/fixtures"
python3 "$HERE/xt32_pcap.py" fixtures "$WORK/fixtures"
for case in "$REPO"/tests/regression/cases/*.env; do
    stem=$(basename "$case" .env)
    env_args "$case"
    set +e
    docker run --rm -v "$WORK/fixtures:/var/lib/metrolla/recordings:ro" "${ENV_ARGS[@]}" "$IMAGE" check \
        > "$WORK/$stem.out" 2> "$WORK/$stem.err"
    code=$?
    set -e
    {
        printf 'exit %s\n--- stdout\n' "$code"
        cat "$WORK/$stem.out"
        printf -- '--- stderr\n'
        cat "$WORK/$stem.err"
    } > "$WORK/$stem.golden"
    if diff -u "$REPO/tests/regression/golden/$stem.golden" "$WORK/$stem.golden"; then
        ok "contract $stem (exit $code)"
    else
        fail "contract $stem differs from its golden (diff above)"
    fi
done

set +e
docker run --rm -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=xt32 -e "SENSOR_IP=$SENSOR_IP" "$IMAGE" bash -l \
    > /dev/null 2> "$WORK/cmd.err"
code=$?
set -e
expect "unknown command refused (exit $code)" grep -q "unknown command" "$WORK/cmd.err"
expect "unknown command exits 1" test "$code" = 1

set +e
docker run --rm --read-only --user 97000:97000 -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=xt32 \
    -e "SENSOR_IP=$SENSOR_IP" "$IMAGE" > /dev/null 2> "$WORK/ro.err"
code=$?
set -e
expect "read-only root without a writable /tmp refused: $(cat "$WORK/ro.err")" grep -q "cannot write" "$WORK/ro.err"
expect "read-only root without a writable /tmp exits 1" test "$code" = 1

# ---------------------------------------------------------------------------------------------
echo "== 4. contract run with a synthetic PandarXT-32"
CONTRACT_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=hesai-xt32 -e "SENSOR_IP=$SENSOR_IP"
              -e SENSOR_ID=east -e HOST_IP=192.168.1.100/24 -e FRAME_ID=hesai_east
              -e ROS_LOCALHOST_ONLY=1)
RESTRICT=(--network host --ipc host --user 97000:97000 --read-only --tmpfs /tmp
          --cap-drop ALL --security-opt no-new-privileges:true
          -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/ros/log)
sudo ip addr add "$SENSOR_IP/32" dev lo
docker run -d --name "$NAME" "${RESTRICT[@]}" "${CONTRACT_ENV[@]}" "$IMAGE" > /dev/null
sleep 3
[[ "$(docker inspect -f '{{.State.Running}}' "$NAME")" == true ]] || fail "driver not running"
uid=$(docker exec "$NAME" sh -c 'stat -c %u /proc/1')
expect "driver runs as uid $uid (97000)" test "$uid" = 97000
comm=$(docker exec "$NAME" cat /proc/1/comm)
expect "PID 1 is the driver ($comm)" test "$comm" = hesai_ros_drive
docker run --rm "${CONTRACT_ENV[@]}" "$IMAGE" check | sed '$d' > "$WORK/expected.yaml"
docker exec "$NAME" cat /tmp/hesai/config.yaml > "$WORK/actual.yaml"
expect "/tmp/hesai/config.yaml in the container equals check's render" \
    diff -u "$WORK/expected.yaml" "$WORK/actual.yaml"

python3 "$HERE/fake_xt32.py" --sensor-ip "$SENSOR_IP" --data-port 2368 --ptc-port 9347 \
    --host 127.0.0.1 --seconds 40 --lead-in 10 --fault-hz 200 > "$WORK/fake.log" 2>&1 &
FAKE=$!
set +e
docker run --rm "${RESTRICT[@]}" -e ROS_LOCALHOST_ONLY=1 -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" \
    -c 'source /opt/ros/jazzy/setup.bash && python3 /smoke/check_cloud.py /east/lidar_points hesai_east --clouds 3 --timeout 60' \
    > "$WORK/check.json"
code=$?
set -e
cat "$WORK/check.json"
expect "3 PointCloud2 on /east/lidar_points decoded from synthetic packets (exit $code)" test "$code" = 0
wait "$FAKE" || true
cat "$WORK/fake.log"
docker logs "$NAME" > "$WORK/driver.log" 2>&1
grep -E "hesai-driver:|correction|firetime|ptc" "$WORK/driver.log" | head -20
expect "angle correction file loaded" grep -q "Parser correction file success!" "$WORK/driver.log"
expect "firetime file loaded" grep -q "Open firetime file success!" "$WORK/driver.log"
if grep -q "load firetime error\|Open correction file failed" "$WORK/driver.log"; then
    fail "calibration load error in the log"
fi
# Quiet log: fault messages before the decoder are not warned (200 a second would give ~2,000
# warnings in 10 s), packets without a delimiter still are, and no line per cloud. Each packet
# without a delimiter can warn twice: once itself, and once for the SDK's own receive-timeout
# packet (lidar.cc: after a non-fault packet, the next 1 ms select timeout queues a packet starting
# 00 00 while the stream is only fault messages 5 ms apart), plus one timeout before the stream.
nodelim=$(sed -n 's/.* \([0-9]*\) packets without a delimiter$/\1/p' "$WORK/fake.log")
warned=$(grep -c "Packet with invaild delimiter" "$WORK/driver.log" || true)
expect "packets without a delimiter still warned, fault messages not ($warned warnings for ${nodelim:-?} such packets, 1-$((2 * ${nodelim:-0} + 2)) allowed)" \
    test "${nodelim:-0}" -ge 1 -a "$warned" -ge 1 -a "$warned" -le $((2 * ${nodelim:-0} + 2))
grep "hesai-driver: first cloud:" "$WORK/driver.log" || true
expect "one first-cloud line" test "$(grep -c "hesai-driver: first cloud: frame " "$WORK/driver.log")" = 1
skipped=$(sed -n 's/.*; \([0-9]*\) fault-message packets skipped before it;.*/\1/p' "$WORK/driver.log")
expect "fault messages before the decoder skipped and counted (${skipped:-none})" test "${skipped:-0}" -ge 1
expect "no log line per cloud" bash -c "! grep -q '^frame:[0-9]* points:' '$WORK/driver.log'"
docker stop -t 10 "$NAME" > /dev/null
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME")
expect "stopped by SIGTERM, not SIGKILL (exit $code)" test "$code" != 137

# ---------------------------------------------------------------------------------------------
echo "== 5. sensor-tool is in the image and answers as the host runs it"
# The host's own options (metrolla-edge, sensor.program). A usage error contacts nothing: the
# tool must still print its one JSON object and exit 1.
tool_out=$(docker run --rm --network host --read-only --cap-drop ALL --security-opt no-new-privileges:true \
    --user 65534:65534 --pids-limit 64 --memory 256m --tmpfs /tmp:size=8m --entrypoint sensor-tool "$IMAGE" probe) && tool_code=0 || tool_code=$?
expect "sensor-tool exits 1 for a usage error (exit $tool_code)" test "$tool_code" = 1
expect "sensor-tool prints one JSON object of interface 1: $tool_out" python3 -c '
import json, sys
answer = json.loads(sys.argv[1])
assert (answer["sensor_tool"], answer["vendor"], answer["command"], answer["outcome"], answer["exit_code"]) == (1, "hesai", "probe", "refused", 1)
' "$tool_out"

# ---------------------------------------------------------------------------------------------
echo "== 6. recording playback (RECORDING_FILE): a synthetic PandarXT-32 pcap, no network"
mkdir -m 0755 "$WORK/rec"
python3 "$HERE/xt32_pcap.py" "$WORK/rec/xt32.pcap" --packets 7500       # 3 s: 30 revolutions
python3 "$HERE/xt32_pcap.py" "$WORK/rec/xt32-once.pcap" --packets 2500  # 1 s
python3 "$HERE/xt32_pcap.py" "$WORK/rec/xt32.pcapng" --packets 30 --format pcapng
chmod 0644 "$WORK/rec/xt32.pcap" "$WORK/rec/xt32-once.pcap" "$WORK/rec/xt32.pcapng"
# The state directory the product mounts writable (the root file system is read-only).
mkdir -m 0777 "$WORK/state"
# The product's restrictions, but no network at all: the driver must not need a sensor.
NONET=(--network none --ipc host --user 97000:97000 --read-only --tmpfs /tmp --cap-drop ALL
       --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -e ROS_HOME=/tmp/ros
       -e ROS_LOG_DIR=/tmp/ros/log -v "$WORK/rec:/var/lib/metrolla/recordings:ro"
       -v "$WORK/state:/run/metrolla/recording-state")
REPLAY_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=hesai-xt32 -e SENSOR_ID=east -e FRAME_ID=hesai_east
            -e RECORDING_FILE=/var/lib/metrolla/recordings/xt32.pcap -e RECORDING_FORMAT=pcap
            -e RECORDING_STATE_FILE=/run/metrolla/recording-state/east.json)
docker run -d --name "$NAME-replay" "${NONET[@]}" "${REPLAY_ENV[@]}" "$IMAGE" > /dev/null
set +e
# The observer joins the driver's network namespace (loopback only). 40 clouds from a 3 s file:
# the file is played more than once (RECORDING_LOOP defaults to 1), at no more than 15 Hz.
docker run --rm --network "container:$NAME-replay" --ipc host --user 97000:97000 --read-only --tmpfs /tmp \
    --cap-drop ALL --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -e ROS_HOME=/tmp/ros \
    -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" -c \
    'source /opt/ros/jazzy/setup.bash && python3 /smoke/check_cloud.py /east/lidar_points hesai_east --clouds 40 --timeout 120 --max-rate 15' \
    > "$WORK/replay-check.json"
code=$?
set -e
grep -E '"(topic|rate_hz|problems)"' "$WORK/replay-check.json" || true
python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(json.dumps(d["problems"]))' "$WORK/replay-check.json" || true
expect "40 PointCloud2 on /east/lidar_points from a 3 s recording (looped), --network none, at most 15 Hz (exit $code)" test "$code" = 0
comm=$(docker exec "$NAME-replay" cat /proc/1/comm || true)
expect "PID 1 is the driver ($comm)" test "$comm" = hesai_ros_drive
docker run --rm -v "$WORK/rec:/var/lib/metrolla/recordings:ro" "${REPLAY_ENV[@]}" "$IMAGE" check | sed '$d' \
    > "$WORK/replay-expected.yaml"
docker exec "$NAME-replay" cat /tmp/hesai/config.yaml > "$WORK/replay-actual.yaml" || true
expect "/tmp/hesai/config.yaml in the container equals check's render" \
    diff -u "$WORK/replay-expected.yaml" "$WORK/replay-actual.yaml"
expect "the render reads the file (source_type 2) in a loop" \
    bash -c "grep -qx '      source_type: 2' '$WORK/replay-actual.yaml' && grep -qx '        pcap_play_in_loop: true' '$WORK/replay-actual.yaml'"
# No socket on the data port (UDP 2368 = 0x0940) or the PTC port (TCP 9347 = 0x2483) in the
# driver's namespace: nothing bound for data, no PTC connection.
docker exec "$NAME-replay" cat /proc/net/tcp /proc/net/tcp6 /proc/net/udp /proc/net/udp6 > "$WORK/sockets.txt" \
    || fail "cannot read the driver's socket tables (not running?)"
expect "no socket on port 2368 or 9347 in the driver's namespace" \
    bash -c "! awk '{print \$2, \$3}' '$WORK/sockets.txt' | grep -Eq ':(0940|2483)( |\$)'"
docker logs "$NAME-replay" > "$WORK/replay.log" 2>&1
grep -E "hesai-driver:|correction|firetime|pcap|ptc" "$WORK/replay.log" | head -12 || true
expect "the start line names the recording and no sensor" \
    grep -q "hesai-driver: Hesai PandarXT-32 recording /var/lib/metrolla/recordings/xt32.pcap (pcap, loop), data port 2368, correction of the image, no sensor contacted" "$WORK/replay.log"
expect "angle correction file loaded from the image" grep -q "Parser correction file success!" "$WORK/replay.log"
expect "firetime file loaded" grep -q "Open firetime file success!" "$WORK/replay.log"
expect "the pcap file opened" bash -c "! grep -Eq 'open pcap file error|Not a valid .pcap file|Fail to open .pcap file' '$WORK/replay.log'"
cat "$WORK/state/east.json" || true
expect "the state file says playing, at least one loop done" python3 -c '
import json, sys
d = json.load(open(sys.argv[1]))
assert d["state"] == "playing" and d["loops_done"] >= 1 and d["started_at"].endswith("Z") and "ended_at" not in d, d
' "$WORK/state/east.json"
docker stop -t 10 "$NAME-replay" > /dev/null || true
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME-replay")
expect "recording playback stopped by SIGTERM, not SIGKILL (exit $code)" test "$code" != 137
docker rm -f "$NAME-replay" > /dev/null
# RECORDING_LOOP=0: the node plays the 1 s file once, logs one line, writes "ended" and stays up
# (a restart policy must not replay it by accident).
docker run -d --name "$NAME-once" "${NONET[@]}" "${REPLAY_ENV[@]}" \
    -e RECORDING_FILE=/var/lib/metrolla/recordings/xt32-once.pcap -e RECORDING_LOOP=0 \
    -e RECORDING_STATE_FILE=/run/metrolla/recording-state/once.json "$IMAGE" > /dev/null
for _ in $(seq 1 60); do
    grep -qs '"ended"' "$WORK/state/once.json" && break
    sleep 1
done
sleep 5
docker logs "$NAME-once" > "$WORK/once.log" 2>&1
cat "$WORK/state/once.json" || true
expect "RECORDING_LOOP=0: the log says 'recording ended (played once)' exactly once" \
    test "$(grep -cx 'recording ended (played once)' "$WORK/once.log")" = 1
expect "RECORDING_LOOP=0: the state file says ended, 1 play" python3 -c '
import json, sys
d = json.load(open(sys.argv[1]))
assert d["state"] == "ended" and d["loops_done"] == 1 and d["started_at"].endswith("Z") and d["ended_at"].endswith("Z"), d
' "$WORK/state/once.json"
expect "RECORDING_LOOP=0: the container is still running after the end" \
    test "$(docker inspect -f '{{.State.Running}}' "$NAME-once")" = true
expect "RECORDING_LOOP=0: the vendor's end-of-pcap exit did not run" bash -c "! grep -q 'pcap(s) end' '$WORK/once.log'"
docker stop -t 10 "$NAME-once" > /dev/null || true
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME-once")
expect "RECORDING_LOOP=0: stopped by SIGTERM after the end, not SIGKILL (exit $code)" test "$code" != 137
docker rm -f "$NAME-once" > /dev/null 2>&1 || true
set +e
docker run --rm "${NONET[@]}" -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=xt32 \
    -e RECORDING_FILE=/var/lib/metrolla/recordings/xt32.pcapng -e RECORDING_FORMAT=pcap "$IMAGE" \
    > /dev/null 2> "$WORK/pcapng.err"
code=$?
set -e
cat "$WORK/pcapng.err"
expect "a pcapng recording is refused, exit 1 ($code)" test "$code" = 1
expect "the refusal is one line naming RECORDING_FILE and editcap" \
    bash -c "test \$(wc -l < '$WORK/pcapng.err') = 1 && grep -q \"refusing to start: RECORDING_FILE='/var/lib/metrolla/recordings/xt32.pcapng' is a pcapng file.*editcap -F pcap\" '$WORK/pcapng.err'"

if [[ $FAILED != 0 ]]; then
    if [[ -f "$WORK/replay.log" ]]; then echo "== recording playback log"; cat "$WORK/replay.log"; fi
    if [[ -f "$WORK/once.log" ]]; then echo "== single play log"; cat "$WORK/once.log"; fi
    echo "== driver log"; cat "$WORK/driver.log"
    echo "SMOKE FAILED"
    exit 1
fi
echo "SMOKE PASSED"
