#!/usr/bin/env bash
# Start / stop the real-robot stack for Semantic traffic on the Pi (bringup + gateway), logs in ~/wt_logs.
#   ~/warotrans_tools/pi_run_semantic.sh start              BROKER=auto (default): the backend laptop is found by
#                                                           name / ICS address / LAN scan (broker_discovery.py)
#   BROKER=<ip|name> ~/warotrans_tools/pi_run_semantic.sh start   pin it
#   ~/warotrans_tools/pi_run_semantic.sh status | stop
#   ~/warotrans_tools/pi_run_semantic.sh restart            stop, then start again with the settings of the last start
#                                                           (SYSTEM_ACTION RESTART_STACK from the console runs this)
#   ~/warotrans_tools/pi_run_semantic.sh restart-camera     camera stream + evidence agent only (RESTART_CAMERA)
#   MODE=cloud ~/warotrans_tools/pi_run_semantic.sh start   AWS: MQTT over TLS to AWS IoT Core with this robot's thing
#                                                           certificate, evidence to the cloud Recorder. Reads
#                                                           ~/.config/warotrans/cloud.env (docs in tools/cloud.env.example);
#                                                           no broker discovery, no laptop.
# MOTORS defaults to false: odometry live, the ESP32 bridge writes no velocity. MOTORS=true is for a supervised run
# only, with a tested hardware E-stop in reach. BUNDLE selects the map (semantic bundle directory).
# EKF defaults to true since the 2026-11-11 lab (docs/LAB_CALIBRATION_2026-11-11.md): the BNO055 yaw is within ~1 % of
# the scan-match truth on ±90/180 deg turns, wheel yaw is off by up to 25 %. EKF=false falls back to wheel-only AMCL.
# AMCL's motion noise follows it, so the odometry source and what AMCL assumes about it cannot disagree.
set -uo pipefail
ACTION="${1:-status}"
# What the last start used, so restart / restart-camera (run by the gateway, without this shell's environment) start
# the same stack again. Never holds a secret: credentials stay in their own env files.
LAST_ENV="$HOME/.cache/warotrans/last_start.env"
BROKER_ASKED="${BROKER:-auto}"
BUNDLE="${BUNDLE:-$HOME/ros2_ws/src/warotrans_navigation/maps/map_one_v022}"
SRC="$HOME/ros2_ws/src"
LOGS="$HOME/wt_logs"
MOTORS="${MOTORS:-false}"
EKF="${EKF:-true}"
# Who this robot is: ROBOT_CODE and ROS_DOMAIN_ID in ~/.config/warotrans/rbt001.env (tools/rbt001.env.example; RBT-002
# has rbt002.env). Order: the calling environment, then this file, then the defaults below. Only these two keys are
# read: MOTORS and the like stay a deliberate choice of each start. restart keeps the last start's values, so after
# editing the file run stop, then start.
ROBOT_ENV="$HOME/.config/warotrans/rbt001.env"
if [[ -f "$ROBOT_ENV" ]]; then
  while IFS='=' read -r key value || [[ -n "$key" ]]; do
    value="${value%$'\r'}"
    case "$key" in
      ROBOT_CODE|ROS_DOMAIN_ID) [[ -n "${!key:-}" ]] || printf -v "$key" '%s' "$value" ;;
    esac
  done < "$ROBOT_ENV"
fi
ROBOT_CODE="${ROBOT_CODE:-RBT-001}"
# Evidence (camera recording during trips, uploads to the Recorder on the backend laptop, port 5095). CAMERA=false
# leaves the camera off; the credential WARO_EVIDENCE_TOKEN comes from ~/.config/warotrans/evidence.env (never a repo).
CAMERA="${CAMERA:-true}"
EVIDENCE_ENV="$HOME/.config/warotrans/evidence.env"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
MODE="${MODE:-lan}"
# Fault Injection Lab (/lab on the backend, Lab:Enabled there too): LAB_ENABLED=true makes the gateway obey lab faults
# (lidar stop, MQTT cut, a breakdown that holds the motors ...). Test robots only; kept for restart like the rest.
export LAB_ENABLED="${LAB_ENABLED:-false}"
CLOUD_ENV="$HOME/.config/warotrans/cloud.env"

# Camera + agent settings that differ between LAN (development) and cloud (production). Cloud mode overrides them in
# cloud_camera_profile(); the LAN values are the ones in the YAML files.
CAMERA_ARGS=()
AGENT_ARGS=()

# Production camera profile (deployment plan §8.2: a starting point, tuned by the measured upload rate). The camera's
# HTTP server listens on 127.0.0.1 only: the live view leaves the robot through the agent's outbound relay, never an
# open port. Overridable from cloud.env (WARO_CAMERA_*), the agent's recording metadata follows the same values.
cloud_camera_profile() {
  local w="${WARO_CAMERA_WIDTH:-640}" h="${WARO_CAMERA_HEIGHT:-480}" fps="${WARO_CAMERA_FPS:-8}"
  local q="${WARO_CAMERA_QUALITY:-70}"
  CAMERA_ARGS=(-p host:=127.0.0.1 -p width:="$w" -p height:="$h" -p framerate:="$fps" -p quality:="$q")
  AGENT_ARGS=(-p width:="$w" -p height:="$h" -p framerate:="$fps"
              -p quota_gb:="${WARO_SPOOL_QUOTA_GB:-2.0}"
              -p upload_rate_limit_mbytes_per_s:="${WARO_UPLOAD_MBYTES_PER_S:-0.5}"
              -p environment:="$WARO_ENVIRONMENT" -p deployment_generation:="$WARO_DEPLOYMENT_GENERATION")
}

# A host the robot must not use in production: loopback, mDNS / internal names, private and link-local addresses.
is_local_host() {
  local h="${1,,}"
  [[ -z "$h" || "$h" == localhost || "$h" == *.local || "$h" == *.lan || "$h" == *.internal ]] && return 0
  [[ "$h" =~ ^(127\.|10\.|192\.168\.|169\.254\.|172\.(1[6-9]|2[0-9]|3[01])\.) ]] && return 0
  [[ "$h" == *:* && ( "$h" == ::1 || "$h" == fe80:* || "$h" == fc* || "$h" == fd* ) ]] && return 0
  return 1
}

# Secret files must be readable by the owner only (S10).
require_private() {
  local f="$1" mode
  mode=$(stat -c '%a' "$f" 2>/dev/null) || { echo "cannot stat $f"; exit 2; }
  [[ "$mode" =~ ^[0-7]00$ ]] || { echo "$f is mode $mode: chmod 600 $f"; exit 2; }
}

start_camera() {
  # Needs SRC, LOGS, ROBOT_CODE, BUNDLE, RECORDER_URL and the ROS environment. nice 10: navigation keeps the CPU.
  setsid nohup nice -n 10 ros2 run warotrans_camera camera_stream --ros-args --params-file "$SRC/warotrans_camera/config/camera_rbt001.yaml" \
    "${CAMERA_ARGS[@]}" > "$LOGS/camera_${ROBOT_CODE}.log" 2>&1 < /dev/null &
  if [[ -f "$EVIDENCE_ENV" ]]; then
    set -a; source "$EVIDENCE_ENV"; set +a
    setsid nohup nice -n 10 ros2 run warotrans_evidence_agent evidence_agent --ros-args       --params-file "$SRC/warotrans_evidence_agent/config/evidence_agent_rbt001.yaml"       -p recorder_url:="$RECORDER_URL" -p robot_code:="$ROBOT_CODE"       -p map_version_code:="$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['mapCode'])" "$BUNDLE/semantic_manifest.json")"       "${AGENT_ARGS[@]}" > "$LOGS/evidence_${ROBOT_CODE}.log" 2>&1 < /dev/null &
  else
    echo "no $EVIDENCE_ENV (WARO_EVIDENCE_TOKEN=...): camera live only, no evidence recording"
  fi
}

case "$ACTION" in
  start)
    # The laptop's address changes with the network; a name is kept as a name (MQTT and the agent re-resolve it).
    case "$MODE" in
      cloud)
        [[ -f "$CLOUD_ENV" ]] || { echo "MODE=cloud needs $CLOUD_ENV (see tools/cloud.env.example)"; exit 2; }
        set -a; source "$CLOUD_ENV"; set +a
        IOT_DIR="${WARO_IOT_DIR:-$HOME/.config/warotrans/iot}"
        export WARO_MQTT_TLS=true WARO_MQTT_PORT="${WARO_MQTT_PORT:-8883}"
        export WARO_MQTT_CERT_FILE="${WARO_MQTT_CERT_FILE:-$IOT_DIR/$ROBOT_CODE.cert.pem}"
        export WARO_MQTT_KEY_FILE="${WARO_MQTT_KEY_FILE:-$IOT_DIR/$ROBOT_CODE.private.key}"
        export WARO_MQTT_CA_FILE="${WARO_MQTT_CA_FILE:-$IOT_DIR/AmazonRootCA1.pem}"
        for f in "$WARO_MQTT_CERT_FILE" "$WARO_MQTT_KEY_FILE" "$WARO_MQTT_CA_FILE"; do
          [[ -f "$f" ]] || { echo "MODE=cloud: missing $f"; exit 2; }
        done
        [[ -n "${WARO_MQTT_HOST:-}" && -n "${WARO_RECORDER_URL:-}" ]]           || { echo "$CLOUD_ENV must set WARO_MQTT_HOST (IoT ATS endpoint) and WARO_RECORDER_URL"; exit 2; }
        # Command expiry allows 2 s of clock skew: without a synchronised clock every command would be refused.
        if [[ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" != "yes" ]]; then
          echo "clock not NTP-synchronised (chrony): run tools/install_chrony.sh --cloud and wait"; exit 2
        fi
        BROKER="$WARO_MQTT_HOST"; RECORDER_URL="$WARO_RECORDER_URL"
        # Production preflight (deployment plan §8.3): no lab faults, no LAN / local endpoints, an explicit
        # environment + deployment generation (the evidence spool is kept per generation), the map the fleet expects,
        # and secret files nobody else can read.
        # Lab faults in cloud mode only when explicitly allowed as well (owner decision 2026-12-09, defence demo; the
        # production Host also needs Lab:AllowInProduction).
        [[ "$LAB_ENABLED" == "false" || "${LAB_ALLOW_CLOUD:-false}" == "true" ]]           || { echo "MODE=cloud refuses LAB_ENABLED=$LAB_ENABLED (set LAB_ALLOW_CLOUD=true too)"; exit 2; }
        is_local_host "$WARO_MQTT_HOST" && { echo "MODE=cloud: WARO_MQTT_HOST=$WARO_MQTT_HOST is a local/LAN address"; exit 2; }
        [[ "$WARO_RECORDER_URL" == https://* ]] || { echo "MODE=cloud: WARO_RECORDER_URL must be https://"; exit 2; }
        RECORDER_HOST="${WARO_RECORDER_URL#https://}"; RECORDER_HOST="${RECORDER_HOST%%[/:]*}"
        is_local_host "$RECORDER_HOST" && { echo "MODE=cloud: WARO_RECORDER_URL points at a local/LAN host"; exit 2; }
        export WARO_ENVIRONMENT="${WARO_ENVIRONMENT:-prod}"
        [[ "$WARO_ENVIRONMENT" =~ ^[a-z0-9-]{2,16}$ ]] || { echo "WARO_ENVIRONMENT must be a short lowercase name"; exit 2; }
        [[ "${WARO_DEPLOYMENT_GENERATION:-}" =~ ^[A-Za-z0-9._-]{1,32}$ ]]           || { echo "$CLOUD_ENV must set WARO_DEPLOYMENT_GENERATION (e.g. g1; changes only on an incompatible reset)"; exit 2; }
        export WARO_DEPLOYMENT_GENERATION
        [[ -n "${WARO_MAP_CODE:-}" ]] || { echo "$CLOUD_ENV must set WARO_MAP_CODE (the map the fleet runs)"; exit 2; }
        require_private "$CLOUD_ENV"; require_private "$WARO_MQTT_KEY_FILE"
        [[ -f "$EVIDENCE_ENV" ]] && require_private "$EVIDENCE_ENV"
        cloud_camera_profile
        ;;
      lan)
        BROKER=$(BROKER="${BROKER:-auto}" python3 "$HOME/warotrans_tools/broker_discovery.py" resolve --retry-s 30)       || { echo "backend not found (MQTT 1883): start the backend or give BROKER=<ip>"; exit 2; }
        RECORDER_URL="http://$BROKER:5095"
        ;;
      *) echo "MODE must be lan or cloud"; exit 2 ;;
    esac
    [[ -f "$BUNDLE/semantic_manifest.json" ]] || { echo "no bundle at $BUNDLE"; exit 2; }
    if [[ "$MODE" == "cloud" ]]; then
      BUNDLE_MAP=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['mapCode'])" "$BUNDLE/semantic_manifest.json")
      [[ "$BUNDLE_MAP" == "$WARO_MAP_CODE" ]]         || { echo "bundle $BUNDLE is map $BUNDLE_MAP, cloud.env expects $WARO_MAP_CODE: give BUNDLE=<that map>"; exit 2; }
    fi
    if [[ "$(systemctl is-active warotrans-teleop 2>/dev/null)" == "active" ]]; then
      echo "warotrans-teleop is running (owns the ESP32 port, drives /cmd_vel): sudo systemctl stop warotrans-teleop"
      exit 2
    fi
    if pgrep -f 'warotrans_bringup navigation.launch.py' >/dev/null; then echo "already running"; exit 2; fi
    mkdir -p "$LOGS"
    set +u; source /opt/ros/jazzy/setup.bash; source "$HOME/ros2_ws/install/setup.bash"; set -u
    case "$EKF" in
      true) AMCL_PARAMS="$SRC/warotrans_localization/config/amcl.yaml" ;;
      false) AMCL_PARAMS="$SRC/warotrans_localization/config/amcl_wheel_only.yaml" ;;
      *) echo "EKF must be true or false"; exit 2 ;;
    esac
    echo "robot_code=$ROBOT_CODE domain=$ROS_DOMAIN_ID motors_enabled=$MOTORS ekf=$EKF bundle=$BUNDLE mode=$MODE broker=$BROKER lab=$LAB_ENABLED env=${WARO_ENVIRONMENT:-dev} generation=${WARO_DEPLOYMENT_GENERATION:-}"
    setsid nohup ros2 launch warotrans_bringup navigation.launch.py \
      map:="$BUNDLE/map.yaml" lanes_json:="$BUNDLE/lanes.json" \
      extra_params_file:="$SRC/warotrans_navigation/config/nav2_params_lane_aware.yaml;$SRC/warotrans_navigation/config/nav2_params_fleet.yaml;$SRC/warotrans_navigation/config/nav2_params_rbt001.yaml" \
      enable_costmap_filters:=true keepout_mask:="$BUNDLE/keepout.yaml" speed_mask:="$BUNDLE/speed.yaml" \
      enable_authority_gate:=true motors_enabled:="$MOTORS" start_foxglove:=false \
      enable_ekf:="$EKF" amcl_params_file:="$AMCL_PARAMS" \
      > "$LOGS/bringup_${ROBOT_CODE}.log" 2>&1 < /dev/null &
    setsid nohup ros2 launch warotrans_fleet fleet.launch.py \
      params_file:="$SRC/warotrans_fleet/config/robot_gateway_semantic.yaml" \
      semantic_manifest:="$BUNDLE/semantic_manifest.json" mqtt_host:="$BROKER" \
      robot_code:="$ROBOT_CODE" \
      > "$LOGS/gateway_${ROBOT_CODE}.log" 2>&1 < /dev/null &
    if [[ "$CAMERA" == "true" ]]; then
      start_camera
    fi
    mkdir -p "$(dirname "$LAST_ENV")"
    {
      printf 'BUNDLE=%q\n' "$BUNDLE"; printf 'MOTORS=%q\n' "$MOTORS"; printf 'EKF=%q\n' "$EKF"
      printf 'ROBOT_CODE=%q\n' "$ROBOT_CODE"; printf 'ROS_DOMAIN_ID=%q\n' "$ROS_DOMAIN_ID"; printf 'CAMERA=%q\n' "$CAMERA"
      printf 'MODE=%q\n' "$MODE"; printf 'BROKER=%q\n' "$BROKER_ASKED"; printf 'RECORDER_URL=%q\n' "$RECORDER_URL"
      printf 'LAB_ENABLED=%q\n' "$LAB_ENABLED"; printf 'LAB_ALLOW_CLOUD=%q\n' "${LAB_ALLOW_CLOUD:-false}"
    } > "$LAST_ENV"
    # Follow the laptop if its address changes mid-session: 3 missed MQTT checks -> resolve again -> stop/start
    # (same environment). The restart runs detached because stop kills this watcher.
    # Cloud: IoT Core has a fixed name, paho reconnects by itself; nothing to follow.
    if [[ "$MODE" == "lan" ]]; then
    mkdir -p "$HOME/.cache/warotrans"; echo "$BROKER" > "$HOME/.cache/warotrans/broker"
    setsid nohup python3 "$HOME/warotrans_tools/broker_discovery.py" watch --state "$HOME/.cache/warotrans/broker"       --on-change "setsid nohup bash -c 'BROKER=auto $0 stop; sleep 3; BROKER=auto $0 start' >> $LOGS/broker_watch_${ROBOT_CODE}.log 2>&1 < /dev/null &"       >> "$LOGS/broker_watch_${ROBOT_CODE}.log" 2>&1 < /dev/null &
    fi
    echo started
    ;;
  stop)
    # Bracketed patterns: an SSH command line that mentions these names must not match (it would kill itself).
    pkill -INT -f 'ros2 launch warotrans[_]' 2>/dev/null
    sleep 6
    pkill -INT -f 'camera_strea[m]|evidence_agen[t]' 2>/dev/null
    pkill -f 'broker_discovery.py watc[h]' 2>/dev/null
    pkill -f 'esp32_bridge_nod[e]|wheel_odom_nod[e]|robot_gateway_nod[e]|cmd_vel_authority_gat[e]|collision_monito[r]|velocity_smoothe[r]|controller_serve[r]|planner_serve[r]|behavior_serve[r]|bt_navigato[r]|waypoint_followe[r]|nav2_amc[l]|/amc[l]|map_serve[r]|lifecycle_manage[r]|costmap_filte[r]|rplida[r]|robot_state_publishe[r]|battery_monitor_nod[e]|recovery_guar[d]|bno055_nod[e]|ekf_nod[e]' 2>/dev/null
    sleep 1
    pgrep -af 'warotrans|nav2|rplidar|amcl' | grep -v pi_run_semantic | grep -v pgrep | cut -c1-100 || true
    echo stopped
    ;;
  restart)
    [[ -f "$LAST_ENV" ]] || { echo "no $LAST_ENV: start the stack by hand once"; exit 2; }
    "$0" stop
    sleep 3
    set -a; source "$LAST_ENV"; set +a
    exec "$0" start
    ;;
  restart-camera)
    [[ -f "$LAST_ENV" ]] || { echo "no $LAST_ENV: start the stack by hand once"; exit 2; }
    set -a; source "$LAST_ENV"; set +a
    [[ "$CAMERA" == "true" ]] || { echo "the stack was started with CAMERA=false"; exit 2; }
    if [[ "$MODE" == "cloud" ]]; then
      set -a; source "$CLOUD_ENV"; set +a
      export WARO_ENVIRONMENT="${WARO_ENVIRONMENT:-prod}"
      cloud_camera_profile
    fi
    pkill -INT -f 'camera_strea[m]|evidence_agen[t]' 2>/dev/null
    sleep 3
    pkill -KILL -f 'camera_strea[m]|evidence_agen[t]' 2>/dev/null
    mkdir -p "$LOGS"
    set +u; source /opt/ros/jazzy/setup.bash; source "$HOME/ros2_ws/install/setup.bash"; set -u
    start_camera
    echo "camera restarted"
    ;;
  status)
    pgrep -af 'ros2 launch|esp32_bridge|robot_gateway|authority_gate|amcl' | grep -v pgrep | cut -c1-110
    ;;
  *) echo "usage: $0 start|stop|restart|restart-camera|status"; exit 2;;
esac
