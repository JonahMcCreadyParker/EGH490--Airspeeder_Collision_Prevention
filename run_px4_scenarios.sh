#!/usr/bin/env bash
# Gazebo world: +X east, +Y north, +Z up.
# PX4 uses local NED internally.
set -Ee -o pipefail

SCRIPT=$(realpath "${BASH_SOURCE[0]}")
WORKSPACE=$(dirname "$SCRIPT")
PX4="$HOME/development/PX4-Autopilot"
MESSAGES="$HOME/development/px4_ros2_ws/install/setup.bash"
QGC="$HOME/Applications/QGroundControl.AppImage"
WORLD="$WORKSPACE/simulation/worlds/bend_px4.sdf"
SESSION="airspeeder_px4"

# Separate tmux server for this simulation.
mux() { tmux -L airspeeder_px4 "$@"; }

setup_ros() {
    source /opt/ros/jazzy/setup.bash
    source "$MESSAGES"
}

setup_gazebo() {
    setup_ros
    source "$PX4/build/px4_sitl_default/rootfs/gz_env.sh"
    if [[ "${BEND_DASHBOARD_CAMERAS:-0}" == 1 ]]; then
        local dashboard_config="$WORKSPACE/build/airspeeder_dashboard/dashboard_server.config"
        [[ -f "$dashboard_config" ]] || {
            printf 'Prepare camera support first: ./run_dashboard.sh --build-only\n' >&2
            return 1
        }
        export GZ_SIM_SERVER_CONFIG_PATH="$dashboard_config"
    fi
    if [[ -n "${BEND_REPLAY_CONFIG:-}" ]]; then
        export GZ_SIM_SERVER_CONFIG_PATH="$BEND_REPLAY_CONFIG"
    fi
    export GZ_SIM_RESOURCE_PATH="$WORKSPACE/simulation/models:${GZ_SIM_RESOURCE_PATH:-}"
    export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
}

wait_for_service() {
    local service=$1
    local deadline=$((SECONDS + 120))

    printf 'Waiting for %s ...\n' "$service"

    until timeout 3s gz service -i --service "$service" 2>/dev/null |
          grep -q 'Service providers'; do
        if (( SECONDS >= deadline )); then
            printf 'Timed out. Check the Gazebo window.\n' >&2
            return 1
        fi
        sleep 1
    done
}

worker() {
    case "$1" in
        agent)
            setup_ros
            exec MicroXRCEAgent udp4 -p 8888
            ;;

        qgc)
            exec "$QGC"
            ;;

        gazebo-race)
            WORLD="$WORKSPACE/simulation/worlds/bend_px4_race.sdf"
            GUI_CONFIG="$WORKSPACE/simulation/gui/bend_px4_race.config"
            worker gazebo
            ;;

        gazebo-replay)
            WORLD="${BEND_REPLAY_WORLD:?Missing prepared replay world}"
            worker gazebo
            ;;

        replay-clock)
            setup_ros
            exec /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge \
                --ros-args -p config_file:="$WORKSPACE/simulation/dashboard/replay_bridge.yaml"
            ;;

        gazebo)
            setup_gazebo
            set +m
            gz_process_group=

            cleanup_gazebo() {
                trap '' HUP INT TERM
                [[ -n "$gz_process_group" ]] || return 0

                kill -TERM -- "-$gz_process_group" 2>/dev/null || true

                for attempt in {1..50}; do
                    kill -0 -- "-$gz_process_group" 2>/dev/null || break
                    sleep 0.1
                done

                kill -KILL -- "-$gz_process_group" 2>/dev/null || true
                wait "$gz_process_group" 2>/dev/null || true
            }

            trap cleanup_gazebo EXIT
            trap 'exit 0' HUP INT TERM

            if [[ "${BEND_HEADLESS:-0}" == 1 ]]; then
                # Server + OGRE camera sensors, without a Gazebo application window.
                setsid gz sim -s -r --render-engine ogre -v 3 "$WORLD" &
            else
                setsid gz sim -r --render-engine ogre -v 3 \
                    --gui-config "${GUI_CONFIG:-$WORKSPACE/simulation/gui/bend_px4.config}" \
                    "$WORLD" &
            fi

            gz_process_group=$!
            wait "$gz_process_group"
            ;;

        clock)
            setup_ros
            if [[ "${BEND_HEADLESS:-0}" == 1 ]]; then
                exec /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge \
                    --ros-args -p config_file:="$WORKSPACE/simulation/dashboard/clock_bridge.yaml"
            fi
            exec ros2 run ros_gz_bridge parameter_bridge \
                '/world/bend_px4/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
                --ros-args -r /world/bend_px4/clock:=/clock
            ;;

        px4|px4-race1|px4-race2)
            local role=$1
            setup_gazebo
            source "$HOME/.venvs/px4-v1.16/bin/activate"

            wait_for_service /world/bend_px4/scene/info
            if [[ "${BEND_HEADLESS:-0}" != 1 ]]; then
                wait_for_service /gui/follow
            fi

            cd "$PX4"

            export PX4_GZ_STANDALONE=1
            export PX4_GZ_MODEL_POSE="-457.377991,-47.982540,4.875"
            export PX4_GZ_FOLLOW=1
            export PX4_GZ_FOLLOW_OFFSET_X=-4.46
            export PX4_GZ_FOLLOW_OFFSET_Y=-4.46
            export PX4_GZ_FOLLOW_OFFSET_Z=6

            if [[ "$role" == px4-race* ]]; then
                local instance=0
                [[ "$role" == px4-race2 ]] && instance=1
                export PX4_UXRCE_DDS_NS="vehicle_$((instance+1))"
                export PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500
                export PX4_GZ_SIM_RENDER_ENGINE=ogre
                unset PX4_GZ_FOLLOW
                if (( instance == 0 )); then
                    export PX4_GZ_FOLLOW=1
                else
                    export PX4_GZ_MODEL_POSE="-441.377991,-47.982540,4.875"
                    # Serialize spawning after the lead instance connects.
                    timeout 120s ros2 topic echo /vehicle_1/fmu/out/vehicle_status_v1 \
                        px4_msgs/msg/VehicleStatus --qos-reliability best_effort --once >/dev/null
                fi
                local state_dir="$HOME/.ros/airspeeder/px4_race/instance_$instance"
                mkdir -p "$state_dir"
                if [[ ! -f "$state_dir/parameters.bson" ]]; then
                    cp "$PX4/build/px4_sitl_default/rootfs/parameters.bson" "$state_dir/parameters.bson"
                fi
                # Known simulated sensor calibration; isolated from the single-drone params.
                export PX4_PARAM_CAL_MAG0_XOFF=0 PX4_PARAM_CAL_MAG0_YOFF=0 PX4_PARAM_CAL_MAG0_ZOFF=0
            fi

            if [[ "${BEND_HEADLESS:-0}" == 1 ]]; then
                unset PX4_GZ_FOLLOW
                export HEADLESS=1
            fi

            # Use Gazebo simulation time from startup.
            export PX4_PARAM_UXRCE_DDS_SYNCT=0
            # Experimental horizontal speed limit for the SITL lap.
            export PX4_PARAM_MPC_XY_VEL_ALL=-10
            export PX4_PARAM_MPC_XY_VEL_MAX=25

            set +m
            px4_process_group=

            cleanup_px4() {
                trap '' HUP INT TERM
                [[ -n "$px4_process_group" ]] || return 0

                kill -TERM -- "-$px4_process_group" 2>/dev/null || true

                for attempt in {1..50}; do
                    kill -0 -- "-$px4_process_group" 2>/dev/null || break
                    sleep 0.1
                done

                kill -KILL -- "-$px4_process_group" 2>/dev/null || true
                wait "$px4_process_group" 2>/dev/null || true
            }

            trap cleanup_px4 EXIT
            trap 'exit 0' HUP INT TERM

            if [[ "$role" == px4 ]]; then
                setsid make px4_sitl gz_x500 <&0 &
            else
                local px4_options=()
                # Background workers have no stdin; disable the interactive PX4
                # shell to prevent an EOF prompt loop consuming CPU and logs.
                [[ "${BEND_HEADLESS:-0}" == 1 ]] && px4_options+=(-d)
                setsid "$PX4/build/px4_sitl_default/bin/px4" \
                    "$PX4/build/px4_sitl_default/etc" -i "$instance" -w "$state_dir" "${px4_options[@]}" <&0 &
            fi
            px4_process_group=$!
            wait "$px4_process_group"
            ;;

        race)
            setup_ros
            cd "$WORKSPACE"
            exec /usr/bin/python3 scripts/px4_bend_race.py \
                --gap "${BEND_RACE_GAP_M:-14}" \
                --gap-amplitude "${BEND_RACE_GAP_AMPLITUDE_M:-8}" \
                --gap-period "${BEND_RACE_GAP_PERIOD_S:-60}" \
                --lateral-offset "${BEND_RACE_LATERAL_OFFSET_M:-1}" \
                --waypoint-radius "${BEND_RACE_WAYPOINT_RADIUS_M:-3}"
            ;;

        lap)
            setup_ros
            cd "$WORKSPACE"
            # Startup-only experiment settings; inherited by the tmux workers.
            exec /usr/bin/python3 scripts/px4_bend_lap.py \
                --ros-args -p use_sim_time:=true \
                -p waypoint_acceptance_radius_m:="${WAYPOINT_ACCEPTANCE_RADIUS_M:-2.5}" \
                -p trajectory_mode:="${BEND_TRAJECTORY_MODE:-smooth}" \
                -p route_corridor_m:="${BEND_ROUTE_CORRIDOR_M:-3.0}" \
                -p acceleration_feedforward:="${BEND_ACCELERATION_FEEDFORWARD:-true}" \
                -p lap_tangential_acceleration_mps2:="${BEND_LAP_ACCELERATION_MPS2:-1.75}"
            ;;
        route)
            setup_ros

            printf 'Waiting for PX4 telemetry before starting the route...\n'

            timeout 180s ros2 topic echo /fmu/out/vehicle_status_v1 \
                px4_msgs/msg/VehicleStatus \
                --qos-reliability best_effort --once >/dev/null

            cd "$WORKSPACE"

            exec /usr/bin/python3 scripts/px4_short_route.py \
                --ros-args -p use_sim_time:=true
            ;;

        *)
            printf 'Unknown worker: %s\n' "$1" >&2
            exit 2
            ;;
    esac
}

attach_session() {
    if [[ "${BEND_DETACHED:-0}" == 1 ]]; then
        printf "PX4 scenario running. Attach with: tmux -L airspeeder_px4 attach -t airspeeder_px4\n"
        exit 0
    fi
    exec tmux -L airspeeder_px4 attach-session -t "$SESSION"
}

case "${1:-}" in
    --worker)
        worker "${2:?Missing worker name}"
        exit
        ;;

    stop)
        if mux has-session -t "$SESSION" 2>/dev/null; then
            mux kill-session -t "$SESSION"
            printf 'PX4 test session stopped.\n'
        else
            printf 'No PX4 test session is running.\n'
        fi
        exit
        ;;

    "")
        ;;

    *)
        printf 'Usage: %s [stop]\n' "$0" >&2
        exit 2
        ;;
esac

command -v tmux >/dev/null || {
    printf 'Install tmux first: sudo apt install tmux\n' >&2
    exit 1
}

if [[ -n "${TMUX:-}" ]]; then
    printf 'Detach from tmux with Ctrl+B then D before running this launcher.\n' >&2
    exit 1
fi

if mux has-session -t "$SESSION" 2>/dev/null; then
    printf 'Reconnecting to the existing PX4 test session.\n'
    attach_session
fi

for file in "$MESSAGES" "$QGC" "$WORLD" \
    "$PX4/build/px4_sitl_default/rootfs/gz_env.sh" \
    "$HOME/.venvs/px4-v1.16/bin/activate"; do
    [[ -f "$file" ]] || {
        printf 'Missing file: %s\n' "$file" >&2
        exit 1
    }
done

setup_gazebo

command -v MicroXRCEAgent >/dev/null || {
    printf 'MicroXRCEAgent is not on PATH.\n' >&2
    exit 1
}

if ss -H -lun 'sport = :8888' | grep -q .; then
    printf 'UDP port 8888 is already in use. Stop the old Agent first.\n' >&2
    exit 1
fi

existing_topics=$(timeout 4s gz topic -l 2>/dev/null || true)

while IFS= read -r topic_name; do
    if [[ "$topic_name" =~ ^/world/([^/]+)/clock$ ]]; then
        world_name=${BASH_REMATCH[1]}

        service_info=$(timeout 3s gz service -i \
            --service "/world/$world_name/scene/info" \
            2>/dev/null || true)

        if [[ "$service_info" == *"Service providers"* ]]; then
            printf 'Gazebo world %s is still running. Stop it first.\n' \
                "$world_name" >&2
            exit 1
        fi
    fi
done <<< "$existing_topics"

if pgrep -f '[/]build/px4_sitl_default/bin/px4([[:space:]]|$)' >/dev/null; then
    printf 'An old PX4 instance is still running. Stop it first.\n' >&2
    exit 1
fi

printf '\nAirspeeder PX4 scenario selection\n\n'
printf '  1. Bend manual takeoff / hover / landing\n'
printf '  2. Bend automated 10 m out-and-back flight\n'
printf '  3. Bend complete clockwise lap (automatic flight)\n'
printf '  4. Bend two-vehicle race (variable gap and racing line)\n'
printf '  0. Exit\n\n'

choice=${BEND_SCENARIO:-}
if [[ -z "$choice" ]]; then
    read -r -p 'Select a scenario [1]: ' choice
fi
choice=${choice:-1}

case "$choice" in
    0)
        exit
        ;;
    1)
        ;;
    2|3|4)
        [[ -f "$WORKSPACE/scripts/px4_short_route.py" ]] || {
            printf 'Missing scripts/px4_short_route.py\n' >&2
            exit 1
        }
        ;;
    *)
        printf 'Invalid selection.\n' >&2
        exit 2
        ;;
esac

# Bend full-lap option v1
route_worker=route
if [[ "$choice" == 3 ]]; then
    route_worker=lap
    for file in "$WORKSPACE/scripts/px4_bend_lap.py" \
        "$WORKSPACE/scripts/bend_lap_geometry.py" \
        "$WORKSPACE/simulation/routes/bend_lap_path_raw.csv" \
        "$WORKSPACE/simulation/routes/bend_lap_surface_summary.json"; do
        [[ -f "$file" ]] || { printf 'Missing file: %s\n' "$file" >&2; exit 1; }
    done
fi

if [[ "$choice" == 4 ]]; then
    route_worker=race
    for file in scripts/px4_bend_race.py scripts/bend_race_geometry.py simulation/worlds/bend_px4_race.sdf simulation/gui/bend_px4_race.config; do
        [[ -f "$WORKSPACE/$file" ]] || { printf "Missing %s\n" "$file" >&2; exit 1; }
    done
fi

# exec 9> /tmp/airspeeder_px4_startup.log
# BASH_XTRACEFD=9
# set -x

trap 'status=$?; printf "Launcher failed at line %s (exit %s).\n" "$LINENO" "$status" >&2' ERR

# Configure windows before starting the simulation programs.
mux new-session -d -s "$SESSION" -n Agent bash --noprofile --norc
mux set-option -gw remain-on-exit on
mux set-option -gw automatic-rename off

mux respawn-window -k -t "$SESSION:Agent" \
    bash "$SCRIPT" --worker agent

workers="QGC:qgc Gazebo:gazebo Clock:clock PX4:px4"
if [[ "$choice" == 4 ]]; then
    workers="QGC:qgc Gazebo:gazebo-race Clock:clock PX4-1:px4-race1 PX4-2:px4-race2"
fi
for item in $workers; do
    name=${item%%:*}
    role=${item#*:}

    mux new-window -d -t "$SESSION:" -n "$name" \
        bash "$SCRIPT" --worker "$role"
done

if [[ "$choice" == 2 || "$choice" == 3 || "$choice" == 4 ]]; then
    mux new-window -d -t "$SESSION:" -n Route \
        bash "$SCRIPT" --worker "$route_worker"

    mux select-window -t "$SESSION:Route"
else
    mux select-window -t "$SESSION:PX4"
fi

trap - ERR
attach_session
