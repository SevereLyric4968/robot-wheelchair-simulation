#!/usr/bin/env bash
set -eo pipefail

scriptDir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd -- "$scriptDir/.." && pwd)"
configDir="$workspace/experiments/configs"

if [ "$#" -ne 1 ]; then
    echo "Usage: $0 <DMP|AMP|ADW|AMA|ADW_T1|ADW_T2>"
    exit 1
fi

configLabel="${1^^}"

case "$configLabel" in
    DMP) configFile="navfn_dijkstra.yaml" ;;
    AMP) configFile="navfn_astar.yaml" ;;
    ADW) configFile="dwb.yaml" ;;
    AMA) configFile="navfn_astar_adaptive.yaml" ;;
    ADW_T1) configFile="dwb_sim_time_1_0.yaml" ;;
    ADW_T2) configFile="dwb_sim_time_2_0.yaml" ;;
    *)
        echo "Unknown configuration: $configLabel"
        exit 1
        ;;
esac

configPath="$configDir/$configFile"

if [ ! -f "$configPath" ]; then
    echo "Configuration not found: $configPath"
    exit 1
fi

if [ ! -f "$workspace/install/setup.bash" ]; then
    echo "Workspace setup not found: $workspace/install/setup.bash" >&2
    echo "Build the workspace with colcon first." >&2
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"

echo "======================================"
echo "Starting Nav2"
echo "Configuration: $configLabel"
echo "Parameters: $configPath"
echo "======================================"

exec ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=true \
    params_file:="$configPath"
