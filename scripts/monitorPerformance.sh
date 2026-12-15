#!/bin/bash

logDir="$HOME/ros2_ws/results/performance"
mkdir -p "$logDir"

logFile="$logDir/system_$(date +%Y%m%d_%H%M%S).log"

echo "Logging to $logFile"

while true; do
    {
        echo
        echo "========== $(date '+%Y-%m-%d %H:%M:%S') =========="

        uptime

        echo "--- CPU ---"
        ps -eo pid,comm,nlwp,%cpu,%mem --sort=-%cpu | head -12

        echo "--- Memory ---"
        free -h

        echo "--- Temperature ---"
        sensors | grep -E 'Package id 0|Core [0-9]'

        echo "--- CPU frequency ---"
        awk '/cpu MHz/ {sum += $4; count++} END {if (count) printf "Average: %.0f MHz\n", sum/count}' /proc/cpuinfo

    } >> "$logFile"

    sleep 2
done
