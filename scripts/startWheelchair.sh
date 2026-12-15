#!/bin/bash

session="wheelchair"

if tmux has-session -t "$session" 2>/dev/null; then
    echo "Wheelchair session already exists."
    exit 1
fi

tmux new-session -d -s "$session" -n main

tmux new-window -t "$session" -n gazebo
tmux new-window -t "$session" -n robot
tmux new-window -t "$session" -n controllers
tmux new-window -t "$session" -n monitor

tmux select-window -t "$session:main"

tmux attach-session -t "$session"
