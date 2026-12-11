#!/bin/bash

SONG="${1:-sandstorm.mp3}"

trap 'stty sane' EXIT

ros2 run mentorpi_choreography choreography \
  --audio "$HOME/dance_ws/$SONG" \
  --audio-device plughw:CARD=Device,DEV=0 \
  --cmd-vel-topic /controller/cmd_vel \
  --energy 0.85 \
  --min-radius 0.4 \
  --max-speed 0.30 \
  --duty 0.9