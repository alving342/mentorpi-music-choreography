
# Music-Driven Robot Choreography on the MentorPi

Final Project – CIIC 5995 Robotics  
University of Puerto Rico at Mayagüez (UPRM)  
Fall 2026

## Team Members

- Jorge Burgos
- Abdiel Cotto
- Alvin Gutiérrez

## Project Overview

This project implements autonomous robot choreography using ROS 2 and music analysis on the HiWonder MentorPi A1 robot. The system analyzes an audio file and generates a sequence of movements based on the tempo, beats, energy, and other musical characteristics of the song.

The objective is to demonstrate how a mobile robot can synchronize its movements with music without manually programming a choreography for each song.

## Features

- Automatic music analysis using Librosa.
- Tempo estimation and beat detection.
- Movement selection based on energy, spectral brightness, and onset strength.
- Choreography synchronized with music playback.
- Curved movements adapted to Ackermann steering.
- Forward and reverse movements.
- LiDAR-based obstacle detection.
- Keyboard controls to start and stop the choreography.
- Configurable movement parameters.
- Support for different audio files.
- Cached audio analysis for faster subsequent executions.

## System Architecture

The system operates through the following stages:

1. An audio file is loaded and analyzed using Librosa.
2. Musical characteristics and beat timestamps are extracted.
3. The choreography algorithm selects movements based on the extracted characteristics.
4. A movement timeline is generated.
5. A ROS 2 node publishes velocity commands to the MentorPi.
6. The robot executes the choreography while the music plays.

```text
Audio File
    |
    v
Librosa Audio Analysis
    |
    v
Choreography Planning
    |
    v
ROS 2 Choreography Node
    |
    v
/controller/cmd_vel
    |
    v
MentorPi A1
```

## Music Analysis

Librosa is used to extract the following musical characteristics:

| Characteristic | Description |
| --- | --- |
| Tempo (BPM) | Estimates the speed of the song. |
| Beat timestamps | Identifies when musical beats occur. |
| RMS energy | Measures the intensity of the audio signal. |
| Spectral centroid | Measures the brightness of the sound. |
| Onset strength | Measures sudden changes in the audio signal. |

These characteristics are used by the choreography algorithm to determine the type, speed, and timing of the robot's movements.

## Adaptations for the MentorPi

The original project was designed for HiWonder JetRover robots. Several modifications were made to adapt the choreography to the MentorPi A1:

- Adapted the system for a single robot.
- Replaced robotic arm gestures with mobile base movements.
- Adapted movements to the Ackermann steering configuration.
- Replaced in-place rotations with curved trajectories.
- Reduced the turning radius of several movements.
- Increased movement durations to produce more noticeable turns.
- Added LiDAR-based obstacle detection.
- Configured audio playback through a USB audio device.
- Added a shell script to simplify execution and parameter configuration.

## Requirements

### Hardware

- HiWonder MentorPi A1
- Raspberry Pi onboard computer
- LiDAR sensor
- USB audio output device or speaker

### Software

- Ubuntu/Linux
- ROS 2 Humble
- Python 3
- Docker
- Librosa
- NumPy
- SoundFile
- ALSA audio utilities
- Colcon

## Repository Structure

```text
dance_ws/
├── src/
│   ├── mentorpi_choreography/
│   └── mentorpi_dance/
├── launch/
│   └── dance.launch.py
├── tools/
│   └── analyze_song.py
├── dance.sh
├── .gitignore
└── README.md
```

The `mentorpi_choreography` package contains the main file-based choreography implementation used for the physical robot demonstration.

The `mentorpi_dance` package contains additional implementations for offline and live beat-based choreography.

## Installation and Build

Place the repository inside the MentorPi's Docker container as `~/dance_ws`.

Source the ROS 2 environment and the existing MentorPi workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

Install the required Python libraries if they are not already installed:

```bash
python3 -m pip install librosa numpy soundfile
```

Build the workspace:

```bash
cd ~/dance_ws

colcon build --symlink-install --packages-select mentorpi_choreography mentorpi_dance

source install/setup.bash

chmod +x dance.sh
```

## Running the Project

Connect to the Raspberry Pi using SSH:

```bash
ssh pi@raspberrypi.local
```

Enter the MentorPi Docker container:

```bash
docker exec -it -u ubuntu MentorPi bash
```

Source the required environments:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/dance_ws/install/setup.bash
```

Navigate to the workspace:

```bash
cd ~/dance_ws
```

Place an MP3 file inside the workspace and execute:

```bash
./dance.sh song.mp3
```

Wait for the program to finish analyzing the song before starting the choreography.

### Keyboard Controls

| Key | Action |
| --- | --- |
| Enter | Start the choreography |
| S | Stop the choreography |
| Ctrl+C | Terminate the program |

## Adding a New Song

From Windows PowerShell, transfer the audio file to the Raspberry Pi:

```powershell
scp "$env:USERPROFILE\Downloads\song.mp3" pi@raspberrypi.local:~/
```

Copy the file into the MentorPi Docker container:

```powershell
ssh pi@raspberrypi.local "docker cp /home/pi/song.mp3 MentorPi:/home/ubuntu/dance_ws/"
```

Inside the robot's Docker container, execute:

```bash
cd ~/dance_ws
./dance.sh song.mp3
```

The system automatically analyzes the new song and generates its choreography. Rebuilding the workspace is not required when adding new songs.

Audio files are not included in this repository.

## Configurable Parameters

Movement parameters can be modified directly in `dance.sh`.

| Parameter | Description |
| --- | --- |
| `--energy` | Controls the overall movement speed scale. |
| `--min-radius` | Sets the minimum commanded turning radius in meters. |
| `--max-speed` | Limits the linear velocity in meters per second. |
| `--duty` | Controls the fraction of the allocated beat interval spent moving. |
| `--audio-device` | Specifies the audio output device. |
| `--cmd-vel-topic` | Specifies the ROS 2 velocity command topic. |

Additional parameters are available in the choreography node, including the audio synchronization offset, startup delay, and obstacle stopping distance.

Changes to `dance.sh` do not require rebuilding the ROS 2 packages.

## ROS 2 Topics

| Topic | Message Type | Purpose |
| --- | --- | --- |
| `/controller/cmd_vel` | `geometry_msgs/msg/Twist` | Publishes linear and angular velocity commands. |
| `/scan_raw` | `sensor_msgs/msg/LaserScan` | Receives LiDAR measurements for obstacle detection. |

## Safety and Limitations

The system uses LiDAR measurements to detect nearby obstacles and prevent certain movements when an obstacle is detected.

The MentorPi A1 uses Ackermann steering and cannot rotate in place. Rotational gestures are therefore implemented using curved trajectories.

The choreography uses timed velocity commands rather than closed-loop position control. As a result, the robot may not return exactly to its initial position after each movement.

The robot should be operated in a clear area under supervision, with the ability to stop it at any time.

## Acknowledgments

This project is based on the following repository:

[Music-Aware Robot Choreography ROS 2](https://github.com/abhiramvishal/music-aware-robot-choreography-ros2)

The original project was developed as an academic project at Macquarie University.

The music analysis and movement classification approach were adapted from the original implementation. Our modifications focus on adapting the choreography to the HiWonder MentorPi A1, its Ackermann steering configuration, and its ROS 2 environment.

## License and Academic Use

This repository was prepared for educational purposes as part of the CIIC 5995 Robotics course at the University of Puerto Rico at Mayagüez.

The original project identifies its intended use as academic and educational. Rights to the original implementation remain with its respective copyright holders.

No additional license is granted for third-party code included in this repository. Redistribution is subject to the applicable permissions of the original copyright holders.
