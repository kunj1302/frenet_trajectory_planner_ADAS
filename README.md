# ENPM 818Z RWA3 + Final Project

## Group 2 Team Info
- Manas Desai (UID: <>)
- Pranav Deshakulkarni Manjunath (UID: <>)
- Kunj Nehal Golwala (UID: <>)
- Tirth Sadaria (UID: <>)
- Anirudh Swarankar (UID: 121150653)

## RWA3
Implement a behavioral planner using Behavior Trees that decides high-level driving maneuvers for an autonomous vehicle.

## Setup
### Carla client
```
pip3 install -r requirements.txt
python3 -m pip install carla==0.9.16
python3 -m pip install pygame
```
### Carla

Download Additional maps for Carla
```
# Step 1: Download Additional Maps
cd ~/Downloads
wget https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/AdditionalMaps_0.9.16.tar.gz
```
#### Docker
```
# Step 1.1: Create carla container
# terminal-1
docker run --name Carla --runtime=nvidia --net=host --user=$(id -u):$(id -g) --env=DISPLAY=$DISPLAY --env=NVIDIA_VISIBLE_DEVICES=all --env=NVIDIA_DRIVER_CAPABILITIES=all --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" -v ~/Downloads:/workspace/Import carlasim/carla:0.9.16 bash CarlaUE4.sh -nosound

# Step 1.2: Load Additional Maps
# terminal-2
docker exec -it Carla bash -c "./ImportAssets.sh"
docker restart Carla
```

#### Native
```
# Step 2.1: Navigate to your CARLA installation directory
cd /path/to/CARLA_0.9.16/Import
ln -snf AdditionalMaps_0.9.16.tar.gz ~/Downloads/AdditionalMaps_0.9.16.tar.gz
cd /path/to/CARLA_0.9.16/
./ImportAssets.sh

# Step 4: Restart CARLA
# Kill any running instance and start again
./CarlaUE4.sh <options>
```


## How to run ?

Run bt_nodes.py tests
```
python3 bt_nodes.py
```
Run behaviour tree unit tests
```
python3 test_behavior_tree.py
```
### Simulator - Standalone
LANE KEEP throughout the simulation.
```
# With visualization
python3 simulator.py --scenario empty

# Text-only mode
python3 simulator.py --scenario empty --no-viz --duration 20
```
FOLLOW VEHICLE throughout the simulation (no lane changes possible).

```
# With visualization
python3 simulator.py --scenario follow

# Text-only mode
python3 simulator.py --scenario follow --no-viz --duration 30
```

LANE CHANGE LEFT → LANE KEEP → LANE CHANGE RIGHT
```
# With visualization
python3 simulator.py --scenario overtake

# Text-only mode
python3 simulator.py --scenario overtake --no-viz --duration 40
```




### Simulator - Carla
Start carla
```
# docker
docker start carla

# native
./CarlaUE4.sh <options>
```

Verify setup
```
# workdir rwa3_starter/carla
python verify_setup.py
```

Reset Carla
```
# workdir rwa3_starter/carla
python3 reset_carla.py
```
LANE KEEP throughout
```
python3 carla_simulator.py --scenario empty --duration 60
```
FOLLOW behaviour
```
python3 carla_simulator.py --scenario follow --duration 60
```
OVERTAKE behaviour
```
python3 carla_simulator.py --scenario overtake --duration 90
```

## Results

### Behaviour Tree unite tests
```txt
============================================================
BEHAVIOR TREE UNIT TESTS
============================================================

--- Condition Node Tests ---

IsVehicleAhead:
  [PASS] No vehicle ahead -> FAILURE
  [PASS] Vehicle far (70m) -> FAILURE
  [PASS] Vehicle close and slow -> SUCCESS

IsVehicleSlow:
  [PASS] No vehicle -> FAILURE
  [PASS] Fast vehicle (29 m/s) -> FAILURE
  [PASS] Slow vehicle (22 m/s) -> SUCCESS

IsLaneChangeSafe:
  [PASS] Both clear -> SUCCESS, target=left
  [PASS] Only right clear -> SUCCESS, target=right
  [PASS] No lanes clear -> FAILURE

--- Action Node Tests ---

SetLaneKeepCommand:
  [PASS] behavior=lane_keep, d=0.0, v=31.0

SetFollowCommand:
  [PASS] behavior=follow_vehicle, v=21.0 (expected ~21.0)

SetLaneChangeCommand (left):
  [PASS] behavior=lane_change_left, d=3.5

SetLaneChangeCommand (right):
  [PASS] behavior=lane_change_right, d=-3.5

--- Behavior Planner Integration Tests ---

Empty road scenario:
  [PASS] Empty road -> lane_keep

Slow vehicle, left clear:
  [PASS] Slow vehicle, can pass -> lane_change_left

Vehicle ahead, lanes blocked:
  [PASS] Can't pass -> follow_vehicle

============================================================
RESULTS: 16 passed, 0 failed
============================================================

✅ All tests passed! Your implementation is correct.

```


### Standalone Simulator
NOTE: Colors may be off. Done to reduce gif file size
![Sim gif](rwa3_starter/results/readme_assets/sim.gif)

### Carla - LANE KEEP
![Carla lane keep](rwa3_starter/results/readme_assets/carla1.gif)

### Carla - FOLLOW
![Carla follow](rwa3_starter/results/readme_assets/carla2.gif)

### Carla - OVERTAKE
![Carla overtake](rwa3_starter/results/readme_assets/carla3.gif)

### Video link
- [DRIVE](https://drive.google.com/drive/folders/1Rsvdy8JnLirCMn_t1PPofWUzr5TbG_1h?usp=drive_link)

## Directory Stucture
```
├── behavior_tree.py
├── bt_nodes.py
├── carla
│   ├── carla_interface.py
│   ├── ...
├── README.md
├── requirements.txt
├── results
│   ├── readme_assets
│   │   ├── ...
│   └── test_output.txt
├── ...
```


## Final Project

## Setup

## How to run ?

## Implementation Notes

## Results