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










## Implementation Notes

## Results

### Standalone Simulator
![Sim gif](rwa3_starter/results/readme_assets/sim.gif)

### Carla - LANE KEEP
![Carla lane keep](rwa3_starter/results/readme_assets/carla1.gif)

### Carla - FOLLOW
![Carla follow](rwa3_starter/results/readme_assets/carla2.gif)

### Carla - OVERTAKE
![Carla overtake](rwa3_starter/results/readme_assets/carla3.gif)

## Video link
- [DRIVE](https://drive.google.com/drive/folders/1Rsvdy8JnLirCMn_t1PPofWUzr5TbG_1h?usp=drive_link)

## Final Project

## Setup

## How to run ?

## Implementation Notes

## Results