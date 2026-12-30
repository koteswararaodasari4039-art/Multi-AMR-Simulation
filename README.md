# Multi-AMR Path Planning and Collision Avoidance Simulation

A Python-based multi-robot warehouse simulation that explores autonomous navigation, multi-agent path planning, dynamic replanning, and collision avoidance.

## Overview

This project simulates three Autonomous Mobile Robots (AMRs) navigating a warehouse environment containing static shelf obstacles and a moving forklift.

It combines multiple path-planning and collision-avoidance techniques to coordinate robot movement and evaluate fleet performance.

## Features

- **A* Pathfinding:** Heuristic-based grid navigation.
- **Conflict-Based Search (CBS):** Multi-agent path coordination with vertex and edge-swap conflict handling.
- **D* Lite:** Dynamic path replanning.
- **ORCA-inspired Collision Avoidance:** Local velocity adjustment for nearby robots.
- **Dynamic Obstacles:** Moving forklift simulation.
- **Deadlock Recovery:** CBS-based recovery mechanism.
- **Performance Dashboard:** Tracks completion, collisions, travel distance, and timing.
- **CSV Experiment Logging:** Exports experimental results for further analysis.

## Technologies

- Python 3.12
- Pygame
- NumPy
- Matplotlib

## Project Structure

```text
Multi-AMR-Simulation/
│
├── main.py
│
├── algorithms/
│   ├── __init__.py
│   ├── astar.py
│   ├── cbs.py
│   ├── dstar_lite.py
│   └── orca.py
│
└── results/
    ├── experiment_summary.csv
    └── experiment_*.csv
```

## Installation

### 1. Clone the repository

```bash
git clone YOUR_GITHUB_REPOSITORY_URL
cd Multi-AMR-Simulation
```

### 2. Create a virtual environment

```bash
python -m venv venv
```

Activate it on Windows:

```powershell
venv\Scripts\activate
```

### 3. Install dependencies

```bash
pip install pygame numpy matplotlib
```

### 4. Run the simulation

```bash
python main.py
```

## Simulation Controls

| Key | Action |
|---|---|
| Space | Pause / Resume |
| R | Reset simulation |
| E | Export experiment results |
| Esc | Exit |

## Algorithms

### A* Search
Finds a path from a robot's starting position to its destination using a heuristic search strategy.

### Conflict-Based Search
Coordinates multiple robots by detecting path conflicts and resolving them through constraints.

### D* Lite
Supports dynamic path replanning when the warehouse environment changes.

### ORCA-inspired Collision Avoidance
Adjusts preferred robot velocities based on nearby robots to reduce collision risk.

## Initial Experimental Results

The following results are from five initial runs, with one run at each forklift speed.

| Forklift speed | Completion rate | Average completion time |
|---:|---:|---:|
| 65 px/s | 100% | 69.20 s |
| 85 px/s | 100% | 65.67 s |
| 110 px/s | 100% | 63.26 s |
| 130 px/s | 100% | 62.31 s |
| 150 px/s | 100% | 62.50 s |

### Observations

- All three AMRs completed their tasks in all five recorded runs.
- The lowest average completion time was observed at 130 px/s.
- The lowest fleet distance was observed at 150 px/s.
- Two collision events were recorded in each run and require further investigation.

These results are preliminary and should not be interpreted as statistically conclusive.

## Performance Metrics

The simulation records:

- Task completion rate
- Number of collision events
- CBS recovery count
- Fleet travel distance
- Average completion time
- Total simulation time

Experimental results are exported as CSV files for analysis.

## Limitations

- Software-only simulation; no physical robot hardware is controlled.
- ORCA is implemented as an ORCA-inspired approach rather than a certified RVO2 implementation.
- Additional repeated experiments are required.
- Collision detection requires further validation.

## Future Improvements

- Benchmark CBS against independent A* planning.
- Add more AMRs and moving obstacles.
- Improve collision detection and deadlock handling.
- Evaluate energy consumption and throughput.
- Explore integration with Webots or ROS 2.

## Author

**Poorna Chandra Koteswara Rao**

B.Tech – Computer Science and Engineering (AI & ML)

## Open Source Practice

Learning Git and GitHub workflows
for Google Summer of Code 2027.