# Maritime Security Hackathon 2026 – Autonomous UUV Acoustic Planner

An end-to-end simulator and adaptive mission planner developed during the Maritime Security Hackathon 2026 (Rome), organised by Fincantieri, Silicon Mountain, and Talent Garden.

The project addresses the challenge of autonomous underwater navigation for passive acoustic target detection. The simulator models underwater acoustics, environmental conditions, bathymetry, and UUV dynamics to evaluate how an autonomous underwater vehicle can acquire and maintain contact with a moving target while minimizing maneuvering costs and energy consumption.

The framework includes baseline strategies, an adaptive predictive planner, quantitative performance metrics, static visualizations, and animated mission replays.

## Challenge

The objective of the challenge was to design an autonomous navigation algorithm for an Unmanned Underwater Vehicle (UUV) operating with a passive acoustic sensor.

The mission was divided into two stages:

1. **Phase 1 – Initial acquisition**
   - The UUV could only change depth.
   - The objective was to achieve the first acoustic detection.

2. **Phase 2 – Detection-driven maneuvering**
   - Once the target was detected, the UUV could modify:
     - depth,
     - speed,
     - heading.

The objective was to maximize:
- time in contact,
- detection margin,
- target proximity,

while minimizing:
- maneuvering cost,
- energy consumption.


## Proposed Solution

Our solution follows a two-stage adaptive planning strategy.

### Phase 1: Environment-Aware Depth Selection

The vehicle initially performs depth-only maneuvers to reach the acoustically favorable layer indicated by the Sound Velocity Profile (SVP). This maximizes the probability of obtaining the first passive detection while respecting vehicle depth-rate constraints.

### Phase 2: Predictive Detection-Driven Planning

After the first detection, the controller switches to an adaptive planner.

At each decision step, the planner:

1. Predicts the future target position from the known target track.
2. Generates dynamically feasible candidate maneuvers:
   - speed,
   - heading,
   - depth.
3. Evaluates each candidate using:
   - acoustic propagation losses,
   - self-noise generation,
   - bathymetry penalties,
   - detection margin,
   - maneuvering energy.
4. Uses beam search to retain the most promising trajectories.

Candidate plans are ranked lexicographically according to:

1. Robust contact duration
2. Total contact time
3. Expected contact survival
4. Detection quality (Detection Margin)
5. Energy efficiency

The result is an environment-aware planner capable of maintaining acoustic contact significantly longer than non-adaptive baselines while remaining computationally lightweight and interpretable.


## Architecture

```
Scenario Data
      │
      ▼
Acoustic Model
      │
      ▼
Phase 1 Controller
      │
 First Detection
      │
      ▼
Predictive Beam-Search Planner
      │
      ▼
Trajectory Simulation
      │
      ├── Metrics
      ├── JSON Results
      ├── Static Plots
      └── Mission Animations
```

## Implemented Strategies

The repository includes three control strategies of increasing complexity, allowing direct comparison between non-adaptive and adaptive behaviors.

### `baseline-phase1`

**Static baseline (no adaptation).**

The UUV remains at its initial depth and follows its initial trajectory without performing any maneuver. This baseline represents the simplest possible behavior and provides a lower-bound reference for detection performance and energy consumption.

**Motivation:** Establish a naïve benchmark to quantify the benefits of any adaptive behavior.

---

### `baseline-phase2`

**Depth-only adaptation.**

During Phase 1, the UUV moves toward the acoustically favorable depth band defined by the sound-speed profile (SVP). Once the first detection occurs, the vehicle continues moving with constant speed and heading, without performing any further trajectory optimization.

**Motivation:** Isolate the contribution of environmental awareness (depth selection) while keeping the post-detection behavior intentionally simple.

---

### `proposal`

**Detection-driven adaptive planner.**

The UUV first reaches the favorable acoustic depth band. After the first target detection, it switches to an adaptive planner that jointly controls position, depth, speed, and heading. The planner exploits knowledge of the target trajectory and environmental conditions to maximize detection opportunities while minimizing maneuvering cost.

**Motivation:** Demonstrate how predictive, environment-aware planning can increase contact time and detection quality while remaining energy efficient.



## Installation

```bash
pip install -r requirements.txt
```

## Running the Simulator

By default, the experiment runner executes **all scenarios** (`SC1`-`SC4`) using **all available strategies** (`baseline-phase1`, `baseline-phase2`, and `proposal`). It automatically generates:

* Simulation data (`.json`)
* Static plots (`.png`)
* Mission animations (`.gif` and `.mp4`)

### Run All Experiments

```bash
python run_experiments.py
```

### Run a Single Scenario

```bash
python run_experiments.py --scenario SC4
```

### Run a Single Strategy

```bash
python run_experiments.py --scenario SC4  --strategy proposal
```

### Skip Animation Generation

```bash
python run_experiments.py --no-animation
```

### Select Animation Format

Generate only GIF animations:

```bash
python run_experiments.py --animation-format gif
```

Generate only MP4 animations:

```bash
python run_experiments.py --animation-format mp4
```

Generate both formats (default behaviour):

```bash
python run_experiments.py --animation-format both
```








## Repository Structure

``` tree
.
├── challenge_material/        # Original hackathon statement and supporting material
├── data/                      # Input CSV datasets 
├── guidelines/                # Competition rules and reference documentation
│
├── acoustic_model.py          # Acoustic equations (Range, NL, TL, Detection Margin)
├── data_loader.py             # Raw CSV loading utilities
├── scenario_manager.py        # Scenario-specific data access layer
├── uuv_controllers.py         # Phase-1 and Phase-2 control strategies
├── phase2_planner.py          # Adaptive trajectory planner used during tracking
├── simulation_plots.py        # Static plots generation
├── simulation_visualizer.py   # Animated mission replay and comparison dashboard
├── uuv_detection_simulator.py # `Main` simulation entry point
│
├── energy_formulation.md      # Energy model assumptions and equations
├── phase2_algorithm.md        # Notes about the adaptive planner
├── my_notes.md                # Development notes
│
├── requirements.txt
└── README.md
``` 

## Expected input data

```
data/
├── bands.csv
├── bathymetry_transects.csv
├── equations.csv
├── scenarios.csv
├── svp_guidance.csv
├── svp_profiles.csv
├── target_tracks.csv
└── uuv_constraints.csv
```

## Output Structure

```
simulation/
├── data/
│   ├── SC1_proposal_data.json
│   ├── SC1_baseline-phase2_data.json
│   └── ...
│
├── plots/
│   ├── SC1_proposal/
│   ├── SC1_baseline-phase2/
│   └── ...
│
└── animations/
    ├── SC1/
    │   ├── proposal_vs_baseline.mp4
    │   └── proposal_vs_baseline.gif
    │
    ├── SC2/
    │   ├── proposal_vs_baseline.mp4
    │   └── proposal_vs_baseline.gif
    │
    └── ...
```

## Simulation Workflow

```
CSV datasets
    ↓
Scenario Manager
    ↓
UUV Detection Simulator
    ↓
Acoustic Model
    ↓
UUV Controllers
    ↓
Phase-2 Planner
    ↓
JSON outputs + plots + animations
``` 