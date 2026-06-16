# REQUIREMENTS
* A reference baseline script should be supplied
* A scoring script should be supplied, otherwise teams may optimize different internal objectives.
* All CSV files should use decimal dots, not commas.
* The coordinate system and heading convention must be written explicitly in the brief.
* The exact rule for using bathymetry along the source-receiver path should be stated once and only
once.


# INFORMATION
 
# ASSUMPTIONS
1. target motion is provided, no need to solve target tracking ?????
2. Target depth is constant within each scenario.
3. Each scenario uses one fixed sound-speed profile
4. Each scenario uses one predefined bathymetric transect along the
direction of interest.
5. Bathymetry may vary along the transect; cross-track environmental variation is neglected.
6. no collision avoidance
7. no classification
8. no full 3D propagation field
9. no target depth changes.


# CONSTRAINTS
1. detection depends on
    - range to target
    - vehicle depth
    - self-noise
    - bathymetry (underwater topography)
2. A target is considered in contact when Detection Margin is non-negative for one decision step.



# OBJECTIVE
1. depth change decision: first only change depth to detect
## ONCE DETECTED
2. find path to improve target detection: change course, speed, and depth to keep target in detection range


# INPUT
* target track
* UUV initial state
* bathymetric transecT
* sound-speed profile
* band parameters
* UUV constraints

# OUTPUT
0. outputs course, speed, and depth decisions over time.
1. Time to first detection
2. Depth selected for first detection
3. Course, speed, and depth history after first detection
4. Detection margin over time
5. Contact time and post-detection average detection margin
6. Comparison against a simple non-adaptive baseline










# TASKS

1. design
    1.a define BASELINE for every scenarios
        next: implementation
    1.b define ALGORITHM
        next: implementation

2. define interface between scripts
    2.a simulation script
    2.c input reading script
    2.d output writing script
