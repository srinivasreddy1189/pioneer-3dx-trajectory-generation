# pioneer-3dx-trajectory-generation

This repository contains the MATLAB implementation used for the ENGP5501 individual project:

**Real-Time Trajectory Generation for an Autonomous Mobile Robot in a Dynamic Obstacle Environment**

The project develops a MATLAB-CoppeliaSim workflow for a Pioneer 3-DX mobile robot. The final implementation detects cuboid obstacles using a top-down orthographic vision sensor, converts the detected centroids into world-frame obstacle coordinates, and uses those obstacle positions inside a CasADi/IPOPT optimisation planner to generate an obstacle-aware reference path.

## Repository Contents

| File                              | Purpose                                                                                                                                                    |
| --------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `objectDetection.m`               | Verifies cuboid detection from the orthographic vision sensor.                                                                                             |
| `OptimalPlanner.m`                | Main planner function. Detects cuboid obstacles, builds the obstacle-position matrix, and solves the CasADi-based open-loop trajectory-generation problem. |
| `path_planning_execution_final.m` | Main driver script used to connect MATLAB to CoppeliaSim, read the robot pose, call the planner, and save planner outputs.                                 |
| `executePathPP.m`                 | Optional Pure Pursuit controller-interface file.                                                                                                           |
| `executePathPID.m`                | Optional PID controller-interface file.                                                                                                                    |

## Software Requirements

* MATLAB
* CoppeliaSim
* MATLAB Remote API files for CoppeliaSim
* CasADi for MATLAB
* IPOPT through CasADi
* Computer Vision Toolbox

## Notes

The implementation was developed and tested in simulation. The final reported results use a controlled CoppeliaSim environment with static cuboid obstacles and a top-down orthographic vision sensor. The planner generates an open-loop reference trajectory before execution.
