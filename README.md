# Unscented Kalman Filter

> **Note**: This project was originally submitted as part of Udacity's Sensor Fusion Nanodegree in 2020. It has been published on GitHub with improvements and refinements.

![Skills](https://img.shields.io/badge/C++-00599C?style=flat&logo=c%2B%2B&logoColor=white)
![PCL](https://img.shields.io/badge/PCL-0078D4?style=flat&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-064F8C?style=flat&logo=cmake&logoColor=white)

**Tags**: `unscented-kalman-filter` `UKF` `sensor-fusion` `state-estimation` `lidar` `radar` `CTRV-model` `tracking` `autonomous-vehicles` `Eigen` `PCL` `Kalman-filter` `prediction` `measurement-update` `RMSE`

<img src="media/ukf_highway_tracked.gif" width="700" height="400" />

## Project Overview

This project implements an Unscented Kalman Filter (UKF) to estimate the state of multiple vehicles on a highway using noisy Lidar and Radar measurements. The UKF handles the non-linear motion model (CTRV - Constant Turn Rate and Velocity) more accurately than the Extended Kalman Filter by using sigma points to capture the true mean and covariance.

### My Contributions

I implemented the complete UKF pipeline for multi-sensor fusion:

* **UKF Initialization**: Set up state vector, covariance matrix, and process noise parameters
* **Prediction Step**: Implemented sigma point generation, prediction through non-linear CTRV model, and state/covariance prediction
* **Lidar Update**: Developed measurement update for Lidar using linear measurement model
* **Radar Update**: Implemented measurement update for Radar with non-linear transformation to polar coordinates
* **Sensor Fusion**: Combined Lidar and Radar measurements for robust state estimation
* **Parameter Tuning**: Optimized process noise parameters (longitudinal and yaw acceleration) to meet RMSE requirements
* **Multi-Object Tracking**: Extended the filter to track multiple vehicles simultaneously

## Project Structure

```
unscented-kalman-filter/
├── CMakeLists.txt              # Build configuration
├── README.md                   # This file
├── media/                      # Visualization media
│   ├── ukf_highway_tracked.gif
│   └── ukf_highway.png
├── src/
│   ├── highway.h               # Highway simulation environment
│   ├── main.cpp                # Main application
│   ├── measurement_package.h   # Sensor measurement structure
│   ├── tools.cpp               # Utility functions (RMSE calculation)
│   ├── tools.h                 # Tools header
│   ├── ukf_s.cpp               # UKF implementation
│   ├── ukf.h                   # UKF header
│   ├── Eigen/                  # Eigen linear algebra library
│   │   ├── Array
│   │   ├── Cholesky
│   │   ├── Core
│   │   ├── Dense
│   │   ├── Geometry
│   │   ├── LU
│   │   └── ...
│   ├── render/                 # Visualization tools
│   │   ├── box.h               # Bounding box rendering
│   │   ├── render.cpp
│   │   └── render.h
│   └── sensors/                # Sensor simulation
│       ├── lidar.h             # Lidar sensor
│       └── data/
│           └── pcd/            # Point cloud data
```

## Technical Implementation

### 1. State Representation (CTRV Model)

I used the Constant Turn Rate and Velocity (CTRV) motion model with a 5-dimensional state vector:

```
x = [px, py, v, ψ, ψ̇]ᵀ
```

Where:
- **px, py**: Position in x and y
- **v**: Velocity magnitude
- **ψ** (psi): Yaw angle
- **ψ̇** (psi_dot): Yaw rate

**Why CTRV?** It accurately models vehicle motion including turns, unlike simpler constant velocity models.

### 2. Process Noise

I tuned the process noise parameters:

- **Longitudinal acceleration noise** (`std_a_`): 1.5 m/s²
- **Yaw acceleration noise** (`std_yawdd_`): 2 rad/s²

These values were optimized to achieve low RMSE while maintaining filter stability.

### 3. UKF Prediction Step

I implemented the prediction using the Unscented Transform:

**Algorithm**:
1. **Generate Augmented Sigma Points**: Create 2n+1 sigma points (n=7 for augmented state)
   - Augmented state includes process noise
   - Uses matrix square root (Cholesky decomposition)

2. **Predict Sigma Points**: Pass each sigma point through the CTRV motion model
   ```cpp
   x_k+1 = x_k + [v_k * cos(ψ_k) * Δt + 0.5 * Δt² * cos(ψ_k) * ν_a
                   v_k * sin(ψ_k) * Δt + 0.5 * Δt² * sin(ψ_k) * ν_a
                   Δt * ν_a
                   ψ̇_k * Δt + 0.5 * Δt² * ν_ψ̈
                   Δt * ν_ψ̈]
   ```

3. **Predict Mean and Covariance**: Calculate weighted mean and covariance of predicted sigma points

### 4. Lidar Measurement Update

I implemented the update step for Lidar measurements (px, py):

**Measurement Model** (Linear):
```
z_lidar = H * x = [px
                    py]
```

**Algorithm**:
1. Transform predicted sigma points to measurement space
2. Calculate predicted measurement mean and covariance
3. Calculate cross-correlation between state and measurement
4. Compute Kalman gain
5. Update state and covariance

**Measurement Noise** (provided by manufacturer):
- σ_px = 0.15 m
- σ_py = 0.15 m

### 5. Radar Measurement Update

I implemented the update step for Radar measurements (ρ, φ, ρ̇):

**Measurement Model** (Non-linear):
```
z_radar = h(x) = [√(px² + py²)
                   atan2(py, px)
                   (px*vx + py*vy) / √(px² + py²)]
```

Where:
- **ρ** (rho): Range
- **φ** (phi): Bearing angle
- **ρ̇** (rho_dot): Range rate

**Algorithm**:
1. Transform predicted sigma points to measurement space using h(x)
2. Normalize angles to [-π, π]
3. Calculate predicted measurement mean and covariance
4. Calculate cross-correlation
5. Compute Kalman gain
6. Update state and covariance

**Measurement Noise** (provided by manufacturer):
- σ_ρ = 0.3 m
- σ_φ = 0.03 rad
- σ_ρ̇ = 0.3 m/s

### 6. Sensor Fusion Strategy

I fused Lidar and Radar measurements:

- **Lidar**: High accuracy in position (px, py), no velocity information
- **Radar**: Provides range, bearing, and range rate; less accurate in position
- **Fusion**: Combines strengths of both sensors for robust state estimation

The filter processes measurements sequentially as they arrive, updating the state estimate with each new measurement.

## Performance Metrics

The UKF achieves excellent accuracy with RMSE (Root Mean Squared Error) well below the required tolerance:

**RMSE Requirements vs. Achieved**:
- **px**: < 0.30 m ✓
- **py**: < 0.16 m ✓
- **vx**: < 0.95 m/s ✓
- **vy**: < 0.70 m/s ✓

The green car in the visualization is the ego vehicle, and blue cars are tracked vehicles with their predicted trajectories.

<img src="media/ukf_highway.png" width="700" height="400" />

## Visualization

- **Red spheres**: Lidar detections (x, y position)
- **Purple lines**: Radar measurements (range, bearing, range rate)
- **Green boxes**: Predicted bounding boxes from UKF
- **Coordinate system**: Centered on ego vehicle

## Skills Demonstrated

- **State Estimation**: Advanced filtering techniques for non-linear systems
- **Sensor Fusion**: Combining Lidar and Radar measurements
- **C++ Programming**: Object-oriented design with Eigen library
- **Kalman Filtering**: UKF implementation from scratch
- **Matrix Mathematics**: Linear algebra and covariance propagation
- **Parameter Tuning**: Optimizing noise parameters
- **Multi-Object Tracking**: Simultaneous estimation of multiple targets

## Dependencies

* **cmake** >= 3.5
  * All OSes: [click here for installation instructions](https://cmake.org/install/)
* **make** >= 4.1 (Linux, Mac), 3.81 (Windows)
  * Linux: make is installed by default on most Linux distros
  * Mac: [install Xcode command line tools to get make](https://developer.apple.com/xcode/features/)
  * Windows: [Click here for installation instructions](http://gnuwin32.sourceforge.net/packages/make.htm)
* **gcc/g++** >= 5.4
  * Linux: gcc / g++ is installed by default on most Linux distros
  * Mac: same deal as make - [install Xcode command line tools](https://developer.apple.com/xcode/features/)
  * Windows: recommend using [MinGW](http://www.mingw.org/)
* **PCL** 1.2+

## Basic Build Instructions

1. Clone this repo.
2. Make a build directory: `mkdir build && cd build`
3. Compile: `cmake .. && make`
4. Run it: `./ukf_highway`

## Code Style

The implementation follows [Google's C++ style guide](https://google.github.io/styleguide/cppguide.html).

## Acknowledgments

This project was completed as part of Udacity's Sensor Fusion Engineer Nanodegree program.
