# FEB Autonomous Vehicle Control Project

A Model Predictive Control (MPC) implementation for autonomous vehicle path following using CasADi optimization framework.

## Overview

This project implements an MPC controller for autonomous vehicle navigation on a racetrack with cone boundaries. The controller uses a bicycle kinematic model and optimizes control inputs to follow a centerline reference path while respecting vehicle constraints.

## Features

- **Model Predictive Control (MPC)**: 18-step prediction horizon with CasADi optimization
- **Bicycle Kinematic Model**: Realistic vehicle dynamics with steering and acceleration constraints
- **Centerline Following**: Dynamic reference generation based on closest centerline points
- **Collision Detection**: Built-in cone collision and slip detection
- **Visualization**: Real-time animation and plotting of vehicle trajectory
- **Conditional Cost Function**: Only penalizes tracking errors when distance exceeds threshold

## Project Structure

```
feb_project/
├── main.py              # Main MPC controller implementation
├── simulator.py         # Vehicle simulation and visualization
├── assets/              # Track data and vehicle parameters
│   ├── cline_func.c     # Centerline function (C code)
│   ├── a_mat.npy        # Collision detection matrix A
│   ├── b_mat.npy        # Collision detection vector b
│   ├── left.npy         # Left cone positions
│   ├── right.npy        # Right cone positions
│   └── pts_mat.npy      # Vehicle outline points
├── venv/                # Python virtual environment
└── README.md            # This file
```

## Dependencies

- Python 3.10+
- NumPy
- Matplotlib
- CasADi (optimization framework)
- C compiler (for CasADi external functions)

## Installation

1. Clone the repository:
```bash
git clone <repository-url>
cd feb_project
```

2. Create and activate virtual environment:
```bash
python -m venv venv
source venv/bin/activate  # On Windows: venv\Scripts\activate
```

3. Install dependencies:
```bash
pip install numpy matplotlib casadi
```

## Usage

### Running the Simulation

```bash
python main.py
```

This will:
1. Initialize the MPC controller
2. Run a 20-second simulation
3. Display an animated visualization of the vehicle following the track

### Key Components

#### MPC Controller (`main.py`)

The controller implements:
- **State variables**: [x, y, heading, velocity, steering_angle]
- **Control variables**: [acceleration, steering_rate]
- **Constraints**: 
  - Steering angle: ±0.7 rad
  - Acceleration: -10 to 4 m/s²
  - Steering rate: ±1 rad/s
- **Cost function**: 
  - Control smoothness penalty
  - Position tracking error (with distance threshold)
  - Final position error

#### Vehicle Model

The bicycle kinematic model includes:
- Position dynamics: ẋ = v·cos(θ), ẏ = v·sin(θ)
- Heading dynamics: θ̇ = v·tan(δ)/L
- Velocity dynamics: v̇ = a
- Steering dynamics: δ̇ = δ̇

Where L = 1.58m is the wheelbase.

#### Conditional Cost Function

The controller uses a conditional cost function that only penalizes tracking errors when the distance from the reference exceeds a threshold (4 meters by default). This allows for more flexible path following while still maintaining safety.

## Configuration

### MPC Parameters

You can modify these parameters in `main.py`:

```python
N = 18                    # Prediction horizon
Q1 = ca.diag([1, 1])      # Control smoothness weights
Q2 = ca.diag([10, 10])    # Position tracking weights
threshold = 4.0           # Distance threshold for cost penalty
```

### Simulation Parameters

Modify simulation duration in `main.py`:
```python
sim.run(tf=20)  # Run for 20 seconds
```

## Visualization

The simulator provides two visualization modes:

1. **Animation**: Real-time vehicle movement with collision detection
2. **Plots**: Time series of states and controls with crash/slip indicators

## Algorithm Details

### Reference Generation

1. Find the closest centerline point to current vehicle position
2. Generate a reference trajectory of N+1 points ahead
3. Use modulo arithmetic to wrap around the track

### Optimization

The MPC solves the following optimization problem at each time step:

```
minimize: Σ(control_smoothness_cost + conditional_tracking_cost)
subject to:
  - Vehicle dynamics constraints
  - State bounds (steering angle limits)
  - Control bounds (acceleration, steering rate limits)
  - Initial state constraint
```

### Collision Detection

The simulator checks for:
- **Cone collisions**: Using linear inequality constraints (A·R(-θ)·(cones - pos) < b)
- **Slip conditions**: When net acceleration exceeds friction limits (>12 m/s²)

## Performance

The controller runs at 20Hz (50ms time step) and typically solves the optimization problem in real-time using the IPOPT solver.

## Troubleshooting

### Common Issues

1. **CasADi compilation errors**: Ensure you have a C compiler installed
2. **Solver failures**: Try adjusting the cost function weights or constraints
3. **Collision detection**: Check that the vehicle outline and collision matrices are properly loaded

### Debug Mode

The controller includes debug output showing:
- Target reference points
- Current vehicle position
- Optimal control solutions

## Contributing

1. Fork the repository
2. Create a feature branch
3. Make your changes
4. Test thoroughly
5. Submit a pull request

## License

This project is part of the FEB Autonomous recruitment challenge.

## Acknowledgments

- CasADi optimization framework
- FEB Autonomous for providing the simulation environment
