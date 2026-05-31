# Architecture - SLAM Simulator

The SLAM Simulator is designed with a modular architecture, separating the physical simulation, the estimation algorithms, and the visualization layer.

## System Components

### 1. Core Simulation (`src/slam_simulator/core/`)
- **World**: Manages the environment and landmark ground truth.
- **Robot**: Implements differential drive kinematics.
- **Sensor**: Simulates range-bearing measurements with Gaussian noise.

### 2. SLAM Algorithms (`src/slam_simulator/algorithms/`)
- **EKF-SLAM**: The core estimation logic.
    - State: $[x, y, \theta, m_{1x}, m_{1y}, \dots, m_{nx}, m_{ny}]^T$
    - Implements Prediction and Update steps.
- **Data Association**: Mahalanobis distance-based matching between measurements and known landmarks.

### 3. UI Layer (`src/slam_simulator/ui/`)
- **Main Window**: Orchestrates the PyQt6 application.
- **Canvas**: Matplotlib-based real-time simulation view.
- **Widgets**: Modular components for controls and analytics.

## Data Flow
1. **Control Input**: User adjusts velocity via the Control Panel.
2. **Simulation Step**: The Robot and World update their ground truth states.
3. **Observation**: The Sensor generates noisy measurements based on GT.
4. **Estimation**: EKF-SLAM predicts the next state and updates it using observations.
5. **Analytics**: Error metrics are calculated.
6. **Visualization**: The Canvas and Analytics Panel refresh to reflect the new state.

## Mathematical Models

### Motion Model
Unicycle model approximation:
- $x_{t+1} = x_t + v \cos(\theta_t) \Delta t$
- $y_{t+1} = y_t + v \sin(\theta_t) \Delta t$
- $\theta_{t+1} = \theta_t + \omega \Delta t$

### Observation Model
- $r = \sqrt{(m_x - x)^2 + (m_y - y)^2}$
- $\phi = \text{atan2}(m_y - y, m_x - x) - \theta$
