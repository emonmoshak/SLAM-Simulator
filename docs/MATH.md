# EKF-SLAM Mathematical Derivations

This document provides the mathematical background for the Extended Kalman Filter (EKF) used in this SLAM simulator.

## 1. State Vector
The state vector $\mu_t$ includes the robot pose and the positions of $n$ discovered landmarks:
$$\mu_t = [x_t, y_t, \theta_t, m_{1,x}, m_{1,y}, \dots, m_{n,x}, m_{n,y}]^T$$

## 2. Prediction Step
The robot motion model $g(u_t, \mu_{t-1})$ updates the robot pose:
$$\hat{\mu}_t = g(u_t, \mu_{t-1})$$

The covariance $\Sigma_t$ is propagated using the Jacobian $G_t = \frac{\partial g}{\partial \mu}$:
$$\bar{\Sigma}_t = G_t \Sigma_{t-1} G_t^T + R_t$$
where $R_t$ is the process noise.

### Motion Jacobian $G_t$
For the unicycle model:
$$G_t = \begin{bmatrix} 
1 & 0 & -v \sin(\theta) \Delta t & 0 & \dots \\
0 & 1 & v \cos(\theta) \Delta t & 0 & \dots \\
0 & 0 & 1 & 0 & \dots \\
0 & 0 & 0 & 1 & \dots \\
\vdots & \vdots & \vdots & \vdots & \ddots
\end{bmatrix}$$

## 3. Update Step
When an observation $z_t^i = [r, \phi]^T$ of landmark $i$ is made:
1. **Measurement Prediction**: $\hat{z}_t^i = h(\bar{\mu}_t, i)$
2. **Innovation**: $y_t = z_t^i - \hat{z}_t^i$
3. **Kalman Gain**: $K_t = \bar{\Sigma}_t H_t^T (H_t \bar{\Sigma}_t H_t^T + Q_t)^{-1}$
4. **State Update**: $\mu_t = \bar{\mu}_t + K_t y_t$
5. **Covariance Update**: $\Sigma_t = (I - K_t H_t) \bar{\Sigma}_t$

### Measurement Jacobian $H_t$
$$H_t = \frac{\partial h}{\partial \mu}$$
The Jacobian relates the measurement to the robot pose and the specific landmark position.

## 4. Landmark Initialization
When a new landmark is discovered, it is added to the state vector:
$$\mu_{new} = \begin{bmatrix} \mu \\ m_{x} \\ m_{y} \end{bmatrix}$$
The covariance is augmented using the Jacobian of the initialization function.
