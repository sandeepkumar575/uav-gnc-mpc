# Phase 1: Mathematical Formulation

## 1. Coordinate Frames

- **Inertial frame ($N$, NED)**: $+x_n$ North, $+y_n$ East, $+z_n$ Down. Gravity acts along $+z_n$: $\mathbf{g}^n = [0, 0, g]^T$.
- **Body frame ($B$, FRD)**: $+x_b$ Forward, $+y_b$ Right, $+z_b$ Down.

## 2. Hamilton Quaternion Representation

Attitude is represented by a unit Hamilton quaternion $q_{nb} = [q_w, \mathbf{q}_v^T]^T = [q_w, q_x, q_y, q_z]^T$ with $\|q_{nb}\| = 1$, mapping body-frame vectors to the inertial NED frame:

$$\mathbf{v}^n = R(q_{nb})\,\mathbf{v}^b$$

$$R(q) = (q_w^2 - \mathbf{q}_v^T \mathbf{q}_v) I_3 + 2 \mathbf{q}_v \mathbf{q}_v^T + 2 q_w [\mathbf{q}_v]_\times$$

### Quaternion Kinematics

For body angular velocity $\boldsymbol{\omega}^b = [p, q, r]^T$ expressed in FRD:

$$\dot{q}_{nb} = \frac{1}{2}\, q_{nb} \otimes \begin{bmatrix} 0 \\ \boldsymbol{\omega}^b \end{bmatrix}$$

In scalar/vector form:

$$\dot{q}_w = -\frac{1}{2} \mathbf{q}_v^T \boldsymbol{\omega}^b, \qquad \dot{\mathbf{q}}_v = \frac{1}{2}\left(q_w \boldsymbol{\omega}^b + \mathbf{q}_v \times \boldsymbol{\omega}^b\right)$$

After each explicit integration step, $q_{nb}$ is projected back onto the unit sphere $S^3$ via $q_{nb} \leftarrow q_{nb} / \|q_{nb}\|$.

### Geodesic Attitude Error

Because $q$ and $-q$ represent the same rotation, the angular distance between $q_1$ and $q_2$ is:

$$\theta_{\text{err}} = 2 \arccos\!\left(\min\left(1.0,\, |\langle q_1, q_2 \rangle|\right)\right) \in [0, \pi]$$

## 3. Classic 4th-Order Runge-Kutta (RK4)

For $\dot{\mathbf{x}} = f(t, \mathbf{x})$ with fixed step $\Delta t$:

$$k_1 = f(t, \mathbf{x}_n), \qquad k_2 = f\!\left(t + \tfrac{\Delta t}{2},\, \mathbf{x}_n + \tfrac{\Delta t}{2} k_1\right)$$

$$k_3 = f\!\left(t + \tfrac{\Delta t}{2},\, \mathbf{x}_n + \tfrac{\Delta t}{2} k_2\right), \qquad k_4 = f(t + \Delta t,\, \mathbf{x}_n + \Delta t\, k_3)$$

$$\mathbf{x}_{n+1} = \mathbf{x}_n + \frac{\Delta t}{6}\left(k_1 + 2 k_2 + 2 k_3 + k_4\right)$$

## 4. X-Configuration Rotor Allocation (FRD)

Using the PX4 Quadrotor-X layout with arm length $L$ and $d = L / \sqrt{2}$:

- Rotor 1 (Front-Right, $+d, +d$): CCW from above $\implies +k_Q \omega_1^2$ yaw reaction torque
- Rotor 2 (Rear-Left, $-d, -d$): CCW from above $\implies +k_Q \omega_2^2$ yaw reaction torque
- Rotor 3 (Front-Left, $+d, -d$): CW from above $\implies -k_Q \omega_3^2$ yaw reaction torque
- Rotor 4 (Rear-Right, $-d, +d$): CW from above $\implies -k_Q \omega_4^2$ yaw reaction torque

With $T_i = k_T \omega_i^2$ acting along $-z_b$ (upward):

$$\begin{bmatrix} T \\ \tau_x \\ \tau_y \\ \tau_z \end{bmatrix} = \begin{bmatrix} k_T & k_T & k_T & k_T \\ -d k_T & +d k_T & +d k_T & -d k_T \\ +d k_T & -d k_T & +d k_T & -d k_T \\ +k_Q & +k_Q & -k_Q & -k_Q \end{bmatrix} \begin{bmatrix} \omega_1^2 \\ \omega_2^2 \\ \omega_3^2 \\ \omega_4^2 \end{bmatrix}$$

## 5. 6-DOF Newton-Euler Equations of Motion

$$\dot{\mathbf{p}}^n = \mathbf{v}^n, \qquad \dot{\mathbf{v}}^n = \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix} + \frac{1}{m}\, R(q_{nb}) \begin{bmatrix} 0 \\ 0 \\ -T \end{bmatrix} + \frac{1}{m}\,\mathbf{f}_{\text{ext}}^n$$

$$\dot{\boldsymbol{\omega}}^b = J^{-1}\!\left(\boldsymbol{\tau}^b + \boldsymbol{\tau}_{\text{ext}}^b - \boldsymbol{\omega}^b \times (J \boldsymbol{\omega}^b)\right)$$

Hover equilibrium occurs at $\omega_{\text{hover}} = \sqrt{mg / (4 k_T)}$.

## 6. First-Order Motor Dynamics

$$\dot{\omega}_{m,i} = \frac{1}{\tau_m}\left(\operatorname{clamp}(\omega_{\text{cmd},i},\, \omega_{\min},\, \omega_{\max}) - \omega_{m,i}\right)$$
