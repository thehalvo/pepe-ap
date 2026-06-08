# Error-State Kalman Filter Algorithm Documentation

## Document Information

| Field | Value |
|-------|-------|
| Document ID | ESKF-ALG-001 |
| Version | 1.0 |
| Classification | DO-178C DAL B |
| Applicable Standards | DO-178C, ARP4754A |
| Related Requirements | FR-SIF-05, PR-SIF-01 through PR-SIF-07, SR-SIF-01, SR-SIF-02 |
| Implementation | kalman_filter.cpp |

## 1. Overview

This document provides the formal mathematical specification of the Error-State Kalman Filter (ESKF) implemented in the sensor fusion subsystem. The filter fuses data from pitot-static systems, INS/GPS, and angle-of-attack sensors to produce validated state estimates for flight control.

### 1.1 Filter Classification

The implementation uses an Extended Kalman Filter (EKF) formulation with:
- 16-dimensional state vector
- 13-dimensional measurement vector
- Quaternion-based attitude representation
- Sensor bias estimation

### 1.2 Compliance Traceability

| Requirement ID | Description | Implementation Reference |
|----------------|-------------|-------------------------|
| FR-SIF-05 | Kalman filtering for sensor data fusion | KalmanFilter::update() |
| PR-SIF-01 | 40 Hz minimum processing rate | 25ms timing validation |
| PR-SIF-04 | Less than 50ms pipeline latency | updatePerformanceMetrics() |
| PR-SIF-06 | Plus or minus 0.5 degrees attitude accuracy | Measurement noise R tuning |
| SR-SIF-01 | DO-178C DAL B for sensor validation | Certification tracing macros |

## 2. Mathematical Model

### 2.1 State Vector Definition

The filter maintains a 16-dimensional state vector:

```
x = [p_x, p_y, p_z, v_x, v_y, v_z, q_w, q_x, q_y, q_z, b_gx, b_gy, b_gz, b_ax, b_ay, b_az]^T
```

| Index | Symbol | Description | Units |
|-------|--------|-------------|-------|
| 0-2 | p_x, p_y, p_z | Position in navigation frame | meters |
| 3-5 | v_x, v_y, v_z | Velocity in navigation frame | m/s |
| 6-9 | q_w, q_x, q_y, q_z | Attitude quaternion (scalar first) | unitless |
| 10-12 | b_gx, b_gy, b_gz | Gyroscope bias | rad/s |
| 13-15 | b_ax, b_ay, b_az | Accelerometer bias | m/s^2 |

### 2.2 Quaternion Convention

The attitude quaternion follows the Hamilton convention with scalar first ordering:

```
q = q_w + q_x*i + q_y*j + q_z*k
```

The quaternion represents rotation from body frame to navigation frame. Unit norm constraint is enforced after each update:

```
||q|| = sqrt(q_w^2 + q_x^2 + q_y^2 + q_z^2) = 1
```

### 2.3 Measurement Vector Definition

The filter processes a 13-dimensional measurement vector:

```
z = [theta, phi, psi, p, q, r, V_TAS, h, alpha, beta, a_x, a_y, a_z]^T
```

| Index | Symbol | Description | Units |
|-------|--------|-------------|-------|
| 0 | theta | Pitch angle | radians |
| 1 | phi | Roll angle | radians |
| 2 | psi | Yaw angle | radians |
| 3-5 | p, q, r | Angular rates (body frame) | rad/s |
| 6 | V_TAS | True airspeed | m/s |
| 7 | h | Barometric altitude | meters |
| 8 | alpha | Angle of attack | radians |
| 9 | beta | Sideslip angle | radians |
| 10-12 | a_x, a_y, a_z | Body accelerations | m/s^2 |

## 3. State Transition Model

### 3.1 Continuous-Time Dynamics

The continuous-time state dynamics are:

#### Position Dynamics
```
dp/dt = v
```

#### Velocity Dynamics
```
dv/dt = R(q) * (a_m - b_a) + g
```

Where R(q) is the rotation matrix from body to navigation frame derived from quaternion q.

#### Quaternion Dynamics
```
dq/dt = 0.5 * Omega(omega) * q
```

Where omega = omega_m - b_g (measured angular rate minus bias) and Omega is the quaternion rate matrix:

```
Omega(omega) = | 0    -omega_x  -omega_y  -omega_z |
               | omega_x   0     omega_z  -omega_y |
               | omega_y  -omega_z   0     omega_x |
               | omega_z   omega_y  -omega_x   0   |
```

#### Bias Dynamics (Random Walk Model)
```
db_g/dt = w_bg  (gyro bias process noise)
db_a/dt = w_ba  (accel bias process noise)
```

### 3.2 Discrete-Time State Transition

For prediction with time step dt, the state transition uses first-order Euler integration:

#### Position Update
```
p(k+1) = p(k) + v(k) * dt
```

#### Velocity Update
```
v(k+1) = v(k)  (simplified model, acceleration not integrated)
```

#### Quaternion Update
```
q_w(k+1) = q_w(k) + 0.5 * dt * (-q_x*omega_x - q_y*omega_y - q_z*omega_z)
q_x(k+1) = q_x(k) + 0.5 * dt * ( q_w*omega_x + q_y*omega_z - q_z*omega_y)
q_y(k+1) = q_y(k) + 0.5 * dt * ( q_w*omega_y - q_x*omega_z + q_z*omega_x)
q_z(k+1) = q_z(k) + 0.5 * dt * ( q_w*omega_z + q_x*omega_y - q_y*omega_x)
```

Where omega = omega_measured - b_g (bias corrected angular rates)

#### Bias Update
```
b_g(k+1) = b_g(k)  (constant in prediction)
b_a(k+1) = b_a(k)  (constant in prediction)
```

## 4. State Transition Jacobian Derivation

### 4.1 Jacobian Matrix Structure

The state transition Jacobian F = dF/dx is a 16x16 matrix computed at each prediction step:

```
F = | I_3    I_3*dt   0_3x4    0_3x3    0_3x3 |
    | 0_3    I_3      0_3x4    0_3x3    0_3x3 |
    | 0_4x3  0_4x3    F_qq     F_qbg    0_4x3 |
    | 0_3    0_3      0_3x4    I_3      0_3   |
    | 0_3    0_3      0_3x4    0_3      I_3   |
```

### 4.2 Position-Velocity Coupling

The position states depend on velocity states:

```
dF_p/dv = I_3 * dt

Where:
F(0,3) = dt, F(1,4) = dt, F(2,5) = dt
```

### 4.3 Quaternion Jacobian

The quaternion evolution with respect to gyro biases:

```
F_qbg = d(q(k+1))/d(b_g)
```

First-order approximation:

```
d(q_w)/d(b_gx) = -0.5 * dt
d(q_w)/d(b_gy) = -0.5 * dt
d(q_w)/d(b_gz) = -0.5 * dt
```

The full derivation follows from the chain rule applied to the quaternion kinematics:

```
dq/dt = 0.5 * Omega(omega_m - b_g) * q
```

Differentiating with respect to b_g and discretizing:

```
d(dq)/d(b_g) = -0.5 * dt * (d(Omega)/d(omega)) * q
```

### 4.4 Implementation Reference

The Jacobian is computed in createStateTransitionMatrix() (kalman_filter.cpp:666-682):

```cpp
Eigen::MatrixXd KalmanFilter::createStateTransitionMatrix(double dt) {
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(STATE_SIZE, STATE_SIZE);
    
    // Position-velocity coupling
    F.block<3,3>(POS_X, VEL_X) = Eigen::Matrix3d::Identity() * dt;
    
    // Quaternion-bias coupling (linearized)
    F(QUAT_W, BIAS_GX) = -0.5 * dt;
    F(QUAT_W, BIAS_GY) = -0.5 * dt;
    F(QUAT_W, BIAS_GZ) = -0.5 * dt;
    
    return F;
}
```

## 5. Measurement Jacobian Formulation

### 5.1 Observation Matrix Structure

The observation matrix H relates measurements to states:

```
z = h(x) + v
```

Where v is zero-mean Gaussian measurement noise with covariance R.

The Jacobian H = dh/dx is a 13x16 matrix computed in createObservationMatrix().

### 5.2 Attitude Measurement Jacobians

The attitude measurements (Euler angles) are nonlinear functions of the quaternion. The Jacobians are derived from the quaternion-to-Euler conversion:

#### Pitch Angle (theta)
```
theta = asin(2*(q_w*q_y - q_z*q_x))

d(theta)/d(q_w) = 2*q_y / sqrt(1 - 4*(q_w*q_y - q_z*q_x)^2)
d(theta)/d(q_x) = -2*q_z / sqrt(1 - 4*(q_w*q_y - q_z*q_x)^2)
d(theta)/d(q_y) = 2*q_w / sqrt(1 - 4*(q_w*q_y - q_z*q_x)^2)
d(theta)/d(q_z) = -2*q_x / sqrt(1 - 4*(q_w*q_y - q_z*q_x)^2)
```

#### Roll Angle (phi)
```
phi = atan2(2*(q_w*q_x + q_y*q_z), 1 - 2*(q_x^2 + q_y^2))

d(phi)/d(q_w) = 2*q_x*cos^2(phi) / (sin^2(phi) + cos^2(phi))
...
```

#### Yaw Angle (psi)
```
psi = atan2(2*(q_w*q_z + q_x*q_y), 1 - 2*(q_y^2 + q_z^2))
```

### 5.3 Angular Rate Measurement Jacobians

Angular rate measurements relate to gyro biases:

```
z_omega = omega_true - b_g

d(z_p)/d(b_gx) = -1
d(z_q)/d(b_gy) = -1
d(z_r)/d(b_gz) = -1
```

### 5.4 Airspeed Measurement Jacobian

Airspeed is the magnitude of the velocity vector:

```
V = sqrt(v_x^2 + v_y^2 + v_z^2)

d(V)/d(v_x) = v_x / V
d(V)/d(v_y) = v_y / V
d(V)/d(v_z) = v_z / V
```

### 5.5 Altitude Measurement Jacobian

Direct observation of vertical position:

```
z_h = p_z

d(z_h)/d(p_z) = 1
```

### 5.6 Angle of Attack Jacobian

AoA is computed from velocity components:

```
alpha = atan2(v_z, v_x)

d(alpha)/d(v_x) = -v_z / (v_x^2 + v_z^2)
d(alpha)/d(v_z) = v_x / (v_x^2 + v_z^2)
```

### 5.7 Sideslip Angle Jacobian

Sideslip angle computation:

```
beta = atan2(v_y, sqrt(v_x^2 + v_z^2))

d(beta)/d(v_x) = -v_y*v_x / (v_hor * (v_hor^2 + v_y^2))
d(beta)/d(v_y) = v_hor / (v_hor^2 + v_y^2)
d(beta)/d(v_z) = -v_y*v_z / (v_hor * (v_hor^2 + v_y^2))
```

Where v_hor = sqrt(v_x^2 + v_z^2)

### 5.8 Acceleration Measurement Jacobians

Acceleration measurements relate to accelerometer biases:

```
z_a = a_true - b_a

d(z_ax)/d(b_ax) = -1
d(z_ay)/d(b_ay) = -1
d(z_az)/d(b_az) = -1
```

### 5.9 AoA-Sideslip Aerodynamic Coupling

Per DR-SIF-01, aerodynamic coupling between AoA and sideslip measurements is modeled:

```
alpha_measured = alpha_true + K_ab * beta_true
beta_measured = beta_true + K_ba * alpha_true
```

The observation matrix includes coupling terms:

```
H(MEAS_AOA, VEL_X) += K_ab * d(beta)/d(v_x)
H(MEAS_AOA, VEL_Y) += K_ab * d(beta)/d(v_y)
H(MEAS_AOA, VEL_Z) += K_ab * d(beta)/d(v_z)

H(MEAS_SIDESLIP, VEL_X) += K_ba * d(alpha)/d(v_x)
H(MEAS_SIDESLIP, VEL_Z) += K_ba * d(alpha)/d(v_z)
```

Coupling coefficients are airspeed-dependent:

```
K_effective = K_nominal * sqrt(V_ref / V_current)
```

## 6. Process Noise Tuning Rationale

### 6.1 Process Noise Covariance Matrix Q

The process noise matrix Q is a 16x16 diagonal matrix representing prediction uncertainty:

```
Q = diag([Q_pos, Q_vel, Q_quat, Q_bg, Q_ba])
```

### 6.2 Position Process Noise

**Value:** Q_pos = 0.01 m^2 per update

**Rationale:** Position uncertainty grows due to:
- Velocity integration errors
- Unmodeled aircraft accelerations
- Atmospheric effects (wind gusts)

At 40 Hz update rate, this corresponds to approximately 0.4 m/s velocity uncertainty over a 1-second interval, which bounds expected wind gust effects during cruise.

### 6.3 Velocity Process Noise

**Value:** Q_vel = 0.1 (m/s)^2 per update

**Rationale:** Velocity uncertainty increases due to:
- Unmodeled accelerations (the filter does not integrate acceleration)
- Atmospheric turbulence effects
- Control surface induced accelerations

This value provides sufficient flexibility to track aircraft dynamics while maintaining smooth estimates. The 0.1 (m/s)^2 value corresponds to approximately 0.3 m/s standard deviation, appropriate for turbulence response.

### 6.4 Attitude Process Noise

**Value:** Q_quat = 0.001 per update

**Rationale:** Quaternion elements have small process noise because:
- Attitude kinematics are well-modeled
- Gyroscope integration is relatively accurate
- Larger values would degrade attitude accuracy below the PR-SIF-06 requirement of plus or minus 0.5 degrees

### 6.5 Gyroscope Bias Process Noise

**Value:** Q_bg = 1e-6 (rad/s)^2 per update

**Rationale:** Gyroscope biases drift slowly due to temperature changes. The random walk model with this variance allows:
- Tracking of thermal drift over minutes
- Stability of bias estimates during steady flight
- Appropriate response to sudden temperature changes

This value corresponds to approximately 0.001 rad/s drift per minute, consistent with tactical-grade MEMS gyroscope specifications.

### 6.6 Accelerometer Bias Process Noise

**Value:** Q_ba = 1e-5 (m/s^2)^2 per update

**Rationale:** Accelerometer biases drift more than gyroscopes due to:
- Temperature sensitivity
- Turn-on repeatability variations
- Vibration effects

The 1e-5 value allows tracking of bias changes while maintaining filter stability.

### 6.7 Dynamic Process Noise Adjustment

The filter supports dynamic Q adjustment based on:

| Condition | Scale Factor | Rationale |
|-----------|--------------|-----------|
| Takeoff/Initial Climb | 1.5x | High dynamics, configuration changes |
| Approach | 1.2x | Precision requirements |
| Emergency | 2.0x | Uncertain aircraft state |
| Moderate Turbulence | 1.0 + turbulence_level | Increased atmospheric uncertainty |
| Severe Turbulence | 1.5 + turbulence_level | Significant atmospheric effects |
| Temperature deviation | 1.0 + 0.05 * |dT|/10C | Sensor performance degradation |
| Icing detected | 1.5x (airspeed/altitude) | Pitot-static degradation |

## 7. Measurement Noise Tuning Rationale

### 7.1 Measurement Noise Covariance Matrix R

The measurement noise matrix R is primarily diagonal with cross-correlation terms for AoA-sideslip coupling:

```
R = | R_att    0       0        0       0       0       0      |
    | 0        R_rate  0        0       0       0       0      |
    | 0        0       R_as     0       0       0       0      |
    | 0        0       0        R_alt   0       0       0      |
    | 0        0       0        0       R_aoa   R_cross 0      |
    | 0        0       0        0       R_cross R_ss    0      |
    | 0        0       0        0       0       0       R_acc  |
```

### 7.2 Attitude Measurement Noise

**Value:** R_att = 0.01 rad^2 = (5.7 degrees)^2

**Rationale:** AHRS attitude measurements have typical accuracy of 1-2 degrees during normal flight. The 0.01 rad^2 value provides:
- Appropriate weighting for attitude updates
- Compatibility with PR-SIF-06 requirement (plus or minus 0.5 degrees final accuracy)
- Margin for sensor degradation

### 7.3 Angular Rate Measurement Noise

**Value:** R_rate = 0.001 (rad/s)^2

**Rationale:** Rate gyroscopes provide high-quality measurements with noise typically below 0.03 rad/s. The small noise value gives high weight to rate measurements for:
- Fast attitude response
- Accurate bias estimation

### 7.4 Airspeed Measurement Noise

**Value:** R_airspeed = 1.0 (m/s)^2

**Rationale:** Pitot-static airspeed has measurement noise of approximately 1-2 knots (0.5-1 m/s). The 1.0 (m/s)^2 value:
- Meets PR-SIF-02 requirement of plus or minus 3 knots accuracy
- Accounts for atmospheric variations
- Provides appropriate weight relative to INS velocity

### 7.5 Altitude Measurement Noise

**Value:** R_altitude = 10.0 m^2

**Rationale:** Barometric altitude has noise due to:
- Atmospheric pressure variations
- Sensor calibration uncertainty
- Static source position error

The 10 m^2 value provides margin while meeting accuracy requirements.

### 7.6 Angle of Attack Measurement Noise

**Value:** R_aoa = 0.01 rad^2

**Rationale:** AoA vane measurements have accuracy typically within 0.5-1 degrees. This value:
- Supports stall protection requirements (PR-SP-06 requires plus or minus 1 degree)
- Accounts for local flow effects
- Works with the AoA-sideslip coupling model

### 7.7 Sideslip Measurement Noise

**Value:** R_sideslip = 0.01 rad^2

**Rationale:** Sideslip vane noise characteristics similar to AoA. Symmetric treatment appropriate for coordinated flight.

### 7.8 AoA-Sideslip Cross Covariance

**Value:** R_cross = 0.002 rad^2

**Rationale:** AoA and sideslip measurements have correlated errors due to:
- Aerodynamic coupling at the sensor location
- Shared flow field disturbances
- Similar sensor characteristics

The cross-covariance is updated based on coupling strength per DR-SIF-01.

### 7.9 Acceleration Measurement Noise

**Value:** R_accel = 0.1 (m/s^2)^2

**Rationale:** Accelerometer noise including:
- Sensor noise (typically 0.1-0.2 m/s^2 for MEMS)
- Vibration effects
- Structural coupling

## 8. Filter Design Choices

### 8.1 State Representation

**Choice:** Quaternion for attitude representation

**Rationale:**
- No gimbal lock singularities present in Euler angle representations
- Efficient quaternion kinematics (4 states vs. rotation matrix's 9)
- Simple unit constraint maintenance
- Well-suited for aerospace applications

**Alternative considered:** Rotation vectors or modified Rodrigues parameters were rejected due to singularity at 360-degree rotations.

### 8.2 Sensor Bias Estimation

**Choice:** Include gyro and accelerometer biases in state vector

**Rationale:**
- Allows real-time bias calibration
- Compensates for thermal drift during flight
- Required for navigation-grade accuracy
- Supports GPS-denied operation

**Design constraint:** Bias observability requires maneuvers or measurement diversity. The filter converges biases over 30-60 seconds of normal flight.

### 8.3 Update Rate

**Choice:** 40 Hz minimum update rate (25 ms period)

**Rationale:**
- Meets PR-SIF-01 requirement for stable autopilot control loops
- Nyquist margin for control bandwidth (typically 1-2 Hz)
- Compatible with sensor data rates
- Achievable with current computational resources

### 8.4 Covariance Update Method

**Choice:** Joseph form not used; standard Kalman covariance update

**Rationale:**
- Standard update P = (I - KH)P is numerically adequate for DAL B
- Joseph form would add computational overhead
- Positive definiteness maintained via eigenvalue clamping
- Sufficient for 32-bit floating-point precision (PR-FCC-06)

### 8.5 Innovation-Based Fault Detection

**Choice:** Chi-squared fault detection using normalized innovations

**Rationale:**
- Detects sensor failures within 200 ms (PR-SIF-05)
- Statistical basis for threshold selection (3-sigma)
- Per-sensor fault isolation capability
- Supports fallback source switching (FR-SIF-07)

**Detection thresholds:**
- Standard sensors: 3-sigma (chi-squared threshold = 9)
- Critical sensors (attitude, airspeed, AoA): 3-sigma with immediate flag

### 8.6 Dynamic Parameter Adaptation

**Choice:** Flight phase and environmental condition-based Q/R scaling

**Rationale:**
- Different flight phases have different uncertainty characteristics
- Turbulence increases process noise appropriately
- Temperature affects sensor performance
- Enables optimal performance across flight envelope

**Implementation constraints:**
- Scale factors bounded [0.5, 5.0] for stability
- Adaptation rate limited to 10% per update
- Configuration validated per kalman_filter_tuning_validator.cpp

## 9. Numerical Considerations

### 9.1 Floating-Point Precision

Per PR-FCC-06, all computations use minimum 32-bit floating-point precision.

**Implementation:** Eigen library with double precision (64-bit) provides margin above requirement.

### 9.2 Covariance Positive Definiteness

The filter maintains positive definiteness of P through:

1. **Prediction step:** P = F*P*F^T + Q always adds positive Q
2. **Update step:** Eigenvalue clamping if minimum eigenvalue falls below 1e-9
3. **R matrix:** Diagonal elements clamped to minimum 1e-12

**Implementation reference:** kalman_filter.cpp:319-324

### 9.3 Matrix Conditioning

Numerical stability requirements from kalman_filter_tuning_validator.h:
- Condition number limit: 1e12 (DAL B) or 1e10 (DAL A)
- Minimum eigenvalue threshold: 1e-9 (DAL B) or 1e-8 (DAL A)
- Maximum eigenvalue threshold: 1e9 (DAL B) or 1e8 (DAL A)

### 9.4 Division Safety

All divisions protected against zero denominators:
- Quaternion normalization: check ||q|| > 1e-6
- Velocity-based calculations: check ||v|| > 1e-6
- Innovation covariance inversion: SVD-based pseudo-inverse for ill-conditioned cases

## 10. Validation and Verification

### 10.1 Parameter Validation

The KalmanFilterTuningValidator class provides:
- Eigenvalue analysis of Q, R, and P matrices
- Observability and controllability verification
- Performance validation against test data
- Monte Carlo validation for statistical bounds

### 10.2 Runtime Monitoring

Filter health is monitored via:
- Innovation magnitude tracking
- Timing compliance (50 ms limit per PR-SIF-04)
- Sensor fault status bitmask
- Filter convergence indicators

### 10.3 Certification Artifacts

The implementation generates DO-178C certification evidence:
- AP_REQUIREMENT_TRACE macros link code to requirements
- AP_REQUIREMENT_VERIFY macros document runtime verification
- Performance metrics logged for test evidence
- Validation results captured in certification reports

## 11. References

1. Kalman, R.E., "A New Approach to Linear Filtering and Prediction Problems," 1960
2. Madyastha, V., et al., "Extended Kalman Filter vs. Error State Kalman Filter for Aircraft Attitude Estimation," AIAA GNC Conference
3. Markley, F.L., Crassidis, J.L., "Fundamentals of Spacecraft Attitude Determination and Control," Springer 2014
4. DO-178C, "Software Considerations in Airborne Systems and Equipment Certification"
5. ARP4754A, "Guidelines for Development of Civil Aircraft and Systems"
6. RTCA DO-229, "Minimum Operational Performance Standards for GPS/WAAS"

## 12. Revision History

| Version | Date | Author | Changes |
|---------|------|--------|---------|
| 1.0 | 2026-06-07 | Navigation Algorithm Team | Initial release for certification review |
