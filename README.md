# Half-Car Suspension Dynamics: Crossing a Speed Bump

**ME-UY 2223 — Dynamics | NYU Tandon School of Engineering | Navya Daruka**

## 1. Objective and motivation

This project investigates how a vehicle responds to a speed bump using a planar four-degree-of-freedom half-car model. Unlike a quarter-car model, it captures both vertical translation (heave) and rotation (pitch) of the rigid vehicle body, together with front and rear unsprung-mass motion. The objective is to relate suspension forces and rigid-body kinematics to ride comfort and vehicle motion.

![Half-car motion](half_car_animation.gif)

[Watch the MP4 simulation](half_car_animation.mp4). Vertical motion is exaggerated by a factor of three for visibility; numerical plots are at true scale.

## 2. CAD model

![Generated CAD model](half_car_render.png)

The simplified, programmatically generated vehicle geometry is available as an [STL mesh](half_car.stl), with its [geometry-generation script](make_cad.py). The wheelbase is 2.70 m, wheel radius is 0.32 m, and nominal CG height is 0.55 m. STL coordinates are in metres; select the appropriate import units in CAD software. This is a geometric stand-in, not a production vehicle assembly or a CAD-derived mass-properties model. Mass and inertia are assumed independently.

## 3. Reference frames and points of interest

The inertial frame N has x forward, z upward and y completing a right-handed coordinate system. The body-fixed frame B originates at the centre of gravity G. Positive pitch θ is nose-up, corresponding to rotation about −y. All four points below are fixed relative to the rigid sprung body.

| Point | Body coordinates (x, z), m | Engineering significance |
|---|---:|---|
| G — centre of gravity | (0, 0) | Reference for translation and angular momentum |
| F — front mount | (1.20, 0) | Front suspension force and motion |
| R — rear mount | (−1.50, 0) | Rear suspension force and longer pitch lever arm |
| H — driver head | (0.20, 0.55) | Illustrative occupant acceleration and ride comfort |

The mount coordinates are idealized analytical points; the CAD and animation show approximate physical attachment locations.

## 4. Model inputs and assumptions

| Parameter | Value |
|---|---:|
| Sprung mass | 1200 kg |
| Pitch moment of inertia | 1800 kg·m² |
| Front / rear unsprung mass | 40 / 40 kg |
| Front / rear CG-to-axle distance | 1.20 / 1.50 m |
| Front / rear spring stiffness | 22 / 24 kN/m |
| Front / rear damping | 1400 / 1500 N·s/m |
| Front / rear tire stiffness | 200 / 200 kN/m |
| Forward speed | 8 m/s (28.8 km/h) |
| Bump height / length | 0.10 / 2.50 m |
| Simulation duration | 4 s |

These are illustrative passenger-car parameters defined in [params.py](params.py), not measured specifications. The model assumes constant forward speed, small pitch angles in the equations of motion, linear springs and dampers, no tire damping or lift-off, and no roll or yaw. Coordinates are perturbations from static equilibrium, so static gravitational forces cancel.

## 5. Mathematical model

### 5.1 Generalized coordinates and road input

$$q=[z,\theta,z_f,z_r]^T$$

Here z is body heave, θ is pitch, and z_f and z_r are front and rear wheel vertical displacements. The half-sine road bump has height h and length l, beginning at x₀:

$$y(x)=h\sin\left(\pi\frac{x-x_0}{l}\right),\quad x_0\le x\le x_0+l$$

Outside the bump, y = 0. In the solver the rear axle starts at x = 0 and the front axle at x = L. The rear input is delayed by L/v = 0.3375 s.

### 5.2 Rigid-body point kinematics

For a body-fixed point with coordinates r_B, the nose-up rotation in the x-z plane is

$$R(\theta)=\begin{bmatrix}\cos\theta&-\sin\theta\\\sin\theta&\cos\theta\end{bmatrix}$$

Let (r_x,r_z) be the components of R r_B. Then

$$\mathbf r_P=\mathbf r_G+R\mathbf r_B$$

$$\mathbf v_P=(v-\dot\theta r_z,\;\dot z+\dot\theta r_x)$$

$$\mathbf a_P=(-\ddot\theta r_z-\dot\theta^2r_x,\;\ddot z+\ddot\theta r_x-\dot\theta^2r_z)$$

These expressions include tangential and centripetal acceleration. The implemented `point_kinematics()` uses this convention directly. The separate `rot()` helper currently uses the opposite sign convention and should be corrected before reuse; the animation constructs its own nose-up matrix.

### 5.3 Suspension forces and equations of motion

$$\delta_f=z+a\theta-z_f,\qquad\delta_r=z-b\theta-z_r$$

Define S_f = k_f δ_f + c_f δ̇_f and S_r = k_r δ_r + c_r δ̇_r. The suspension forces on the body are −S_f and −S_r. Newton–Euler equations about G give

$$m_b\ddot z=-S_f-S_r$$

$$I_y\ddot\theta=-aS_f+bS_r$$

$$m_{wf}\ddot z_f=S_f+k_{tf}(y_f-z_f)$$

$$m_{wr}\ddot z_r=S_r+k_{tr}(y_r-z_r)$$

Equivalently,

$$M\ddot q+C\dot q+Kq=F(t)$$

$$M=\operatorname{diag}(m_b,I_y,m_{wf},m_{wr})$$

$$K=\begin{bmatrix}k_f+k_r&ak_f-bk_r&-k_f&-k_r\\ak_f-bk_r&a^2k_f+b^2k_r&-ak_f&bk_r\\-k_f&-ak_f&k_f+k_{tf}&0\\-k_r&bk_r&0&k_r+k_{tr}\end{bmatrix}$$

C follows the suspension portion of K with spring constants replaced by damping coefficients and no tire damping. The forcing vector is [0, 0, k_tf y_f, k_tr y_r]ᵀ. The equations are integrated using SciPy's LSODA solver from zero perturbation initial conditions.

### 5.4 Momentum and kinetic energy

$$p_z=m_b\dot z,\qquad H_G=I_y\dot\theta$$

$$T=\tfrac12m_b\dot z^2+\tfrac12I_y\dot\theta^2+\tfrac12m_{wf}\dot z_f^2+\tfrac12m_{wr}\dot z_r^2$$

H_G is the signed angular momentum along the nose-up axis. T is the kinetic energy of the modeled vertical and pitch degrees of freedom, excluding constant forward translation and wheel spin.

## 6. Results and interpretation

The original simulation documentation reports approximately 56 mm peak absolute body heave, 2.6° peak absolute pitch, and body-mode frequencies near 1 Hz and wheel-hop frequencies near 12 Hz. These reported values should be confirmed by rerunning the solver before submission.

| Point | Reported peak vertical acceleration |
|---|---:|
| G | 2.7 m/s² |
| F | 5.1 m/s² |
| R | 7.8 m/s² |
| H | 2.9 m/s² |

### Generalized coordinates

![Generalized coordinates](generalized_coordinates.png)

### Rigid-body point kinematics

![Point kinematics](point_kinematics.png)

### Momentum and kinetic energy

![Momentum and energy](momentum_energy.png)

### Suspension deflection

![Suspension deflection](suspension_deflection.png)

The delayed rear-axle excitation produces coupled heave and pitch. Points away from G experience additional rotational acceleration; the rear mount has a larger pitch lever arm than the front mount. The driver-head point illustrates why occupant motion need not match CG motion. The model is useful for comparing suspension responses, but is not a validated ride-comfort or safety prediction.

## 7. Reproduce the simulation

Install Python 3 and the required libraries:

```bash
python -m pip install numpy scipy matplotlib pillow
```

From the repository root, run:

```bash
python dynamics.py
python plots.py
python animate.py
python make_cad.py
```

The current plotting and animation scripts write to a `results` directory **one level above** the repository root; `plots.py` creates it, so run it before `animate.py`. The CAD script writes its outputs in the repository root. FFmpeg is optional for MP4 export. Existing plots and animations are stored in the repository root. To standardize output locations, change the `OUT` variable in both scripts and create that directory before saving.

## 8. Repository contents

| File | Purpose |
|---|---|
| [params.py](params.py) | Physical inputs and scenario |
| [dynamics.py](dynamics.py) | Equations of motion, solver and point kinematics |
| [plots.py](plots.py) | Numerical result plots |
| [animate.py](animate.py) | Motion visualization |
| [make_cad.py](make_cad.py) | Geometry generation |
| [half_car.stl](half_car.stl) | CAD mesh |
| [half_car_animation.gif](half_car_animation.gif) | Animated simulation |
| [half_car_animation.mp4](half_car_animation.mp4) | Video simulation |
| PNG files | CAD preview and result figures |
| README.md | Technical report and project documentation |

## 9. Limitations and future work

The linear tire model cannot represent loss of contact, nonlinear damping or suspension travel limits. Exact point kinematics are evaluated using a small-angle dynamic model. The animation is schematic and uses a different longitudinal origin from the road-input solver; aligning the CG position with the solver's axle coordinates would improve synchronization. Future work could include CAD-derived mass properties, a true-scale animation, experimental validation and a comparison of different vehicle speeds or damping coefficients.

## 10. AI usage and verification

Claude (Anthropic) was used to suggest candidate systems and generate the initial equations, code, CAD mesh, figures, animation and README after the half-car topic was selected. The original prompt sequence consisted of supplying the assignment and asking for a suitable system, then selecting the half-car model and requesting project development. These are summaries rather than verbatim prompt transcripts.

ChatGPT (OpenAI) was subsequently used to review the GitHub repository against the assignment and revise this README. The requests included “is this good for the project?” and “make the changed in the readme file and send the file that I can upload”. The review identified broken relative paths, missing dependency instructions, a rotation-helper inconsistency and visualization/reference-coordinate limitations. This revision fixes documentation and links only; it does not modify the Python or CAD files.

The original documentation reports finite-difference checks of point kinematics and a natural-frequency sanity check. These checks have not been independently rerun during the README revision. Student verification should include running the scripts, confirming reported numerical values, inspecting the CAD and animation, and checking the sign conventions before submission.

## 11. Conclusion

The half-car model demonstrates how suspension forces generate coupled rigid-body translation and rotation during a speed-bump crossing. Comparing the CG, suspension mounts and driver-head point connects Newton–Euler dynamics with a practical vehicle engineering problem. The repository provides the model, equations, source code, geometry and visual outputs needed to reproduce and evaluate the analysis.
