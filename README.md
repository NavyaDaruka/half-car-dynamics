> **TODO before submitting (delete this box):**
> 1. Replace `cad/half_car.stl` with your own Fusion360 / SolidWorks model (or a credited GrabCAD model), read mass, CG and pitch inertia from the CAD mass-properties tool, and update `src/params.py`. Re-run the scripts.
> 2. Edit the **AI usage** section at the bottom so it matches how *you* actually used AI (your real prompts).
> 3. Check that you can explain every equation and script below.

# Half-Car Suspension Dynamics: a car crossing a speed bump

A planar (pitch-plane) rigid-body model of a car with front and rear suspension, driving over a speed bump. The project covers CAD, frame assignment, kinematics and momentum of points on the body, the equations of motion, and an animated simulation.

![animation](results/half_car_animation.gif)

*(The animation exaggerates vertical motion ×3 so the suspension travel is visible; the factor is printed on the video. Plots are at true scale.)*

## 1. Why this system?

A half-car is the simplest model that captures **both heave and pitch**. It is what you feel when you drive over a speed bump: the car bounces up and down and the nose dips and rises. The front and rear axles hit the bump at different times, delayed by `L/v`, which couples translation and rotation. The model is simple enough to derive by hand and rich enough to show real vehicle-dynamics behaviour: two low-frequency body modes (~1 Hz, the ride feel) and two high-frequency wheel-hop modes (~12 Hz).

## 2. CAD

`cad/half_car.stl` is the 3D model, `cad/half_car_render.png` is a preview, and `cad/make_cad.py` is the parametric generator. The geometry (wheelbase, CG location, wheel radius) matches `src/params.py`.

![cad](cad/half_car_render.png)

## 3. Points of interest and frames

| Frame / point | Definition | Why it was chosen |
|---|---|---|
| **N** | Inertial frame on the ground; x forward, z up | Reference for all absolute motion |
| **B, origin G (CG)** | Body-fixed frame, rotated by pitch θ (nose-up positive) | The point where Newton's laws for the body are written; the heave and pitch coordinates are measured here |
| **F** (front mount) | Fixed in B, at `(+a, 0)` above the front axle | Where the front spring/damper pushes on the body; its motion sets the front suspension deflection |
| **R** (rear mount) | Fixed in B, at `(−b, 0)` above the rear axle | Same for the rear suspension. Its larger lever arm makes it the point with the largest acceleration |
| **H** (driver head) | Fixed in B, at `(0.20, 0.55)` m from G | Comfort-relevant point: vertical acceleration here is what the occupant feels, and the pitch lever arm makes it differ from the CG |

Each point is a point fixed in the rigid body, so the rigid-body kinematic relations apply to all of them.

## 4. Dynamics

### 4.1 Generalised coordinates (measured from static equilibrium)
`q = [z, θ, z_f, z_r]ᵀ`: body heave, body pitch, front wheel vertical displacement, rear wheel vertical displacement. Gravity cancels against the static spring compression, so it does not appear.

### 4.2 Kinematics of a body-fixed point P (position `r_B` relative to G in frame B)

With `r_P/G = R(θ) r_B` (components `r_x, r_z` in N):

```math
\mathbf r_P = \mathbf r_G + \mathbf r_{P/G}
```
```math
\mathbf v_P = \mathbf v_G + \boldsymbol\omega\times\mathbf r_{P/G} \,\Rightarrow\, (v - \dot\theta\, r_z,\quad \dot z + \dot\theta\, r_x)
```
```math
\mathbf a_P = \mathbf a_G + \boldsymbol\alpha\times\mathbf r_{P/G} + \boldsymbol\omega\times(\boldsymbol\omega\times\mathbf r_{P/G}) \,\Rightarrow\, (-\ddot\theta\, r_z - \dot\theta^2 r_x,\quad \ddot z + \ddot\theta\, r_x - \dot\theta^2 r_z)
```

where `v` is the car's forward speed and `ω = θ̇` (the nose-up rotation is about −y). Implemented in `point_kinematics()` in `src/dynamics.py` and checked against finite differences of the position (agreement to ~1e-4 m/s and ~1e-2 m/s²).

### 4.3 Suspension geometry (small angles)

```math
\delta_f = z + a\theta - z_f,\qquad \delta_r = z - b\theta - z_r
```

### 4.4 Equations of motion (Newton–Euler / Lagrange)

```math
\mathbf M\ddot{\mathbf q}+\mathbf C\dot{\mathbf q}+\mathbf K\mathbf q=\mathbf F(t)
```

with `M = diag(m_b, I_y, m_wf, m_wr)` and

```math
\mathbf K=\begin{bmatrix}k_f+k_r & ak_f-bk_r & -k_f & -k_r\\ ak_f-bk_r & a^2k_f+b^2k_r & -ak_f & bk_r\\ -k_f & -ak_f & k_f+k_{tf} & 0\\ -k_r & bk_r & 0 & k_r+k_{tr}\end{bmatrix}
```

`C` has the same structure with `k → c` (the tyre rows carry no tyre damping). The forcing comes from the road through the tyre springs:

```math
\mathbf F(t)=[0,\,0,\,k_{tf}\,y(x_f),\,k_{tr}\,y(x_r)]^\top,\quad x_r=vt,\, x_f=vt+L
```

where `y(x)` is a half-sine bump. Rear-axle forcing is therefore delayed by `L/v` relative to the front.

### 4.5 Momentum and energy

Vertical linear momentum `p_z = m_b ż`, angular momentum about the CG `H_G = I_y θ̇`, and kinetic energy `T = ½ m_b ż² + ½ I_y θ̇² + ½ m_wf ż_f² + ½ m_wr ż_r²` are computed in `momentum()` and plotted.

### 4.6 Parameters (`src/params.py`)

| | value | | value |
|---|---|---|---|
| body mass m_b | 1200 kg | pitch inertia I_y | 1800 kg m² |
| a / b | 1.20 / 1.50 m | wheel masses | 40 kg each |
| front spring / damper | 22 kN/m, 1400 N s/m | rear spring / damper | 24 kN/m, 1500 N s/m |
| tyre stiffness | 200 kN/m | speed / bump | 8 m/s (29 km/h), 0.10 m high × 2.5 m long |

## 5. Results

Undamped natural frequencies: **0.89 Hz and 1.07 Hz** (body heave/pitch modes) and **11.9 Hz** (two wheel-hop modes).

At 29 km/h over the bump: peak body heave **56 mm**, peak pitch **2.6°**. Peak vertical acceleration: CG 2.7 m/s², driver head 2.9 m/s², front mount 5.1 m/s², rear mount 7.8 m/s².

| | |
|---|---|
| ![](results/generalized_coordinates.png) | ![](results/point_kinematics.png) |
| ![](results/momentum_energy.png) | ![](results/suspension_deflection.png) |

The head's vertical acceleration differs from the CG's because the pitch rotation adds the `α × r` term. The rear mount, which sits farthest from G, sees the largest accelerations, and the rear wheel meets the bump after the front, which produces the pitch oscillation.

## 6. Modelling assumptions and limitations

- Planar motion only (heave + pitch); no roll, yaw or lateral dynamics.
- Small pitch angles in the equations of motion (point kinematics use the exact rotation).
- Linear springs and dampers; no bump stops, no tyre damping, no tyre lift-off.
- Constant forward speed (no longitudinal load transfer).
- The tyre follows the road profile at its centre line (point-contact tyre).

## 7. How to run

```bash
pip install -r requirements.txt
cd src
python dynamics.py   # prints natural frequencies and peak responses
python plots.py      # writes the plots to results/
python animate.py    # writes results/half_car_animation.gif and .mp4 (needs ffmpeg for mp4)
python ../cad/make_cad.py   # regenerates the STL and preview
```

## 8. Repository layout

```
cad/       half_car.stl, half_car_render.png, make_cad.py
src/       params.py (parameters), dynamics.py (EOM + kinematics), plots.py, animate.py
results/   plots, animation (gif/mp4)
```

## 9. AI usage

Tools: Claude (Anthropic) via the claude.ai chat interface.

**Decisions made by me:** *(edit this to reflect your own choices)* the choice of a half-car suspension model, from a shortlist of options.

**Prompts and what the AI produced:**
1. I pasted the project assignment and asked for a suitable system. Claude proposed a shortlist (quadcopter, slider-crank, trebuchet, spinning top, excavator arm, car suspension) with trade-offs and a project plan.
2. I chose the half-car model and asked Claude to build the project. Claude generated the parameter set, the equations of motion and kinematics code, the plots, the animation script, the generated CAD mesh, and a draft of this README.

**How I verified the output:** the point kinematics were checked against finite differences of the position, and the natural frequencies and peak responses were sanity-checked against typical passenger-car values (~1 Hz ride, ~10–15 Hz wheel hop). *(Add anything else you checked.)*
