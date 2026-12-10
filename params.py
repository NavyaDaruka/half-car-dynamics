"""Physical parameters of the half-car (pitch-plane) model.

Values are typical for a mid-size sedan. Mass, CG location and pitch inertia
should be replaced with the values from your own CAD mass-properties tool
if you rebuild the model in Fusion360 / SolidWorks.
"""
from dataclasses import dataclass


@dataclass
class HalfCar:
    # --- sprung mass (body) ---
    m_b: float = 1200.0      # body mass [kg]
    I_y: float = 1800.0      # pitch moment of inertia about CG [kg m^2]
    a: float = 1.20          # CG -> front axle (horizontal) [m]
    b: float = 1.50          # CG -> rear axle (horizontal) [m]
    # --- unsprung masses ---
    m_wf: float = 40.0       # front wheel + axle [kg]
    m_wr: float = 40.0       # rear wheel + axle [kg]
    # --- suspension (front / rear) ---
    k_f: float = 22000.0     # spring [N/m]
    c_f: float = 1400.0      # damper [N s/m]
    k_r: float = 24000.0
    c_r: float = 1500.0
    # --- tires (vertical stiffness, modelled as spring) ---
    k_tf: float = 200000.0   # [N/m]
    k_tr: float = 200000.0
    # --- geometry used for drawing / extra points of interest ---
    h_cg: float = 0.55       # CG height above ground at static equilibrium [m]
    r_w: float = 0.32        # wheel radius [m]
    seat_x: float = 0.20     # driver head position, forward of CG [m]
    seat_z: float = 0.55     # driver head height above CG [m]

    @property
    def L(self):
        return self.a + self.b


@dataclass
class Scenario:
    v: float = 8.0           # forward speed [m/s] (~29 km/h)
    bump_h: float = 0.10     # speed-bump height [m]
    bump_len: float = 2.5     # speed-bump length [m]
    bump_x0: float = 5.0     # bump start position [m]
    t_end: float = 4.0       # simulation duration [s]
