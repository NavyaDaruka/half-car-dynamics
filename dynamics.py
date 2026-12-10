"""Half-car model: equations of motion and rigid-body kinematics.

Generalised coordinates (relative to static equilibrium):
    z   : vertical displacement of the body CG  (up positive)   [m]
    th  : pitch angle of the body (nose-up positive)            [rad]
    zf  : vertical displacement of front wheel centre           [m]
    zr  : vertical displacement of rear  wheel centre           [m]

Frames
    N : inertial frame (x forward, z up), origin on the ground.
    B : body frame fixed to the sprung mass, origin at the CG, rotated by th
        about the y axis (out of the page for x-forward / z-up).
    F, R : suspension attachment points on the body above the front/rear axle.
    H : driver-head point (fixed in B).
"""
import numpy as np
from scipy.integrate import solve_ivp
from params import HalfCar, Scenario


# ------------------------------------------------------------------ road --
def road_height(x, sc: Scenario):
    """Half-sine speed bump."""
    x = np.asarray(x, dtype=float)
    u = (x - sc.bump_x0) / sc.bump_len
    return np.where((u >= 0) & (u <= 1), sc.bump_h * np.sin(np.pi * u), 0.0)


def road_rate(x, v, sc: Scenario):
    x = np.asarray(x, dtype=float)
    u = (x - sc.bump_x0) / sc.bump_len
    dz_dx = np.where((u >= 0) & (u <= 1),
                     sc.bump_h * np.pi / sc.bump_len * np.cos(np.pi * u), 0.0)
    return dz_dx * v


# --------------------------------------------------- equations of motion --
def mass_matrix(p: HalfCar):
    return np.diag([p.m_b, p.I_y, p.m_wf, p.m_wr])


def stiffness_damping(p: HalfCar):
    """K and C for q = [z, th, zf, zr] (linear small-angle model).

    Suspension deflection (body attachment - wheel):
        front:  d_f = z + a*th - zf
        rear :  d_r = z - b*th - zr
    """
    a, b = p.a, p.b
    K = np.array([
        [p.k_f + p.k_r,        a*p.k_f - b*p.k_r,       -p.k_f,            -p.k_r],
        [a*p.k_f - b*p.k_r,    a*a*p.k_f + b*b*p.k_r,   -a*p.k_f,           b*p.k_r],
        [-p.k_f,               -a*p.k_f,                 p.k_f + p.k_tf,    0.0],
        [-p.k_r,                b*p.k_r,                 0.0,               p.k_r + p.k_tr]])
    C = np.array([
        [p.c_f + p.c_r,        a*p.c_f - b*p.c_r,       -p.c_f,            -p.c_r],
        [a*p.c_f - b*p.c_r,    a*a*p.c_f + b*b*p.c_r,   -a*p.c_f,           b*p.c_r],
        [-p.c_f,               -a*p.c_f,                 p.c_f,             0.0],
        [-p.c_r,                b*p.c_r,                 0.0,               p.c_r]])
    return K, C


def simulate(p: HalfCar = HalfCar(), sc: Scenario = Scenario(), n=1501):
    M = mass_matrix(p)
    K, C = stiffness_damping(p)
    Minv = np.linalg.inv(M)
    delay = p.L / sc.v                       # rear wheel sees the bump later

    def road_inputs(t):
        xf = sc.v * t + p.L                  # front axle position (rear at v*t)
        xr = sc.v * t
        return (road_height(xf, sc), road_height(xr, sc),
                road_rate(xf, sc.v, sc), road_rate(xr, sc.v, sc))

    def rhs(t, s):
        q, qd = s[:4], s[4:]
        yf, yr, yfd, yrd = road_inputs(t)
        # tyre force enters through k_t*(road - wheel)
        Fq = np.array([0.0, 0.0,
                       p.k_tf*yf + 0.0*yfd,
                       p.k_tr*yr + 0.0*yrd])
        qdd = Minv @ (Fq - C @ qd - K @ q)
        return np.concatenate([qd, qdd])

    t = np.linspace(0, sc.t_end, n)
    sol = solve_ivp(rhs, (0, sc.t_end), np.zeros(8), t_eval=t,
                    rtol=1e-9, atol=1e-12, method="LSODA", max_step=0.002)
    if not sol.success:
        raise RuntimeError(sol.message)
    q, qd = sol.y[:4].T, sol.y[4:].T
    qdd = np.array([Minv @ (np.array([0, 0,
                                      p.k_tf*road_height(sc.v*tt+p.L, sc),
                                      p.k_tr*road_height(sc.v*tt, sc)])
                            - C @ v - K @ x)
                    for tt, x, v in zip(sol.t, q, qd)])
    return dict(t=sol.t, q=q, qd=qd, qdd=qdd, p=p, sc=sc)


# -------------------------------------------------------- kinematics -----
def rot(th):
    """2-D rotation of frame B relative to N (about y axis, nose-up positive)."""
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s], [s, c]])


def point_kinematics(res, r_B):
    """Position, velocity and acceleration of a point fixed in the body.

    r_B = [x_B, z_B] : position of the point relative to the CG, in frame B.

        r_P/N = r_G + R(th) r_B
        v_P   = v_G + w x r_P/G
        a_P   = a_G + alpha x r_P/G + w x (w x r_P/G)

    In the plane these reduce (with w = th_dot k_hat, i.e. about -y) to the
    expressions below; the sign convention is nose-up = positive th.
    """
    p, sc = res["p"], res["sc"]
    t = res["t"]
    z, th = res["q"][:, 0], res["q"][:, 1]
    zd, w = res["qd"][:, 0], res["qd"][:, 1]
    zdd, al = res["qdd"][:, 0], res["qdd"][:, 1]
    xr_, zr_ = r_B
    c, s = np.cos(th), np.sin(th)
    # r_P/G expressed in N
    rx = c*xr_ - s*zr_
    rz = s*xr_ + c*zr_
    # planar cross products, rotation rate w about the axis that takes x -> z
    pos = np.stack([sc.v*t + p.b + rx, p.h_cg + z + rz], axis=1)
    vel = np.stack([sc.v - w*rz, zd + w*rx], axis=1)
    acc = np.stack([-al*rz - w*w*rx, zdd + al*rx - w*w*rz], axis=1)
    return pos, vel, acc


def points_of_interest(p: HalfCar):
    return {
        "CG (G)":            np.array([0.0, 0.0]),
        "Front mount (F)":   np.array([p.a, 0.0]),
        "Rear mount (R)":    np.array([-p.b, 0.0]),
        "Driver head (H)":   np.array([p.seat_x, p.seat_z]),
    }


def momentum(res):
    p = res["p"]
    return dict(
        linear_body=p.m_b * res["qd"][:, 0],             # vertical momentum
        angular_body=p.I_y * res["qd"][:, 1],            # H_G = I_y * omega
        KE=0.5*p.m_b*res["qd"][:, 0]**2 + 0.5*p.I_y*res["qd"][:, 1]**2
           + 0.5*p.m_wf*res["qd"][:, 2]**2 + 0.5*p.m_wr*res["qd"][:, 3]**2)


if __name__ == "__main__":
    res = simulate()
    p = res["p"]
    K, C = stiffness_damping(p)
    from scipy.linalg import eig
    M = mass_matrix(p)
    w2 = np.sort(np.real(eig(K, M)[0]))
    print("Undamped natural frequencies [Hz]:", np.round(np.sqrt(w2)/(2*np.pi), 2))
    print("Peak body heave [mm]:", np.round(1e3*np.abs(res["q"][:, 0]).max(), 1))
    print("Peak pitch [deg]:", np.round(np.degrees(np.abs(res["q"][:, 1]).max()), 2))
