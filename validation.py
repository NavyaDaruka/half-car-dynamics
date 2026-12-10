"""Numerical verification of the illustrative half-car model."""
import numpy as np
from scipy.linalg import eigvalsh
from dynamics import simulate, rot, mass_matrix, stiffness_damping, point_kinematics, points_of_interest, road_height
from params import HalfCar, Scenario

def main():
    p = HalfCar()
    sc = Scenario()
    M = mass_matrix(p)
    K, C = stiffness_damping(p)
    assert np.allclose(K, K.T) and np.allclose(C, C.T)
    assert min(np.linalg.eigvalsh(M)) > 0
    assert min(np.linalg.eigvalsh(K)) > 0
    assert min(np.linalg.eigvalsh(C)) > -1e-8
    assert np.allclose(rot(np.pi/2) @ [1,0], [0,1])
    flat = simulate(p, Scenario(bump_h=0))
    assert np.max(np.abs(flat["q"])) < 1e-10
    r = simulate(p, sc, n=8001)
    t = r["t"]
    assert np.allclose(road_height(sc.v*t+p.L, sc), road_height(sc.v*(t+p.L/sc.v), sc))
    g = point_kinematics(r, [0,0])[0]
    for name, rb in points_of_interest(p).items():
        x, v, a = point_kinematics(r, rb)
        assert np.allclose(np.linalg.norm(x-g,axis=1), np.linalg.norm(rb))
        ve = np.max(np.abs(np.gradient(x,t,axis=0)[2:-2]-v[2:-2]))
        ae = np.max(np.abs(np.gradient(v,t,axis=0)[2:-2]-a[2:-2]))
        assert ve < 0.005 and ae < 0.15, (name,ve,ae)
        print(name, "peak vertical acceleration", np.max(np.abs(a[:,1])), "m/s^2")
    print("Natural frequencies [Hz]:", np.sqrt(eigvalsh(K,M))/(2*np.pi))
    print("Peak heave [mm]:", 1000*np.max(np.abs(r["q"][:,0])))
    print("Peak pitch [deg]:", np.degrees(np.max(np.abs(r["q"][:,1]))))
    print("Axle delay [s]:", p.L/sc.v)
    print("All numerical checks passed.")

if __name__ == "__main__":
    main()
