import numpy as np
from python_controllers.jacobian import build_numeric_functions
def main():
    
    fk, J_lin, J_rot = build_numeric_functions()

    configs = {
        "I":   np.array([-0.921,  0.645, -0.876,  0.232,  1.570]),
        "II":  np.array([-1.303, -0.182,  0.447,  1.306, -0.267]),
        "III": np.array([-0.001,  0.939, -0.154,  1.570,  1.570]),
        "V":   np.array([-0.001,  0.227,  0.819,  1.309,  3.141]),
        # "VI":  np.array([-0.001, -0.130, 1.483, 1.004, 3.142]),
    }

    for name, theta in configs.items():
        print(f"\n{'='*55}")
        print(f"  Pose {name} — θ = {np.round(theta, 4).tolist()}")
        print(f"{'='*55}")
        print(f"J_lin:\n{np.round(J_lin(theta), 4)}")
        print(f"J_rot:\n{np.round(J_rot(theta), 4)}")


if __name__ == '__main__':
    main()