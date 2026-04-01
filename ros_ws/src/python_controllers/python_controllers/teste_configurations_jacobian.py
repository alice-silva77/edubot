import sys
from pathlib import Path

# Add install directory to path so imports work when script is run directly
_install_dir = Path(__file__).parent.parent.parent.parent / "install"
if _install_dir.exists():
    sys.path.insert(0, str(_install_dir))

import numpy as np
from python_controllers.jacobian import build_numeric_functions

# Test script: evaluate Jacobian at 4 assignment pose configurations


def main():
    """Print linear and rotational Jacobians for each test configuration."""
    fk, J_lin, J_rot = build_numeric_functions()

    # Test configurations from assignment: poses I, II, III, V (IV is infeasible)
    configs = {
        "I":   np.array([-0.921,  0.645, -0.876,  0.232,  1.570]),
        "II":  np.array([-1.303, -0.182,  0.447,  1.306, -0.267]),
        "III": np.array([-0.001,  0.939, -0.154,  1.570,  1.570]),
        #"IV": Infeasible Configuration (omitted) --- IGNORE ---
        "V":   np.array([-0.001,  0.227,  0.819,  1.309,  3.141]),
    }

    for name, theta in configs.items():
        print(f"\n{'='*55}")
        print(f"  Pose {name} — θ = {np.round(theta, 4).tolist()}")
        print(f"{'='*55}")
        print(f"J_lin:\n{np.round(J_lin(theta), 4)}")
        print(f"J_rot:\n{np.round(J_rot(theta), 4)}")


if __name__ == '__main__':
    main()