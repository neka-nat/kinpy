from typing import Any, Optional

import numpy as np
import scipy.optimize as sco

from . import transform


def inverse_kinematics(
    serial_chain: Any,
    pose: transform.Transform,
    initial_state: Optional[np.ndarray] = None,
    respect_limits: bool = True,
) -> np.ndarray:
    """Solve inverse kinematics numerically.

    Parameters
    ----------
    serial_chain : chain.SerialChain
        Serial chain to solve for.
    pose : transform.Transform
        Target pose of the end link.
    initial_state : np.ndarray, optional
        Initial joint positions, by default zeros.
    respect_limits : bool, optional
        Keep the solution within the joint limits of the chain, by default True.
        If the chain has no joint limits, or this is False, the solver is unconstrained.

    Returns
    -------
    np.ndarray
        Joint positions.
    """
    ndim = len(serial_chain.get_joint_parameter_names())
    x0: np.ndarray
    if initial_state is None:
        x0 = np.zeros(ndim)
    else:
        x0 = np.asarray(initial_state, dtype=float)

    def object_fn(x):
        tf = serial_chain.forward_kinematics(x)
        obj = np.square(np.linalg.lstsq(pose.matrix(), tf.matrix(), rcond=-1)[0] - np.identity(4)).sum()
        return obj

    limits = np.array(serial_chain.get_joint_limits(), dtype=float).reshape(-1, 2)
    if respect_limits and np.isfinite(limits).any():
        x0 = np.clip(x0, limits[:, 0], limits[:, 1])
        bounds = [(lo if np.isfinite(lo) else None, hi if np.isfinite(hi) else None) for lo, hi in limits]
        # Tighter tolerances than the L-BFGS-B defaults, to reach an accuracy comparable to BFGS.
        ret = sco.minimize(object_fn, x0, method="L-BFGS-B", bounds=bounds, options={"ftol": 1e-12, "gtol": 1e-8})
    else:
        ret = sco.minimize(object_fn, x0, method="BFGS")
    return ret.x
