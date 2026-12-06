import io
from typing import Any, Dict, Optional, TextIO, Tuple, Union

import numpy as np
import transformations as tf

from . import chain, frame, mjcf_parser, transform

JOINT_TYPE_MAP: Dict[str, str] = {"hinge": "revolute", "slide": "prismatic"}
_EULER_AXES: Dict[str, np.ndarray] = {
    "x": np.array([1.0, 0.0, 0.0]),
    "y": np.array([0.0, 1.0, 0.0]),
    "z": np.array([0.0, 0.0, 1.0]),
}


def orientation_to_quat(element, compiler=None) -> Optional[np.ndarray]:
    """Scalar-first quaternion of an MJCF element with a frame orientation.

    MJCF gives the orientation with one of ``quat``, ``axisangle``, ``euler``,
    ``xyaxes`` or ``zaxis``. Angles are in degrees unless the compiler says
    ``angle="radian"``, and Euler angles follow the compiler's ``eulerseq``.
    Returns None when no orientation is given.
    """
    quat = getattr(element, "quat", None)
    if quat is not None:
        # MuJoCo normalizes the quaternion; "1 1 0 0" is a common way to write a quarter turn.
        quat = np.array(quat, dtype=float)
        norm = np.linalg.norm(quat)
        if norm < 1e-14:
            raise ValueError("MJCF quat must not be zero.")
        return quat / norm
    in_radian = getattr(compiler, "angle", None) == "radian"

    def to_radian(angle):
        return angle if in_radian else np.deg2rad(angle)

    axisangle = getattr(element, "axisangle", None)
    if axisangle is not None:
        return tf.quaternion_about_axis(to_radian(axisangle[3]), axisangle[:3])
    euler = getattr(element, "euler", None)
    if euler is not None:
        eulerseq = getattr(compiler, "eulerseq", None) or "xyz"
        quat = np.array([1.0, 0.0, 0.0, 0.0])
        for angle, axis in zip(euler, eulerseq):
            rot = tf.quaternion_about_axis(to_radian(angle), _EULER_AXES[axis.lower()])
            # Lower case axes rotate with the frame, upper case axes are fixed.
            quat = tf.quaternion_multiply(quat, rot) if axis.islower() else tf.quaternion_multiply(rot, quat)
        return quat
    xyaxes = getattr(element, "xyaxes", None)
    if xyaxes is not None:
        x = np.array(xyaxes[:3], dtype=float)
        x /= np.linalg.norm(x)
        y = np.array(xyaxes[3:], dtype=float)
        y -= x * np.dot(x, y)
        y /= np.linalg.norm(y)
        mat = np.identity(4)
        mat[:3, :3] = np.column_stack((x, y, np.cross(x, y)))
        return tf.quaternion_from_matrix(mat)
    zaxis = getattr(element, "zaxis", None)
    if zaxis is not None:
        z = np.array(zaxis, dtype=float)
        z /= np.linalg.norm(z)
        # Minimal rotation that maps (0, 0, 1) to the given axis.
        axis = np.cross([0.0, 0.0, 1.0], z)
        sin_angle = np.linalg.norm(axis)
        if sin_angle < 1e-10:
            axis = np.array([1.0, 0.0, 0.0])
        return tf.quaternion_about_axis(np.arctan2(sin_angle, z[2]), axis)
    return None


def geoms_to_visuals(geom, base: Optional[transform.Transform] = None, compiler=None):
    base = base or transform.Transform()
    visuals = []
    for g in geom:
        if g.type == "capsule":
            param: Any = (g.size[0], g.fromto)
        elif g.type == "cylinder":
            # MuJoCo stores cylinder size as (radius, half_height).
            param = (g.size[0], g.size[1] * 2.0)
        elif g.type == "box":
            # MuJoCo stores box size as half-extents.
            param = [v * 2.0 for v in g.size]
        elif g.type == "sphere":
            param = g.size[0]
        elif g.type == "mesh":
            param = g.mesh.file.prefix + g.mesh.file.extension
        else:
            raise ValueError("Invalid geometry type %s." % g.type)
        visuals.append(
            frame.Visual(
                offset=base * transform.Transform(orientation_to_quat(g, compiler), g.pos),
                geom_type=g.type,
                geom_param=param,
            )
        )
    return visuals


def body_to_link(body, base: Optional[transform.Transform] = None, compiler=None):
    base = base or transform.Transform()
    return frame.Link(body.name, offset=base * transform.Transform(orientation_to_quat(body, compiler), body.pos))


def _default_class(joint):
    """Return the default class that applies to a joint: its own class, else the nearest childclass."""
    dclass = joint.dclass
    parent = joint.parent
    while dclass is None and parent is not None:
        dclass = getattr(parent, "childclass", None)
        parent = parent.parent
    if dclass is None or isinstance(dclass, str):
        # No class, or the top-level class "main", which the parser does not resolve to an element.
        return joint.root.default
    return dclass


def _joint_attribute(joint, name: str):
    """Read a joint attribute, falling back to the <default> classes as MuJoCo does."""
    value = getattr(joint, name)
    if value is not None:
        return value
    dclass = _default_class(joint)
    while dclass is not None and dclass.tag == "default":
        value = getattr(dclass.joint, name)
        if value is not None:
            return value
        dclass = dclass.parent
    return None


def joint_limits(joint) -> Optional[Tuple[float, float]]:
    """Joint position limits of an MJCF joint, or None if it is not limited.

    ``limited="auto"`` infers limits from unequal range endpoints when compiler autolimits is enabled.
    Hinge ranges are in degrees unless ``<compiler angle="radian"/>``.
    """
    limited = _joint_attribute(joint, "limited") or "auto"
    jnt_range = _joint_attribute(joint, "range")
    if limited == "false":
        return None
    lower, upper = (0.0, 0.0) if jnt_range is None else (float(jnt_range[0]), float(jnt_range[1]))
    if limited == "auto":
        if joint.root.compiler.autolimits == "false" and (lower != 0.0 or upper != 0.0):
            raise ValueError("MJCF joint with a range requires explicit limited=true/false when autolimits=false.")
        # Equal endpoints (including the default range (0, 0)) do not enable automatic limits.
        if np.isfinite(lower) and lower == upper:
            return None
    if not np.isfinite([lower, upper]).all() or lower >= upper:
        raise ValueError("Invalid MJCF joint range: expected finite lower < upper for a limited joint.")
    if _joint_type(joint) == "hinge" and joint.root.compiler.angle != "radian":
        lower, upper = np.deg2rad(lower), np.deg2rad(upper)
    return lower, upper


def _joint_type(joint) -> str:
    """Type of an MJCF joint: its own, else the one of its default class, else MuJoCo's default, a hinge."""
    return _joint_attribute(joint, "type") or "hinge"


def _joint_axis(joint) -> np.ndarray:
    """Unit axis of an MJCF joint.

    The axis falls back to the default class and then to MuJoCo's default (0, 0, 1). MuJoCo only uses its
    direction and normalizes it, so that a slide joint moves by its joint value whatever the length given.
    """
    axis = _joint_attribute(joint, "axis")
    if axis is None:
        return np.array([0.0, 0.0, 1.0])
    axis = np.array(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm < 1e-14:
        raise ValueError("MJCF joint axis must not be zero.")
    return axis / norm


def joint_to_joint(joint, base: Optional[transform.Transform] = None):
    base = base or transform.Transform()
    return frame.Joint(
        joint.name,
        offset=base * transform.Transform(pos=joint.pos),
        joint_type=JOINT_TYPE_MAP[_joint_type(joint)],
        axis=_joint_axis(joint).tolist(),
        limits=joint_limits(joint),
    )


def joint_to_frame_name(joint, parent_link_name: str) -> str:
    joint_name = getattr(joint, "name", None)
    if joint_name not in (None, "", "none"):
        return joint_name + "_joint_frame"  # type: ignore
    return parent_link_name + "_joint_frame"


def add_composite_joint(root_frame, joints, base: Optional[transform.Transform] = None):
    base = base or transform.Transform()
    if len(joints) > 0:
        root_frame.children = root_frame.children + [
            frame.Frame(
                joint_to_frame_name(joints[0], root_frame.link.name),
                link=frame.Link(name=root_frame.link.name + "_child"),
                joint=joint_to_joint(joints[0], base),
            )
        ]
        ret, offset = add_composite_joint(root_frame.children[-1], joints[1:])
        return ret, root_frame.joint.offset * offset
    else:
        return root_frame, root_frame.joint.offset


def _build_chain_recurse(root_frame, root_body, compiler=None):
    base = root_frame.link.offset
    cur_frame, cur_base = add_composite_joint(root_frame, root_body.joint, base)
    jbase = cur_base.inverse() * base
    if len(root_body.joint) > 0:
        cur_frame.link.visuals = geoms_to_visuals(root_body.geom, jbase, compiler)
    else:
        cur_frame.link.visuals = geoms_to_visuals(root_body.geom, compiler=compiler)
    for b in root_body.body:
        cur_frame.children = cur_frame.children + [frame.Frame()]
        next_frame = cur_frame.children[-1]
        next_frame.name = b.name + "_frame"
        next_frame.link = body_to_link(b, jbase, compiler)
        _build_chain_recurse(next_frame, b, compiler)


def build_chain_from_mjcf(data: Union[str, TextIO], model_dir: str = "") -> chain.Chain:
    """
    Build a Chain object from MJCF data.

    Parameters
    ----------
    data : str or TextIO
        MJCF string data or file object.

    Returns
    -------
    chain.Chain
        Chain object created from MJCF.
    """
    if isinstance(data, io.TextIOBase):
        data = data.read()
    model = mjcf_parser.from_xml_string(data, model_dir=model_dir)
    root_body = model.worldbody.body[0]
    compiler = model.compiler
    root_frame = frame.Frame(
        root_body.name + "_frame", link=body_to_link(root_body, compiler=compiler), joint=frame.Joint()
    )
    _build_chain_recurse(root_frame, root_body, compiler)
    return chain.Chain(root_frame)


def _resolve_body_serial_frame_name(mjcf_chain: chain.Chain, link_name: str) -> str:
    target_frame = mjcf_chain.find_frame(link_name + "_frame")
    if target_frame is None:
        target_frame = mjcf_chain.find_frame(link_name)
        if target_frame is None:
            raise ValueError("Invalid link name %s." % link_name)
    while len(target_frame.children) == 1 and target_frame.children[0].joint.joint_type != "fixed":
        target_frame = target_frame.children[0]
    return target_frame.name


def build_serial_chain_from_mjcf(
    data: Union[str, TextIO], end_link_name: str, root_link_name: str = "", model_dir: str = ""
) -> chain.SerialChain:
    """
    Build a SerialChain object from MJCF data.

    Parameters
    ----------
    data : str
        MJCF string data.
    end_link_name : str
        The name of the link that is the end effector.
    root_link_name : str, optional
        The name of the root link.

    Returns
    -------
    chain.SerialChain
        SerialChain object created from MJCF.
    """
    if isinstance(data, io.TextIOBase):
        data = data.read()
    mjcf_chain = build_chain_from_mjcf(data, model_dir)
    return chain.SerialChain(
        mjcf_chain,
        _resolve_body_serial_frame_name(mjcf_chain, end_link_name),
        "" if root_link_name == "" else _resolve_body_serial_frame_name(mjcf_chain, root_link_name),
    )
