import unittest

import numpy as np

import kinpy as kp


SIMPLE_MJCF = b"""
<mujoco model="test">
  <worldbody>
    <body name="base" pos="0 0 0" quat="1 0 0 0">
      <body name="link1" pos="0 0 0" quat="1 0 0 0">
        <geom name="link1_box" type="box" size="0.1 0.2 0.3"/>
        <joint name="j1" type="hinge" axis="0 0 1"/>
        <body name="link2" pos="0 0 0" quat="1 0 0 0">
          <geom name="link2_cylinder" type="cylinder" size="0.05 0.4"/>
          <joint name="j2" type="hinge" axis="0 0 1"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"""

ORIENTED_MJCF = """
<mujoco model="oriented">
  {compiler}
  <worldbody>
    <body name="base" pos="0 0 1">
      <body name="link1" pos="1 0 0" {orientation}>
        <geom name="link1_box" type="box" size="0.1 0.2 0.3" {orientation}/>
        <joint name="j1" type="hinge" axis="0 0 1"/>
        <body name="link2" pos="1 0 0"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""


def _oriented_link2_position(orientation, compiler=""):
    mjcf_chain = kp.build_chain_from_mjcf(ORIENTED_MJCF.format(orientation=orientation, compiler=compiler))
    return mjcf_chain.forward_kinematics([0.0])["link2"].pos


class TestMjcf(unittest.TestCase):
    def test_body_orientation_attributes(self):
        # A quarter turn about z, written in each way MJCF allows.
        orientations = [
            'quat="0.7071067811865476 0 0 0.7071067811865476"',
            'euler="0 0 90"',
            'axisangle="0 0 2 90"',
            'xyaxes="0 2 0 -3 0 0"',
        ]
        for orientation in orientations:
            with self.subTest(orientation=orientation):
                np.testing.assert_allclose(_oriented_link2_position(orientation), [1.0, 1.0, 1.0], atol=1e-12)

        # zaxis is the minimal rotation taking (0, 0, 1) to the given axis.
        np.testing.assert_allclose(_oriented_link2_position('zaxis="2 0 0"'), [1.0, 0.0, 0.0], atol=1e-12)
        np.testing.assert_allclose(_oriented_link2_position('zaxis="0 0 -1"'), [2.0, 0.0, 1.0], atol=1e-12)

    def test_body_orientation_follows_compiler_settings(self):
        radian = '<compiler angle="radian"/>'
        np.testing.assert_allclose(
            _oriented_link2_position('euler="0 0 1.5707963267948966"', radian), [1.0, 1.0, 1.0], atol=1e-12
        )
        np.testing.assert_allclose(
            _oriented_link2_position('axisangle="0 0 1 1.5707963267948966"', radian), [1.0, 1.0, 1.0], atol=1e-12
        )
        # Lower case axes rotate with the frame, upper case axes are fixed.
        np.testing.assert_allclose(_oriented_link2_position('euler="90 0 90"'), [1.0, 0.0, 2.0], atol=1e-12)
        np.testing.assert_allclose(
            _oriented_link2_position('euler="90 0 90"', '<compiler eulerseq="XYZ"/>'), [1.0, 1.0, 1.0], atol=1e-12
        )

    def test_geom_orientation_attributes(self):
        mjcf_chain = kp.build_chain_from_mjcf(ORIENTED_MJCF.format(orientation='euler="0 0 90"', compiler=""))
        visual = mjcf_chain.visuals_map()["link1_child"][0]
        np.testing.assert_allclose(
            np.abs(visual.offset.rot), [0.7071067811865476, 0.0, 0.0, 0.7071067811865476], atol=1e-12
        )

    def test_primitive_geoms_are_converted_to_visuals(self):
        mjcf_chain = kp.build_chain_from_mjcf(SIMPLE_MJCF)
        visuals_map = mjcf_chain.visuals_map()

        self.assertEqual("box", visuals_map["link1_child"][0].geom_type)
        self.assertEqual([0.2, 0.4, 0.6], list(visuals_map["link1_child"][0].geom_param))

        self.assertEqual("cylinder", visuals_map["link2_child"][0].geom_type)
        self.assertEqual((0.05, 0.8), tuple(visuals_map["link2_child"][0].geom_param))

    def test_serial_chain_reaches_target_body_joint(self):
        link1_chain = kp.build_serial_chain_from_mjcf(SIMPLE_MJCF, "link1")
        self.assertEqual(["j1"], link1_chain.get_joint_parameter_names())

        link2_chain = kp.build_serial_chain_from_mjcf(SIMPLE_MJCF, "link2")
        self.assertEqual(["j1", "j2"], link2_chain.get_joint_parameter_names())

    def test_so101_serial_chain_joint_counts(self):
        with open("examples/SO101/so101_new_calib.xml", "rb") as f:
            data = f.read()

        gripper_chain = kp.build_serial_chain_from_mjcf(data, "gripper", model_dir="examples/SO101/")
        self.assertEqual(
            ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            gripper_chain.get_joint_parameter_names(),
        )

        wrist_camera_chain = kp.build_serial_chain_from_mjcf(data, "wrist_camera_mount", model_dir="examples/SO101/")
        self.assertEqual(
            ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            wrist_camera_chain.get_joint_parameter_names(),
        )

        wrist_camera_adapter_chain = kp.build_serial_chain_from_mjcf(
            data, "wrist_camera_adapter", model_dir="examples/SO101/"
        )
        self.assertEqual(
            ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
            wrist_camera_adapter_chain.get_joint_parameter_names(),
        )

        jaw_chain = kp.build_serial_chain_from_mjcf(data, "moving_jaw_so101_v1", model_dir="examples/SO101/")
        self.assertEqual(
            ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"],
            jaw_chain.get_joint_parameter_names(),
        )


if __name__ == "__main__":
    unittest.main()
