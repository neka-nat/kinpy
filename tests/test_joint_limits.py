import unittest

import numpy as np

import kinpy as kp

LIMITED_URDF = """
<robot name="limit_test">
  <link name="base"/>
  <link name="l1"/>
  <link name="l2"/>
  <link name="l3"/>
  <link name="tip"/>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="l1"/>
    <axis xyz="0 0 1"/>
    <limit lower="0" upper="0.1" effort="1" velocity="1"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="l1"/>
    <child link="l2"/>
    <axis xyz="0 0 1"/>
    <limit lower="0" upper="2" effort="1" velocity="1"/>
  </joint>
  <joint name="j3" type="continuous">
    <parent link="l2"/>
    <child link="l3"/>
    <origin xyz="1 0 0"/>
    <axis xyz="0 0 1"/>
    <limit effort="1" velocity="1"/>
  </joint>
  <joint name="j4" type="prismatic">
    <parent link="l3"/>
    <child link="tip"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.5" upper="0.25" effort="1" velocity="1"/>
  </joint>
</robot>
"""

SDF_INERTIAL = """
      <inertial>
        <mass>1</mass>
        <inertia><ixx>1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1</iyy><iyz>0</iyz><izz>1</izz></inertia>
      </inertial>
"""

LIMITED_SDF = f"""
<sdf version="1.6">
  <model name="limit_test">
    <link name="base">{SDF_INERTIAL}</link>
    <link name="l1">{SDF_INERTIAL}</link>
    <link name="tip">{SDF_INERTIAL}</link>
    <joint name="j1" type="revolute">
      <parent>base</parent>
      <child>l1</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>0</lower><upper>0.1</upper></limit>
      </axis>
    </joint>
    <joint name="j2" type="prismatic">
      <parent>l1</parent>
      <child>tip</child>
      <axis>
        <xyz>1 0 0</xyz>
        <limit><lower>-1e16</lower><upper>0.25</upper></limit>
      </axis>
    </joint>
  </model>
</sdf>
"""

LIMITED_MJCF = """
<mujoco model="limit_test">
  <compiler angle="{angle}"/>
  <default>
    <joint range="-1 1"/>
    <default class="free">
      <joint limited="false"/>
    </default>
    <default class="wide">
      <joint range="-2 2"/>
    </default>
  </default>
  <worldbody>
    <body name="base">
      <body name="l1" childclass="wide">
        <joint name="j1" type="hinge" axis="0 0 1" range="0 90"/>
        <body name="l2">
          <joint name="j2" type="hinge" axis="0 0 1"/>
          <body name="l3">
            <joint name="j3" type="hinge" axis="0 0 1" class="free"/>
            <body name="tip">
              <joint name="j4" type="slide" axis="1 0 0" range="-0.5 0.25" limited="true"/>
              <body name="tip2">
                <joint name="j5" type="hinge" axis="0 0 1" class="main"/>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"""


class TestJointLimits(unittest.TestCase):
    def test_urdf_limits(self):
        chain = kp.build_chain_from_urdf(LIMITED_URDF)
        self.assertEqual(["j1", "j2", "j3", "j4"], chain.get_joint_parameter_names())
        self.assertEqual(
            [(0.0, 0.1), (0.0, 2.0), (-np.inf, np.inf), (-0.5, 0.25)],
            chain.get_joint_limits(),
        )
        serial_chain = kp.build_serial_chain_from_urdf(LIMITED_URDF, "l2")
        self.assertEqual([(0.0, 0.1), (0.0, 2.0)], serial_chain.get_joint_limits())
        self.assertIsNone(chain.find_frame("l3_frame").joint.limits)

    def test_sdf_limits(self):
        chain = kp.build_chain_from_sdf(LIMITED_SDF)
        self.assertEqual([(0.0, 0.1), (-np.inf, 0.25)], chain.get_joint_limits())

    def test_mjcf_limits_in_degrees(self):
        chain = kp.build_chain_from_mjcf(LIMITED_MJCF.format(angle="degree"))
        self.assertEqual(["j1", "j2", "j3", "j4", "j5"], chain.get_joint_parameter_names())
        expected = [
            (0.0, np.pi / 2),  # own range, degrees
            (-np.deg2rad(2.0), np.deg2rad(2.0)),  # childclass "wide"
            (-np.inf, np.inf),  # class "free" sets limited="false"
            (-0.5, 0.25),  # slide ranges are lengths and are never converted
            (-np.deg2rad(1.0), np.deg2rad(1.0)),  # explicit class="main" overrides the childclass
        ]
        np.testing.assert_allclose(expected, chain.get_joint_limits())

    def test_mjcf_limits_in_radians(self):
        chain = kp.build_chain_from_mjcf(LIMITED_MJCF.format(angle="radian"))
        np.testing.assert_allclose(
            [(0.0, 90.0), (-2.0, 2.0), (-np.inf, np.inf), (-0.5, 0.25), (-1.0, 1.0)],
            chain.get_joint_limits(),
        )

    def test_mjcf_autolimits_disabled(self):
        data = LIMITED_MJCF.format(angle="radian").replace(
            '<compiler angle="radian"/>', '<compiler angle="radian" autolimits="false"/>'
        )
        chain = kp.build_chain_from_mjcf(data)
        limits = chain.get_joint_limits()
        self.assertEqual((-0.5, 0.25), limits[3])
        for i in (0, 1, 2, 4):
            self.assertEqual((-np.inf, np.inf), limits[i])

    def test_so101_mjcf_limits(self):
        with open("examples/SO101/so101_new_calib.xml", "rb") as f:
            data = f.read()
        chain = kp.build_serial_chain_from_mjcf(data, "gripper", model_dir="examples/SO101/")
        limits = chain.get_joint_limits()
        self.assertEqual(5, len(limits))
        np.testing.assert_allclose((-1.9198621771937616, 1.9198621771937634), limits[0])
        np.testing.assert_allclose((-1.69, 1.69), limits[2])

    def test_invalid_limits(self):
        with self.assertRaises(ValueError):
            kp.frame.Joint("j", joint_type="revolute", limits=(1.0, -1.0))


class TestInverseKinematicsLimits(unittest.TestCase):
    def setUp(self):
        self.chain = kp.build_serial_chain_from_urdf(LIMITED_URDF, "l2")

    def _pose_error(self, th, target):
        return np.max(np.abs(self.chain.forward_kinematics(th).matrix() - target.matrix()))

    def test_ik_respects_limits(self):
        # Reported in #35: the unconstrained solver returns j1 ~= 0.5, outside [0, 0.1].
        target = self.chain.forward_kinematics([0.1, 0.9])
        th = self.chain.inverse_kinematics(target, initial_state=np.zeros(2))
        lower, upper = np.array(self.chain.get_joint_limits()).T
        self.assertTrue(np.all(th >= lower) and np.all(th <= upper), th)
        self.assertLess(self._pose_error(th, target), 1e-4)

    def test_ik_initial_state_outside_limits(self):
        target = self.chain.forward_kinematics([0.05, 1.5])
        th = self.chain.inverse_kinematics(target, initial_state=np.array([3.0, -3.0]))
        lower, upper = np.array(self.chain.get_joint_limits()).T
        self.assertTrue(np.all(th >= lower) and np.all(th <= upper), th)
        self.assertLess(self._pose_error(th, target), 1e-4)

    def test_ik_without_limits(self):
        target = self.chain.forward_kinematics([0.1, 0.9])
        th = self.chain.inverse_kinematics(target, initial_state=np.zeros(2), respect_limits=False)
        self.assertGreater(th[0], 0.1)
        self.assertLess(self._pose_error(th, target), 1e-4)

    def test_ik_with_partially_limited_chain(self):
        chain = kp.build_serial_chain_from_urdf(LIMITED_URDF, "tip")
        th_goal = [0.05, 1.0, -0.7, 0.1]
        target = chain.forward_kinematics(th_goal)
        th = chain.inverse_kinematics(target, initial_state=np.array([0.0, 0.5, 0.0, 0.0]))
        lower, upper = np.array(chain.get_joint_limits()).T
        self.assertTrue(np.all(th >= lower) and np.all(th <= upper), th)
        self.assertLess(np.max(np.abs(chain.forward_kinematics(th).matrix() - target.matrix())), 1e-4)

    def test_ik_kuka_within_limits(self):
        with open("examples/kuka_iiwa/model.urdf") as f:
            chain = kp.build_serial_chain_from_urdf(f.read(), "lbr_iiwa_link_7")
        limits = np.array(chain.get_joint_limits())
        self.assertTrue(np.isfinite(limits).all())
        for th_goal in (
            [0.0, -0.785, 0.0, 1.571, 0.0, 0.785, 0.0],
            [0.5, 0.4, -0.3, -1.2, 0.8, 1.0, -0.5],
        ):
            with self.subTest(th_goal=th_goal):
                target = chain.forward_kinematics(th_goal)
                th = chain.inverse_kinematics(target, initial_state=np.array(th_goal) + 0.2)
                self.assertTrue(np.all(th >= limits[:, 0]) and np.all(th <= limits[:, 1]), th)
                error = np.max(np.abs(chain.forward_kinematics(th).matrix() - target.matrix()))
                self.assertLess(error, 1e-4)


if __name__ == "__main__":
    unittest.main()
