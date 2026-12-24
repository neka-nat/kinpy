"""SDF fixed joints have no <axis> element and must still be parsed."""
import unittest

import numpy as np

import kinpy as kp

SDF_INERTIAL = """
      <inertial>
        <mass>1</mass>
        <inertia><ixx>1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1</iyy><iyz>0</iyz><izz>1</izz></inertia>
      </inertial>
"""

FIXED_JOINT_SDF = """
<sdf version="1.6">
  <model name="fixed_joint_test">
    <link name="base">{SDF_INERTIAL}</link>
    <link name="l1"><pose>0 0 1 0 0 0</pose>{SDF_INERTIAL}</link>
    <link name="tip"><pose>0.5 0 1 0 0 0</pose>{SDF_INERTIAL}</link>
    <joint name="j1" type="revolute">
      <parent>base</parent>
      <child>l1</child>
      <axis><xyz>0 0 1</xyz></axis>
    </joint>
    <joint name="j2" type="fixed">
      <parent>l1</parent>
      <child>tip</child>
    </joint>
  </model>
</sdf>
""".format(
    SDF_INERTIAL=SDF_INERTIAL
)


class SDFFixedJointTest(unittest.TestCase):
    def test_fixed_joint_without_axis_is_parsed(self):
        chain = kp.build_chain_from_sdf(FIXED_JOINT_SDF)
        self.assertEqual(["j1"], chain.get_joint_parameter_names())
        self.assertEqual("fixed", chain.find_frame("tip_frame").joint.joint_type)

    def test_fixed_joint_follows_its_parent(self):
        chain = kp.build_chain_from_sdf(FIXED_JOINT_SDF)
        poses = chain.forward_kinematics({"j1": np.pi / 2})
        np.testing.assert_allclose(poses["l1"].pos, [0.0, 0.0, 1.0], atol=1e-12)
        np.testing.assert_allclose(poses["tip"].pos, [0.0, 0.5, 1.0], atol=1e-12)


if __name__ == "__main__":
    unittest.main()
