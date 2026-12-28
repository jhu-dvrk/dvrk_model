"""Run with ROS sourced: python3 -m unittest discover -s scripts/tests."""

import itertools
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import numpy as np
import xacro

from scripts.verify_instrument_dh import load_json
from scripts.verify_instrument_visual import rotation_matrix


def transform(rpy=(0, 0, 0), xyz=(0, 0, 0)):
    result = np.eye(4)
    result[:3, :3] = rotation_matrix(rpy)
    result[:3, 3] = xyz
    return result


def quarter_turns(angle):
    # Controller files store pi/2 rounded to 1.5708 and the URDF writes exact
    # pi/2.  Refuse other angles so that a wrong value is not rounded away.
    result = round(angle / (math.pi / 2)) * math.pi / 2
    if abs(angle - result) > 1e-5:
        raise ValueError(f"{angle} is not a quarter turn")
    return result


def modified_dh(rows, values):
    # Rx(alpha) Tx(A) Rz(theta) Tz(D); the joint value and its offset add to
    # theta for revolute rows and to D for prismatic rows.
    result = np.eye(4)
    for row, value in zip(rows, values):
        theta, d = row["theta"], row["D"]
        if row["type"] == "revolute":
            theta += quarter_turns(row.get("offset", 0)) + value
        else:
            d += row.get("offset", 0) + value
        result = (result @ transform((quarter_turns(row["alpha"]), 0, 0), (row["A"], 0, 0))
                  @ transform((0, 0, theta), (0, 0, d)))
    return result


def forward(urdf, base, tip, values):
    # Mimic joints follow their driver, so the published insertion moves both
    # Si PSM half-travel stages and pitch moves the whole parallelogram.  URDF
    # defaults apply: no origin is the identity, no axis is 1 0 0.
    by_child = {joint.find("child").get("link"): joint for joint in urdf.findall("joint")}
    result = np.eye(4)
    while tip != base:
        joint = by_child[tip]
        origin = joint.find("origin")
        origin = origin.attrib if origin is not None else {}
        local = transform([float(v) for v in origin.get("rpy", "0 0 0").split()],
                          [float(v) for v in origin.get("xyz", "0 0 0").split()])
        if joint.get("type") != "fixed":
            axis = joint.find("axis")
            axis = np.array([float(v) for v in (axis.get("xyz") if axis is not None else "1 0 0").split()])
            mimic = joint.find("mimic")
            value = (values[mimic.get("joint")] * float(mimic.get("multiplier", "1"))
                     + float(mimic.get("offset", "0"))
                     if mimic is not None else values[joint.get("name")])
            motion = np.eye(4)
            if joint.get("type") == "prismatic":
                motion[:3, 3] = axis * value
            else:
                skew = np.cross(np.eye(3), axis)
                motion[:3, :3] = np.eye(3) + math.sin(value) * skew + (1 - math.cos(value)) * skew @ skew
            local = local @ motion
        result = local @ result
        tip = joint.find("parent").get("link")
    return result


class SiArmKinematicsTest(unittest.TestCase):
    def setUp(self):
        self.source = Path(__file__).resolve().parents[2]
        self.kinematic = self.source.parents[1] / "cisst-saw/sawIntuitiveResearchKit/share/kinematic"
        if not self.kinematic.is_dir():
            self.skipTest("requires sibling sawIntuitiveResearchKit kinematic configurations")
        lookup = patch("ament_index_python.packages.get_package_share_directory",
                       return_value=str(self.source))
        lookup.start()
        self.addCleanup(lookup.stop)

    def expand(self, arm):
        # The current defaults, written out so that a new default does not
        # change what is tested.  The instrument hangs below adaptor_link; the
        # ECM tip test assumes the straight endoscope.
        mappings = {"PSM1": {"instrument": "420006"}, "ECM": {"endoscope": "Si_straight"}}[arm]
        return ET.fromstring(xacro.process_file(
            str(self.source / f"urdf/Si/{arm}.urdf.xacro"),
            mappings=mappings,
        ).toxml())

    def rows(self, name):
        # Like cisst, read "links" first, then "joints".
        dh = load_json(self.kinematic / name)["DH"]
        self.assertEqual(dh["convention"], "modified")
        return dh["links"] if "links" in dh else dh["joints"]

    def test_psm_adaptor_is_controller_instrument_base(self):
        # Over the PSM_Si.json joint limits, RCM_link to adaptor_link is the
        # controller's instrument base, so yaw and pitch pivot the shaft about
        # RCM_link.  Before #9 was fixed it was up to 82.5 mm and 9.3 deg off.
        # PSM_base.urdf.xacro notes micrometre residuals, hence atol 1e-5.
        rows = self.rows("PSM_Si.json")
        urdf = self.expand("PSM1")
        for values in itertools.product(*(np.linspace(row["qmin"], row["qmax"], 5) for row in rows)):
            actual = forward(urdf, "PSM1_RCM_link", "PSM1_adaptor_link",
                             dict(zip(("yaw", "pitch", "insertion"), values)))
            np.testing.assert_allclose(actual, modified_dh(rows, values), atol=1e-5,
                                       err_msg=f"yaw, pitch, insertion = {np.round(values, 4)}")

    def test_ecm_tip_is_controller_tip(self):
        # ECM_Si.json followed by the controller's straight endoscope tool
        # offset, a -pi/2 turn about Z (mtsIntuitiveResearchKitECM).
        rows = self.rows("ECM_Si.json")
        urdf = self.expand("ECM")
        tool = transform((0, 0, -math.pi / 2))
        for values in itertools.product(*(np.linspace(row["qmin"], row["qmax"], 3) for row in rows)):
            actual = forward(urdf, "ECM_RCM_link", "ECM_tip_link",
                             dict(zip(("yaw", "pitch", "insertion", "roll"), values)))
            np.testing.assert_allclose(actual, modified_dh(rows, values) @ tool, atol=1e-5,
                                       err_msg=f"yaw, pitch, insertion, roll = {np.round(values, 4)}")

    def test_link_frames_follow_physical_dh(self):
        # Arm meshes are attached to the physical linkage, so each link from
        # yaw_link on is the frame of one physical DH row.  The coordinates are
        # [yaw, 0, pitch, -pitch, pitch] followed by two half-travel PSM
        # insertion stages or one full-travel ECM stage.  The URDF copies these
        # constants, hence atol 1e-9.
        usm = ("yaw_link", "yaw_offset_link", "pitch_link", "pitch_2_link", "pitch_3_link")
        for arm, name, links, coordinates in (
                ("PSM1", "PSM_Si_physical.json", usm + ("insertion_1_link", "insertion_2_link"),
                 lambda yaw, pitch, insertion: (yaw, 0, pitch, -pitch, pitch, insertion / 2, insertion / 2)),
                ("ECM", "ECM_Si_physical.json", usm + ("insertion_link",),
                 lambda yaw, pitch, insertion: (yaw, 0, pitch, -pitch, pitch, insertion))):
            with self.subTest(arm=arm):
                rows = self.rows(name)
                self.assertEqual(len(rows), len(links))
                urdf = self.expand(arm)
                for values in itertools.product((-1.0, 0.0, 1.0), (-0.9, 0.0, 0.9), (0.0, 0.1, 0.2)):
                    joints = dict(zip(("yaw", "pitch", "insertion"), values))
                    for count, link in enumerate(links, 1):
                        np.testing.assert_allclose(
                            forward(urdf, f"{arm}_base_link", f"{arm}_{link}", joints),
                            modified_dh(rows[:count], coordinates(*values)), atol=1e-9,
                            err_msg=f"{arm}_{link} at yaw, pitch, insertion = {values}")

    def test_fixed_joints_derive_from_both_dh_files(self):
        # inv(T_RCM_to_physical_tip(q=0)) * T_RCM_to_instrument_base(q=0), as
        # the comment above PSM adaptor_fixed says.  The ECM carriage_fixed
        # adds a pi turn, which the endoscope's +pi/2 lens turn completes to the
        # controller's -pi/2.  The physical tip uses the URDF base_fixed, which
        # the tests above check.
        for arm, physical, controller, parent, child, turn in (
                ("PSM1", "PSM_Si_physical.json", "PSM_Si.json", "insertion_2_link", "adaptor_link", 0),
                ("ECM", "ECM_Si_physical.json", "ECM_Si.json", "insertion_link", "carriage_link", math.pi)):
            with self.subTest(arm=arm):
                urdf = self.expand(arm)
                tip = (forward(urdf, f"{arm}_RCM_link", f"{arm}_base_link", {})
                       @ modified_dh(self.rows(physical), itertools.repeat(0)))
                # Yaw, pitch and insertion rows only; the ECM roll follows carriage_link.
                base = modified_dh(self.rows(controller)[:3], itertools.repeat(0))
                np.testing.assert_allclose(forward(urdf, f"{arm}_{parent}", f"{arm}_{child}", {}),
                                           np.linalg.inv(tip) @ base @ transform((0, 0, turn)), atol=1e-9)


if __name__ == "__main__":
    unittest.main()
