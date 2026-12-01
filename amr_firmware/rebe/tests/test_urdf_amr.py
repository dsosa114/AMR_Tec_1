"""Geometry of the real AMR_Tec_1 URDF (copied from dsosa114/AMR_Tec_1/amr_description @1ce9b44, 2026-11-30)."""
import math
from pathlib import Path

import pytest

from rebe.config import load_default_params
from rebe.config.urdf import extrinsics_in_body, height_above_ground, vehicle_geometry_from_urdf

XACRO = Path(__file__).parent / "data" / "amr_description" / "urdf" / "amr.urdf.xacro"
GENERATED = XACRO.with_name("amr.urdf")


def test_geometry_rep103_base_link():
    g = vehicle_geometry_from_urdf(str(XACRO))
    assert g.wheelbase == pytest.approx(1.400, abs=1e-3)
    assert g.track_front == pytest.approx(0.98, abs=1e-3) and g.track_rear == pytest.approx(0.896, abs=1e-3)
    assert g.wheel_radius == pytest.approx(0.288, abs=1e-3)
    # since 1ce9b44 base_link is REP-103 (x forward): the rear axle is 0.686 m behind its origin
    assert g.forward_yaw_in_base == pytest.approx(0.0, abs=1e-3)
    assert g.base_in_rear_axle == pytest.approx((0.686, 0.0, 0.0), abs=1e-3)
    P = load_default_params()
    assert P.vehicle.wheelbase == pytest.approx(g.wheelbase, abs=0.01)


def test_zed_extrinsics_left_lens_and_data_yaw():
    g = vehicle_geometry_from_urdf(str(XACRO))
    cam = extrinsics_in_body(str(XACRO), "ZED_link", g, lateral_offset=0.06, data_yaw=0.0)
    assert (cam.x, cam.y, cam.yaw) == pytest.approx((1.647, 0.058, 0.0), abs=2e-3)
    assert height_above_ground(str(XACRO), "ZED_link") == pytest.approx(0.883, abs=1e-3)
    # without data_yaw the CAD orientation of the link (x to the right) shows up as -90 deg
    raw = extrinsics_in_body(str(XACRO), "ZED_link", g)
    assert raw.yaw == pytest.approx(-math.pi / 2, abs=1e-3)


def test_generated_urdf_is_stale():
    """amr.urdf in the repo still has the old CAD orientation (+Y forward); the launch uses the xacro."""
    g_old = vehicle_geometry_from_urdf(str(GENERATED))
    assert g_old.forward_yaw_in_base == pytest.approx(math.pi / 2, abs=1e-3)
    assert g_old.wheelbase == pytest.approx(vehicle_geometry_from_urdf(str(XACRO)).wheelbase, abs=1e-6)


def test_xacro_macros_and_expressions():
    from rebe.config.urdf import load_robot
    root = load_robot(str(XACRO))
    steer = [j for j in root.findall("joint") if j.get("type") == "revolute"]
    assert len(steer) == 2
    assert float(steer[0].find("limit").get("upper")) == pytest.approx(0.5236, abs=1e-4)   # +-30 deg
    rpy = [j.find("origin").get("rpy") for j in root.findall("joint") if j.get("name") == "ZED_joint"][0]
    assert float(rpy.split()[2]) == pytest.approx(-math.pi / 2)
