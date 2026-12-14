"""Tests de kinematics.py: FK vectorizada y composición de TF."""

import math

import numpy as np
import pytest

from my_ur_control.ur_kinematics import Pose, URKinematicsModel
from ur3_analysis.kinematics import (TcpKinematics, invert_transform, joint_order,
                                     lookup_transform, make_transform, quat_to_matrix)


def random_model(seed=0):
    rng = np.random.default_rng(seed)
    poses = tuple(Pose(*rng.uniform(-0.3, 0.3, 3), *rng.uniform(-math.pi, math.pi, 3))
                  for _ in range(6))
    return URKinematicsModel(joint_origins=poses, calibration_hash="test", source_file="test")


def test_vectorized_fk_matches_ur_kinematics():
    model = random_model()
    kin = TcpKinematics(model)
    q = np.random.default_rng(1).uniform(-math.pi, math.pi, (50, 6))
    batch = kin.tool0(q)
    for qi, Ti in zip(q, batch):
        assert Ti == pytest.approx(model.forward_kinematics(qi), abs=1e-12)


def test_tcp_applies_tool_and_base_offsets():
    model = random_model(2)
    T_tool = make_transform((0, 0, 0.1173), (0, 0, 0, 1))
    T_base = make_transform((0.5, 0, 0), (0, 0, math.sin(0.3), math.cos(0.3)))
    kin = TcpKinematics(model, T_tool0_tcp=T_tool, T_base_robot=T_base)
    q = np.zeros((1, 6))
    expected = T_base @ model.forward_kinematics(q[0]) @ T_tool
    assert kin.tcp(q)[0] == pytest.approx(expected, abs=1e-12)


def test_quaternion_rotation():
    # 90 grados alrededor de Z
    R = quat_to_matrix(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert R @ [1, 0, 0] == pytest.approx([0, 1, 0], abs=1e-12)


def test_lookup_transform_chain_and_inverse():
    T_ab = make_transform((0, 0, 0.05), (0, 0, 0, 1))
    T_bc = make_transform((0, 0, 0.0573), (0, 0, 0, 1))
    T_cd = make_transform((0.01, 0, 0.0075), (1, 0, 0, 0))
    edges = [("tool0", "body", T_ab), ("body", "cup", T_bc), ("cup", "tcp", T_cd)]
    T = lookup_transform(edges, "tool0", "tcp")
    assert T == pytest.approx(T_ab @ T_bc @ T_cd)
    assert lookup_transform(edges, "tcp", "tool0") == pytest.approx(invert_transform(T))
    assert lookup_transform(edges, "body", "body") == pytest.approx(np.eye(4))
    with pytest.raises(KeyError):
        lookup_transform(edges, "tool0", "world")


def test_joint_order_by_name_and_prefix():
    names = ["wrist_3_joint", "elbow_joint", "shoulder_pan_joint",
             "wrist_1_joint", "shoulder_lift_joint", "wrist_2_joint"]
    idx = joint_order(names)
    assert [names[i] for i in idx] == ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                       "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
    assert joint_order(["ur_" + n for n in names]) == idx
    with pytest.raises(ValueError):
        joint_order(names[:5])
