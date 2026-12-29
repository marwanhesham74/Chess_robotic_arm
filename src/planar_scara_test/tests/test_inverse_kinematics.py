"""Regression checks for the installed planar kinematics model."""

import numpy as np
import pytest

from planar_scara_test import cli, inverse_kinematics


@pytest.mark.parametrize("arm", ["robot1", "robot2"])
def test_forward_inverse_round_trip(arm):
    model, _ = inverse_kinematics.load()
    expected = np.array([1.0, -0.7])
    target = inverse_kinematics.tcp(model, arm, expected)[:2]

    solutions = inverse_kinematics.raw_ik(model, arm, target)

    assert any(np.allclose(solution, expected, atol=1e-4) for solution in solutions)
    for solution in solutions:
        np.testing.assert_allclose(
            inverse_kinematics.tcp(model, arm, solution)[:2], target, atol=1e-5
        )


def test_legacy_cli_exports_same_solver():
    assert cli.ik is inverse_kinematics.ik
    assert cli.load is inverse_kinematics.load
