import math

import pytest

from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio


@pytest.mark.parametrize("invalid_rate", [-math.inf, math.nan, 0.0, 29.0, 201.0, math.inf])
def test_invalid_steer_ratio_rate_uses_full_live_ratio(invalid_rate):
  assert resolve_vehicle_model_steer_ratio(14.75, invalid_rate, 0.0) == pytest.approx(14.75)


@pytest.mark.parametrize(("rate", "expected"), [(30.0, 4.425), (80.0, 11.8), (100.0, 14.75), (200.0, 29.5)])
def test_valid_steer_ratio_rate_scales_live_ratio(rate, expected):
  assert resolve_vehicle_model_steer_ratio(14.75, rate, 0.0) == pytest.approx(expected)


def test_custom_steer_ratio_overrides_live_ratio_rate():
  assert resolve_vehicle_model_steer_ratio(14.75, 80.0, 150.0) == pytest.approx(15.0)


@pytest.mark.parametrize("invalid_custom", [-math.inf, math.nan, -10.0, 0.0, 10.0, math.inf])
def test_invalid_custom_ratio_uses_live_scaling(invalid_custom):
  assert resolve_vehicle_model_steer_ratio(14.75, 80.0, invalid_custom) == pytest.approx(11.8)
