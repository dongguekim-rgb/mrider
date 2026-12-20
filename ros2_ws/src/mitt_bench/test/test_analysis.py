# Copyright 2026 MRider team contributors
# SPDX-License-Identifier: Apache-2.0
"""ROS-free regression tests for numerical bench acceptance gates.

Fixtures are synthetic degrees/seconds, not a vehicle measurement. A displayed
value may round to the limit while its unrounded measurement still fails it.
"""

import pytest

from mitt_bench import analysis as an


@pytest.mark.parametrize('direction', [-1.0, 1.0])
@pytest.mark.parametrize('error, expected', [(0.9996, True), (1.0, True), (1.0004, False)])
def test_steady_state_gate_uses_unrounded_error(direction, error, expected):
    target = direction * 10.0
    samples = [an.Sample(t=2.5, cmd=target, sp=target, meas=target - direction * error)]
    segments = [an.Segment(kind='hold', t0=0.0, t1=3.0, target=target)]

    result = an.analyze_steer(samples, segments)

    assert result['steady_state'][0]['error_deg'] == 1.0
    assert result['verdict']['steady_state_error_deg']['worst'] == 1.0
    assert result['verdict']['steady_state_error_deg']['pass'] is expected


@pytest.mark.parametrize('error, expected', [(1.4996, True), (1.5, True), (1.5004, False)])
def test_sweep_gate_uses_unrounded_rms(error, expected):
    samples = [
        an.Sample(t=0.25, cmd=0.0, sp=0.0, meas=100.0),  # Warm-up is excluded.
        an.Sample(t=1.0, cmd=10.0, sp=10.0, meas=10.0 + error),
        an.Sample(t=2.0, cmd=-10.0, sp=-10.0, meas=-10.0 - error),
    ]
    segments = [an.Segment(kind='sweep', t0=0.0, t1=3.0, target=20.0)]

    result = an.analyze_steer(samples, segments)

    assert result['sweep']['rms_error_deg'] == 1.5
    assert result['verdict']['sweep_rms_deg']['value'] == 1.5
    assert result['verdict']['sweep_rms_deg']['pass'] is expected


@pytest.mark.parametrize('rise, expected', [(0.3996, True), (0.4, True), (0.4004, False)])
def test_step_rise_gate_keeps_unrounded_threshold(rise, expected):
    samples = [
        an.Sample(t=0.0, cmd=10.0, sp=10.0, meas=0.0),
        an.Sample(t=rise, cmd=10.0, sp=10.0, meas=9.0),
        an.Sample(t=0.8, cmd=10.0, sp=10.0, meas=10.0),
    ]
    segments = [an.Segment(kind='step', t0=0.0, t1=3.0, target=10.0, start=0.0)]

    result = an.analyze_steer(samples, segments)

    assert result['verdict']['step_rise_90_s']['worst'] == 0.4
    assert result['verdict']['step_rise_90_s']['pass'] is expected


@pytest.mark.parametrize('overshoot, expected', [(0.1496, True), (0.15, True), (0.1504, False)])
def test_step_overshoot_gate_keeps_unrounded_threshold(overshoot, expected):
    samples = [
        an.Sample(t=0.0, cmd=10.0, sp=10.0, meas=0.0),
        an.Sample(t=0.2, cmd=10.0, sp=10.0, meas=9.0),
        an.Sample(t=0.5, cmd=10.0, sp=10.0, meas=10.0 * (1.0 + overshoot)),
        an.Sample(t=1.0, cmd=10.0, sp=10.0, meas=10.0),
    ]
    segments = [an.Segment(kind='step', t0=0.0, t1=3.0, target=10.0, start=0.0)]

    result = an.analyze_steer(samples, segments)

    assert result['verdict']['step_overshoot']['worst'] == 0.15
    assert result['verdict']['step_overshoot']['pass'] is expected


@pytest.mark.parametrize('setpoint, expected', [(22.5496, True), (22.55, True), (22.5504, False)])
def test_clamp_gate_keeps_unrounded_tolerance(setpoint, expected):
    samples = [an.Sample(t=2.5, cmd=30.0, sp=setpoint, meas=22.5)]
    segments = [an.Segment(kind='hold', t0=0.0, t1=3.0, target=30.0)]

    result = an.analyze_steer(samples, segments)

    assert result['clamp'][0]['setpoint_max_abs_deg'] == 22.55
    assert result['clamp'][0]['clamped'] is expected
    assert result['verdict']['clamp_at_limit']['pass'] is expected


def test_worst_hold_cannot_disappear_when_report_rounds_to_limit():
    samples = [
        an.Sample(t=2.5, cmd=5.0, sp=5.0, meas=4.7),
        an.Sample(t=6.5, cmd=10.0, sp=10.0, meas=8.9996),
    ]
    segments = [
        an.Segment(kind='hold', t0=0.0, t1=3.0, target=5.0),
        an.Segment(kind='hold', t0=4.0, t1=7.0, target=10.0),
    ]

    result = an.analyze_steer(samples, segments)

    assert result['verdict']['steady_state_error_deg']['worst'] == 1.0
    assert result['verdict']['steady_state_error_deg']['pass'] is False


def test_missing_observations_do_not_become_passing_measurements():
    segments = [
        an.Segment(kind='hold', t0=0.0, t1=3.0, target=10.0),
        an.Segment(kind='step', t0=3.0, t1=6.0, target=0.0, start=10.0),
        an.Segment(kind='hold', t0=6.0, t1=9.0, target=30.0),
        an.Segment(kind='sweep', t0=9.0, t1=12.0, target=20.0),
    ]

    result = an.analyze_steer([], segments)

    assert all(item['pass'] is None for item in result['verdict'].values())
    assert result['steady_state'][0]['error_deg'] is None
    assert result['sweep']['rms_error_deg'] is None


@pytest.mark.parametrize('missing_direction', [-1.0, 1.0])
def test_missing_left_or_right_hold_tail_makes_steady_state_gate_unknown(missing_direction):
    valid_target = -missing_direction * 5.0
    missing_target = missing_direction * 10.0
    samples = [
        an.Sample(t=2.5, cmd=valid_target, sp=valid_target, meas=valid_target - 0.3),
        # This sample exists during the second hold, but its required final
        # one-second measurement window [6, 7] has no observations.
        an.Sample(t=4.5, cmd=missing_target, sp=missing_target, meas=missing_target),
    ]
    segments = [
        an.Segment(kind='hold', t0=0.0, t1=3.0, target=valid_target),
        an.Segment(kind='hold', t0=4.0, t1=7.0, target=missing_target),
    ]

    result = an.analyze_steer(samples, segments)

    assert result['steady_state'][0]['error_deg'] == 0.3
    assert result['steady_state'][1]['error_deg'] is None
    assert result['verdict']['steady_state_error_deg']['worst'] == 0.3
    assert result['verdict']['steady_state_error_deg']['pass'] is None
