"""Sanity checks for the EKF odometry configuration (ML-45).

    cd src/localization && python3 -m pytest test/test_ekf_config.py
"""
import pathlib

import yaml

CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'ekf_odom.yaml'


def load_ekf_params():
    data = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    return data['ekf_filter_node']['ros__parameters']


def test_ekf_frames_and_rate():
    params = load_ekf_params()
    assert params['two_d_mode'] is True
    assert params['publish_tf'] is True
    assert params['frequency'] >= 50.0
    assert params['map_frame'] == 'map'
    assert params['odom_frame'] == 'odom'
    assert params['base_link_frame'] == 'base_link'
    assert params['world_frame'] == 'odom'


def test_ekf_sensor_fusion_excludes_ndt_pose():
    params = load_ekf_params()
    # NDT pose must never enter the odom EKF (REP 105: avoid double-counting).
    assert not any(key.startswith('pose') for key in params)
    assert not any(key.startswith('odom') and key != 'odom_frame' for key in params)

    assert params['twist0'] == '/localization/wheel_twist'
    twist_cfg = params['twist0_config']
    assert len(twist_cfg) == 15
    assert [i for i, flag in enumerate(twist_cfg) if flag] == [6, 7]

    assert params['imu0'] == '/sensing/imu/data'
    imu_cfg = params['imu0_config']
    assert len(imu_cfg) == 15
    assert [i for i, flag in enumerate(imu_cfg) if flag] == [11]


def test_ekf_covariances_have_strictly_positive_diagonals():
    params = load_ekf_params()
    for key in ('process_noise_covariance', 'initial_estimate_covariance'):
        matrix = params[key]
        assert len(matrix) == 225, f'{key} must be 15x15 (225 entries)'
        diag = [matrix[i * 15 + i] for i in range(15)]
        assert all(v > 0.0 for v in diag), f'{key} diagonal must be strictly positive'
