"""Unit tests for T800 Pro Nav2 tour config and rl_basic velocity adapter (no ROS I/O)."""
import json
import math
from pathlib import Path

from t800_vel_adapter import DEFAULT_CONFIG, ZERO, adapt_nav2_cmd, load_nav2_tour_config


def main():
    root = Path(__file__).resolve().parents[1]
    cfg_path = root / 'config/nav2_tour_params.yaml'
    assert cfg_path.is_file(), 'Missing config/nav2_tour_params.yaml'
    cfg = load_nav2_tour_config(cfg_path)

    # 1. Static wall protection vs dynamic person agility
    assert cfg['global_costmap']['robot_radius'] >= 0.48
    assert cfg['global_costmap']['inflation_radius'] >= 0.85
    assert cfg['local_costmap']['obstacle_max_range'] <= 3.0
    assert cfg['local_costmap']['raytrace_max_range'] > cfg['local_costmap']['obstacle_max_range']

    # 2. Persistent TTS cache & male voice Ethan
    assert cfg['speech']['voice'] == 'Ethan'
    assert not str(cfg['speech']['cache_dir']).startswith('/tmp'), 'TTS cache must be persistent'
    assert cfg['speech']['blocked_prompt']

    # 3. Fallback when config file is missing
    fallback = load_nav2_tour_config(root / 'config/does_not_exist.yaml')
    assert fallback == DEFAULT_CONFIG

    # 4. Velocity adapter safety & symmetry
    assert adapt_nav2_cmd(float('nan'), 0.2, 2.0, 0.0) == ZERO
    assert adapt_nav2_cmd(0.2, float('inf'), 2.0, 0.0) == ZERO

    # In-place rotation clears rl_basic deadband symmetrically
    left_turn = adapt_nav2_cmd(0.0, 0.40, 2.0, 0.0, adapter_cfg=cfg['adapter'])
    right_turn = adapt_nav2_cmd(0.0, -0.40, 2.0, 0.0, adapter_cfg=cfg['adapter'])
    assert left_turn[0] == 0.0 and right_turn[0] == 0.0
    assert 0.52 <= left_turn[2] <= 0.62
    assert math.isclose(left_turn[2], -right_turn[2], rel_tol=1e-6)

    # Walking forward steers smoothly without deadband jump
    walk = adapt_nav2_cmd(0.50, 0.10, 3.0, 0.3, adapter_cfg=cfg['adapter'])
    assert 0.45 <= walk[0] <= 0.80
    assert 0.0 < walk[2] < 0.15

    # Early coast brake near goal absorbs 0.1Hz LPF tail
    coast = adapt_nav2_cmd(0.50, 0.0, 0.50, 0.40, adapter_cfg=cfg['adapter'])
    assert coast[0] == 0.0

    print(json.dumps({
        'success': True,
        'checks': [
            'wall_vs_person_separation',
            'persistent_tts_cache_and_ethan_voice',
            'config_fallback',
            'nan_safety',
            'symmetric_inplace_deadband',
            'smooth_walking_steer',
            'early_coast_brake',
        ],
    }))


if __name__ == '__main__':
    main()
