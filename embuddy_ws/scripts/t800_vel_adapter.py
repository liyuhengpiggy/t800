"""T800 Pro Nav2 tour configuration loader and rl_basic velocity adapter.

Zero ROS2 runtime dependencies so it can be imported cleanly in unit tests
and shared across nav2_live_executor.py and tour_guide_gestures.py.
"""
import copy
import math
from pathlib import Path

import yaml

ZERO = (0.0, 0.0, 0.0)

DEFAULT_CONFIG = {
    'global_costmap': {
        'robot_radius': 0.48,
        'inflation_radius': 0.85,
        'cost_scaling_factor': 2.5,
    },
    'local_costmap': {
        'robot_radius': 0.42,
        'inflation_radius': 0.58,
        'cost_scaling_factor': 4.5,
        'width': 6,
        'height': 6,
        'obstacle_max_range': 2.8,
        'raytrace_max_range': 3.5,
        'min_obstacle_height': 0.40,
        'max_obstacle_height': 2.0,
    },
    'controller': {
        'desired_linear_vel': 0.52,
        'lookahead_dist': 0.90,
        'min_lookahead_dist': 0.70,
        'max_lookahead_dist': 1.40,
        'lookahead_time': 1.5,
        'rotate_to_heading_angular_vel': 0.44,
        'rotate_to_heading_min_angle': 1.00,
        'min_approach_linear_velocity': 0.20,
        'cost_scaling_dist': 0.55,
        'cost_scaling_gain': 0.80,
        'max_allowed_time_to_collision_up_to_carrot': 0.70,
        'movement_time_allowance': 10.0,
    },
    'adapter': {
        'coast_lead': 0.65,
        'min_cmd_x': 0.45,
        'max_cmd_x': 0.80,
        'walk_max_cmd_z': 0.42,
        'walk_wz_gain': 0.90,
        'turn_min_cmd_z': 0.52,
        'turn_max_cmd_z': 0.62,
    },
    'speech': {
        'voice': 'Ethan',
        'cache_dir': '/home/ubuntu/embuddy_ws/data/tts_cache',
        'blocked_prompt': '不好意思，请稍微让一下，谢谢。',
        'blocked_prompt_after_sec': 3.5,
        'blocked_prompt_cooldown_sec': 8.0,
        'min_wall_clearance_warn_m': 1.10,
    },
}


def _deep_merge(base, override):
    out = copy.deepcopy(base)
    if not isinstance(override, dict):
        return out
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        elif v is not None:
            out[k] = v
    return out


def load_nav2_tour_config(path=None):
    """Load config/nav2_tour_params.yaml with safe fallback to DEFAULT_CONFIG."""
    cfg_path = Path(path) if path else Path(__file__).resolve().parents[1] / 'config/nav2_tour_params.yaml'
    if not cfg_path.is_file():
        return copy.deepcopy(DEFAULT_CONFIG)
    try:
        raw = yaml.safe_load(cfg_path.read_text(encoding='utf-8')) or {}
    except Exception:
        return copy.deepcopy(DEFAULT_CONFIG)
    return _deep_merge(DEFAULT_CONFIG, raw)


def adapt_nav2_cmd(vx, wz, dist_to_goal, measured_linear, coast_lead=None, adapter_cfg=None):
    """Map Nav2 RPP SI velocity (vx, wz) into T800 Pro rl_basic input space.

    - Walking forward (vx > 0.04): gait is active, smooth proportional steering.
    - Rotating in place (vx <= 0.04): clears rl_basic stepping deadband (~0.50).
    - Early coasting: zeroes vx within coast_lead when moving to absorb 0.1Hz LPF tail.
    """
    if not (math.isfinite(vx) and math.isfinite(wz)):
        return ZERO
    cfg = adapter_cfg or DEFAULT_CONFIG['adapter']
    lead = float(cfg['coast_lead'] if coast_lead is None else coast_lead)
    min_x = float(cfg['min_cmd_x'])
    max_x = float(cfg['max_cmd_x'])
    walk_max_z = float(cfg['walk_max_cmd_z'])
    walk_gain = float(cfg['walk_wz_gain'])
    turn_min_z = float(cfg['turn_min_cmd_z'])
    turn_max_z = float(cfg['turn_max_cmd_z'])

    if dist_to_goal <= lead and measured_linear > 0.12:
        cmd_x = 0.0
    elif vx > 0.04:
        cmd_x = min(max_x, min_x + (min(vx, 0.55) / 0.55) * (max_x - min_x))
    else:
        cmd_x = 0.0

    if abs(wz) > 0.03:
        if cmd_x > 0.0:
            mag = min(walk_max_z, abs(wz) * walk_gain)
        else:
            mag = min(turn_max_z, turn_min_z + (min(abs(wz), 0.45) / 0.45) * (turn_max_z - turn_min_z))
        cmd_z = math.copysign(mag, wz)
    else:
        cmd_z = 0.0
    return (float(cmd_x), 0.0, float(cmd_z))
