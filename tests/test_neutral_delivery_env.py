from pathlib import Path

import numpy as np
import pytest
from gymnasium.error import ResetNeeded
from gymnasium.utils.env_checker import check_env

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
)
from tools.check_neutral_delivery import verify_trajectory


pytestmark = pytest.mark.skipif(
    not (DEFAULT_MISSION.is_file() and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()),
    reason="AFSIM SDK mission and the neutral delivery Release plugin are required",
)


def test_fixed_trajectory_runs_in_afsim(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as env:
        report = verify_trajectory(env, seed=42)
    assert report["passed"], report["checks"]
    assert len(set(report["run_directories"])) == 3
    for directory in map(Path, report["run_directories"]):
        assert (directory / "mission.stderr.log").stat().st_size == 0


def test_gymnasium_api(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as env:
        check_env(env, skip_render_check=True)


def test_time_limit_requires_a_fresh_reset(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path, max_steps=2) as env:
        with pytest.raises(ResetNeeded):
            env.step(DeliveryAction.CONTINUE)
        initial_obs, initial_info = env.reset(seed=0)
        with pytest.raises(ValueError, match="Invalid delivery action"):
            env.step(999)
        observation, reward, terminated, truncated, info = env.step(DeliveryAction.HOLD)
        assert observation[1] == 0
        assert observation[4] == 0
        assert (reward, terminated, truncated, info["simulation_seconds"]) == (0.0, False, False, 1.0)
        _, reward, terminated, truncated, info = env.step(DeliveryAction.CONTINUE)
        assert (reward, terminated, truncated, info["simulation_seconds"]) == (-1.0, False, True, 2.0)
        assert not info["delivery_complete"]
        with pytest.raises(ResetNeeded):
            env.step(DeliveryAction.CONTINUE)
        next_obs, next_info = env.reset(seed=0)
        np.testing.assert_array_equal(next_obs, initial_obs)
        assert next_info == initial_info
