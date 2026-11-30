"""M2 训练入口：MaskablePPO + SubprocVecEnv 训练 1v1 空战策略。

用法示例::

    .\\.venv\\Scripts\\python.exe -m afsim_rl.train.train_ppo --opponent l1 --n-envs 2 --total-steps 2048

每个 worker 从固定种子启动，端口由环境自身 ``bind(0)`` 分配；场景变体由
``prepare_scenario`` 写入 ``workspace/scenarios/``。
"""

from __future__ import annotations

import argparse
from pathlib import Path

from sb3_contrib import MaskablePPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.utils import get_schedule_fn
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from afsim_rl.scenario import SUPPORTED_INIT_PROFILES
from afsim_rl.train.make_env import DEFAULT_INIT_PROFILE, make_env, prepare_scenario


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Train MaskablePPO on the AFSIM 1v1 environment")
    parser.add_argument("--opponent", default="l1", choices=["l0", "l1", "l2"])
    parser.add_argument("--n-envs", type=int, default=2)
    parser.add_argument("--total-steps", type=int, default=2048)
    parser.add_argument("--max-steps", type=int, default=300)
    parser.add_argument("--n-steps", type=int, default=128)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    parser.add_argument("--ent-coef", type=float, default=0.01)
    parser.add_argument("--checkpoint-every", type=int, default=0, help="每 N 个环境步保存检查点；0 表示关闭")
    parser.add_argument("--resume", default="", help="从已有模型继续训练")
    parser.add_argument(
        "--init-profile",
        default=DEFAULT_INIT_PROFILE,
        choices=list(SUPPORTED_INIT_PROFILES),
        help="初始态势采样档位：design=按 seed 随机化（默认），fixed=模板固定开局",
    )
    parser.add_argument("--out", default="workspace/m2/ppo_l1")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.n_envs <= 0:
        raise ValueError("--n-envs must be positive")
    if args.learning_rate <= 0.0:
        raise ValueError("--learning-rate must be positive")
    if args.ent_coef < 0.0:
        raise ValueError("--ent-coef must be non-negative")

    scenario = prepare_scenario(args.opponent)
    env_fns = [
        make_env(scenario, args.max_steps, args.seed + worker, args.init_profile) for worker in range(args.n_envs)
    ]
    vec_env = VecMonitor(SubprocVecEnv(env_fns))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    try:
        if args.resume:
            model = MaskablePPO.load(args.resume, env=vec_env, device="cpu")
            # 续训必须显式覆盖保存模型中的优化超参数，避免课程切换时以过大学习率
            # 灾难性遗忘已经通过验证的安全策略。
            model.learning_rate = args.learning_rate
            model.lr_schedule = get_schedule_fn(args.learning_rate)
            for param_group in model.policy.optimizer.param_groups:
                param_group["lr"] = args.learning_rate
            model.ent_coef = args.ent_coef
        else:
            model = MaskablePPO(
                "MlpPolicy",
                vec_env,
                verbose=1,
                seed=args.seed,
                n_steps=max(16, args.n_steps),
                batch_size=min(64, max(16, args.n_steps * args.n_envs)),
                gamma=0.99,
                learning_rate=args.learning_rate,
                ent_coef=args.ent_coef,
                device="cpu",
            )
        callback = None
        if args.checkpoint_every > 0:
            callback = CheckpointCallback(
                save_freq=max(1, args.checkpoint_every // args.n_envs),
                save_path=str(out.parent),
                name_prefix=f"{out.name}_checkpoint",
            )
        model.learn(total_timesteps=args.total_steps, callback=callback)
        model.save(str(out))
        print(f"saved model: {out}.zip")
        print(f"scenario: {scenario}")
        print(f"init_profile: {args.init_profile}")
    finally:
        vec_env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
