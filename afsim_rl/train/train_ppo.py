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
from stable_baselines3.common.vec_env import SubprocVecEnv

from afsim_rl.train.make_env import make_env, prepare_scenario


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Train MaskablePPO on the AFSIM 1v1 environment")
    parser.add_argument("--opponent", default="l1", choices=["l0", "l1", "l2"])
    parser.add_argument("--n-envs", type=int, default=2)
    parser.add_argument("--total-steps", type=int, default=2048)
    parser.add_argument("--max-steps", type=int, default=120)
    parser.add_argument("--n-steps", type=int, default=128)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--resume", default="", help="从已有模型继续训练")
    parser.add_argument("--out", default="workspace/m2/ppo_l1")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.n_envs <= 0:
        raise ValueError("--n-envs must be positive")

    scenario = prepare_scenario(args.opponent)
    env_fns = [make_env(scenario, args.max_steps, args.seed + worker) for worker in range(args.n_envs)]
    vec_env = SubprocVecEnv(env_fns)
    try:
        if args.resume:
            model = MaskablePPO.load(args.resume, env=vec_env, device="cpu")
        else:
            model = MaskablePPO(
                "MlpPolicy",
                vec_env,
                verbose=1,
                seed=args.seed,
                n_steps=max(16, args.n_steps),
                batch_size=min(64, max(16, args.n_steps * args.n_envs)),
                gamma=0.99,
                ent_coef=0.01,
                device="cpu",
            )
        model.learn(total_timesteps=args.total_steps)
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        model.save(str(out))
        print(f"saved model: {out}.zip")
        print(f"scenario: {scenario}")
    finally:
        vec_env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
