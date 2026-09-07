#!/usr/bin/env python3
"""运行并验收Day4 Gymnasium环境。"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import sys
import time

import numpy as np
import yaml

from day4_env import Day4GraspEnv


def write_rows(
    path: Path,
    rows: list[dict[str, object]],
) -> None:
    temporary = path.with_suffix(
        path.suffix + ".tmp"
    )

    with temporary.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=list(rows[0]),
        )

        writer.writeheader()
        writer.writerows(rows)

    temporary.replace(path)


def main() -> int:
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--config",
        default="config.yaml",
    )

    parser.add_argument(
        "--episodes",
        type=int,
        default=None,
    )

    parser.add_argument(
        "--seed",
        type=int,
        default=None,
    )

    parser.add_argument(
        "--output",
        default="results/cycle_check.csv",
    )

    parser.add_argument(
        "--min-successes",
        type=int,
        default=0,
    )

    parser.add_argument(
        "--fixed-center",
        action="store_true",
        help="Use config.yaml block_reset_world with zero yaw for every episode.",
    )

    parser.add_argument(
        "--diagnostic-output",
        default="results/gripper_audit.csv",
        help="Optional single CSV containing close/lift/hold audit samples.",
    )

    args = parser.parse_args()

    config_path = (
        Path(args.config)
        .expanduser()
        .resolve()
    )

    config = yaml.safe_load(
        config_path.read_text(
            encoding="utf-8"
        )
    )

    smoke = config["day4"]["smoke"]

    episodes = int(
        smoke["episodes"]
        if args.episodes is None
        else args.episodes
    )

    base_seed = int(
        smoke["base_seed"]
        if args.seed is None
        else args.seed
    )

    gain = float(
        smoke["policy_gain"]
    )

    minimum_attempt_rate = float(
        smoke[
            "minimum_grasp_attempt_rate"
        ]
    )

    output = Path(args.output)

    if not output.is_absolute():
        output = (
            config_path.parent
            / output
        )

    output.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    diagnostic_output: Path | None = None
    if args.diagnostic_output:
        diagnostic_output = Path(args.diagnostic_output)
        if not diagnostic_output.is_absolute():
            diagnostic_output = config_path.parent / diagnostic_output
        diagnostic_output.parent.mkdir(parents=True, exist_ok=True)

    env = Day4GraspEnv(
        config_path
    )

    rows: list[
        dict[str, object]
    ] = []
    diagnostic_rows: list[dict[str, object]] = []

    try:
        print(
            "DAY4_OBSERVATION_SPACE="
            f"{env.observation_space}",
            flush=True,
        )

        print(
            "DAY4_ACTION_SPACE="
            f"{env.action_space}",
            flush=True,
        )

        if (
            env.observation_space.shape
            != (10,)
        ):
            raise RuntimeError(
                "观测空间不是10维"
            )

        if (
            env.action_space.shape
            != (4,)
        ):
            raise RuntimeError(
                "动作空间不是4维"
            )

        for episode in range(
            episodes
        ):
            episode_seed = (
                base_seed + episode
            )

            started = time.monotonic()

            observation, reset_info = (
                env.reset(
                    seed=episode_seed,
                    options={"fixed_center": args.fixed_center},
                )
            )

            if not (
                env.observation_space
                .contains(observation)
            ):
                raise RuntimeError(
                    "reset返回的观测"
                    "不在observation_space中"
                )

            episode_return = 0.0
            approach_total = 0.0
            success_total = 0.0
            drop_total = 0.0
            collision_total = 0.0

            minimum_distance = float(
                np.linalg.norm(
                    observation[:3]
                )
            )

            maximum_executed_move = 0.0

            final_info: dict[
                str,
                object,
            ] = {}

            terminated = False
            truncated = False

            while not (
                terminated
                or truncated
            ):
                yaw_error = math.atan2(
                    float(
                        observation[8]
                    ),
                    float(
                        observation[9]
                    ),
                )

                action = np.asarray(
                    [
                        gain
                        * float(
                            observation[0]
                        ),

                        gain
                        * float(
                            observation[1]
                        ),

                        gain
                        * float(
                            observation[2]
                        ),

                        gain
                        * yaw_error,
                    ],
                    dtype=np.float32,
                )

                action = np.clip(
                    action,
                    env.action_space.low,
                    env.action_space.high,
                )

                (
                    observation,
                    reward,
                    terminated,
                    truncated,
                    final_info,
                ) = env.step(action)

                episode_return += float(
                    reward
                )

                approach_total += float(
                    final_info.get(
                        "approach_reward",
                        0.0,
                    )
                )

                success_total += float(
                    final_info.get(
                        "success_reward",
                        0.0,
                    )
                )

                drop_total += float(
                    final_info.get(
                        "drop_penalty",
                        0.0,
                    )
                )

                collision_total += float(
                    final_info.get(
                        "collision_penalty",
                        0.0,
                    )
                )

                minimum_distance = min(
                    minimum_distance,
                    float(
                        final_info.get(
                            "distance_m",
                            math.inf,
                        )
                    ),
                )

                maximum_executed_move = max(
                    maximum_executed_move,
                    float(
                        final_info.get(
                            "executed_tcp_move_m",
                            0.0,
                        )
                    ),
                )

            arm_velocity = float(
                reset_info[
                    "reset_arm_max_velocity"
                ]
            )

            block_linear = float(
                reset_info[
                    "reset_block_linear_velocity"
                ]
            )

            block_angular = float(
                reset_info[
                    "reset_block_angular_velocity"
                ]
            )

            reset_ok = (
                arm_velocity
                <= float(
                    config[
                        "reset"
                    ][
                        "arm_settle_velocity_rad_sec"
                    ]
                )

                and block_linear
                <= float(
                    config[
                        "reset"
                    ][
                        "linear_speed_max_m_sec"
                    ]
                )

                and block_angular
                <= float(
                    config[
                        "reset"
                    ][
                        "angular_speed_max_rad_sec"
                    ]
                )
            )

            block_world = list(
                map(
                    float,
                    reset_info[
                        "block_world_xyz"
                    ],
                )
            )

            row = {
                "episode":
                    episode + 1,

                "seed":
                    episode_seed,

                "block_world_x":
                    block_world[0],

                "block_world_y":
                    block_world[1],

                "block_world_z":
                    block_world[2],

                "steps":
                    int(
                        final_info.get(
                            "step_count",
                            0,
                        )
                    ),

                "return":
                    episode_return,

                "approach_reward_total":
                    approach_total,

                "success_reward_total":
                    success_total,

                "drop_penalty_total":
                    drop_total,

                "collision_penalty_total":
                    collision_total,

                "minimum_distance_m":
                    minimum_distance,

                "maximum_executed_tcp_move_m":
                    maximum_executed_move,

                "grasp_attempted":
                    int(
                        bool(
                            final_info.get(
                                "grasp_attempted",
                                False,
                            )
                        )
                    ),

                "terminated":
                    int(terminated),

                "truncated":
                    int(truncated),

                "success":
                    int(
                        bool(
                            final_info.get(
                                "success",
                                False,
                            )
                        )
                    ),

                "stable_hold": int(
                    bool(final_info.get("stable_hold", False))
                ),

                "max_relative_slip_m": float(
                    final_info.get("max_relative_slip_m", 0.0)
                ),

                "reset_ok":
                    int(reset_ok),

                "reset_arm_max_velocity":
                    arm_velocity,

                "reset_block_linear_velocity":
                    block_linear,

                "reset_block_angular_velocity":
                    block_angular,

                "wall_sec":
                    time.monotonic()
                    - started,
            }

            rows.append(row)

            write_rows(
                output,
                rows,
            )

            episode_audit = env.backend.drain_gripper_audit()
            if episode_audit:
                diagnostic_rows.extend(episode_audit)
                if diagnostic_output is not None:
                    write_rows(diagnostic_output, diagnostic_rows)

            print(
                f'DAY4_EPISODE='
                f'{episode + 1:03d}/'
                f'{episodes:03d} '

                f'STEPS={row["steps"]} '

                f'RETURN='
                f'{episode_return:.4f} '

                f'ATTEMPT='
                f'{row["grasp_attempted"]} '

                f'SUCCESS='
                f'{row["success"]} '

                f'STABLE_HOLD='
                f'{row["stable_hold"]} '

                f'MAX_SLIP_M='
                f'{row["max_relative_slip_m"]:.6f} '

                f'TERMINATED='
                f'{row["terminated"]} '

                f'TRUNCATED='
                f'{row["truncated"]} '

                f'MIN_D='
                f'{minimum_distance:.5f} '

                f'RESET_OK='
                f'{row["reset_ok"]} '

                f'ARM_V='
                f'{arm_velocity:.5f} '

                f'BLOCK_V='
                f'{block_linear:.5f}',
                flush=True,
            )

        reset_pass = sum(
            int(row["reset_ok"])
            for row in rows
        )

        attempts = sum(
            int(row["grasp_attempted"])
            for row in rows
        )

        successes = sum(
            int(row["success"])
            for row in rows
        )

        stable_holds = sum(
            int(row["stable_hold"])
            for row in rows
        )

        required_attempts = math.ceil(
            episodes
            * minimum_attempt_rate
        )

        passed = (
            len(rows) == episodes

            and reset_pass
            == episodes

            and attempts
            >= required_attempts

            and successes
            >= int(args.min_successes)

            and all(
                not int(row["success"])
                or (
                    int(row["stable_hold"])
                    and float(row["max_relative_slip_m"])
                    <= float(config["verification"]["maximum_relative_slip_m"])
                )
                for row in rows
            )
        )

        print(
            f'DAY4_RUN='
            f'{"PASS" if passed else "FAIL"} '

            f'COMPLETED={len(rows)} '

            f'RESET_OK={reset_pass} '

            f'ATTEMPTS='
            f'{attempts}/'
            f'{required_attempts} '

            f'SUCCESS='
            f'{successes}/'
            f'{args.min_successes} '

            f'STABLE_HOLD={stable_holds} '

            f'CSV={output}',
            flush=True,
        )

        return 0 if passed else 2

    finally:
        env.close()


if __name__ == "__main__":
    sys.exit(main())
