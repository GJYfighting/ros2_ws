#!/usr/bin/env python3
"""Short SAC plumbing test against the copied Day4 ROS/Gazebo environment."""
from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import sqlite3
import sys
import time
import traceback
from typing import Any

import gymnasium as gym
import numpy as np
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
import torch

from day4_env import Day4GraspEnv


CHECK_NAMES = ("sample", "update", "save", "load", "database")


def json_default(value: object) -> object:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    return repr(value)


class FixedCenterReset(gym.Wrapper):
    """Force the existing environment's fixed-center reset option."""

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ):
        merged = dict(options or {})
        merged["fixed_center"] = True
        return self.env.reset(seed=seed, options=merged)


class SQLiteStepRecorder(BaseCallback):
    def __init__(self, connection: sqlite3.Connection, run_id: int) -> None:
        super().__init__(verbose=0)
        self.connection = connection
        self.run_id = run_id

    def _on_step(self) -> bool:
        rewards = np.asarray(self.locals["rewards"])
        dones = np.asarray(self.locals["dones"])
        info = dict(self.locals["infos"][0])
        self.connection.execute(
            """
            INSERT OR REPLACE INTO steps
              (run_id, step_index, reward, done, success, diagnostics_json)
            VALUES (?, ?, ?, ?, ?, ?)
            """,
            (
                self.run_id,
                int(self.num_timesteps),
                float(rewards[0]),
                int(bool(dones[0])),
                int(bool(info.get("success", False))),
                json.dumps(
                    info,
                    ensure_ascii=False,
                    sort_keys=True,
                    default=json_default,
                ),
            ),
        )
        self.connection.commit()
        return True


def create_schema(connection: sqlite3.Connection) -> None:
    connection.executescript(
        """
        PRAGMA foreign_keys = ON;

        CREATE TABLE IF NOT EXISTS runs (
          id INTEGER PRIMARY KEY AUTOINCREMENT,
          started_at TEXT NOT NULL,
          finished_at TEXT,
          elapsed_sec REAL,
          status TEXT NOT NULL,
          seed INTEGER NOT NULL,
          timesteps INTEGER NOT NULL DEFAULT 0,
          replay_buffer_count INTEGER NOT NULL DEFAULT 0,
          updates INTEGER NOT NULL DEFAULT 0,
          parameter_changed INTEGER NOT NULL DEFAULT 0,
          model_path TEXT NOT NULL,
          error TEXT NOT NULL DEFAULT ''
        );

        CREATE TABLE IF NOT EXISTS steps (
          run_id INTEGER NOT NULL REFERENCES runs(id),
          step_index INTEGER NOT NULL,
          reward REAL NOT NULL,
          done INTEGER NOT NULL,
          success INTEGER NOT NULL,
          diagnostics_json TEXT NOT NULL,
          PRIMARY KEY (run_id, step_index)
        );

        CREATE TABLE IF NOT EXISTS checks (
          run_id INTEGER NOT NULL REFERENCES runs(id),
          check_name TEXT NOT NULL,
          passed INTEGER NOT NULL,
          detail TEXT NOT NULL,
          PRIMARY KEY (run_id, check_name)
        );
        """
    )
    connection.commit()


def record_check(
    connection: sqlite3.Connection,
    run_id: int,
    name: str,
    passed: bool,
    detail: str,
) -> None:
    connection.execute(
        """
        INSERT OR REPLACE INTO checks (run_id, check_name, passed, detail)
        VALUES (?, ?, ?, ?)
        """,
        (run_id, name, int(passed), detail),
    )


def finite_replay_sample(sample: Any) -> bool:
    tensors = (
        sample.observations,
        sample.actions,
        sample.next_observations,
        sample.rewards,
        sample.dones,
    )
    return all(bool(torch.isfinite(value).all().item()) for value in tensors)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--timesteps", type=int, default=12)
    parser.add_argument("--seed", type=int, default=20260828)
    args = parser.parse_args()

    if args.timesteps <= 0:
        parser.error("--timesteps must be positive")

    root = Path(__file__).resolve().parent
    config_path = Path(args.config).expanduser()
    if not config_path.is_absolute():
        config_path = root / config_path
    config_path = config_path.resolve()

    results_dir = root / "results"
    models_dir = root / "models"
    runtime_dir = root / "runtime"
    for directory in (results_dir, models_dir, runtime_dir):
        directory.mkdir(parents=True, exist_ok=True)

    database_path = results_dir / "day5.db"
    model_path = models_dir / "sac_smoke.zip"
    relative_model_path = str(model_path.relative_to(root))
    started_at = datetime.now().astimezone().isoformat(timespec="seconds")
    started = time.monotonic()

    checks: dict[str, tuple[bool, str]] = {
        name: (False, "not reached") for name in CHECK_NAMES
    }
    error_text = ""
    replay_count = 0
    updates = 0
    parameter_changed = False
    actual_timesteps = 0
    environment: FixedCenterReset | None = None
    connection: sqlite3.Connection | None = None
    run_id: int | None = None

    try:
        connection = sqlite3.connect(database_path)
        create_schema(connection)
        cursor = connection.execute(
            """
            INSERT INTO runs (started_at, status, seed, model_path)
            VALUES (?, 'RUNNING', ?, ?)
            """,
            (started_at, int(args.seed), relative_model_path),
        )
        run_id = int(cursor.lastrowid)
        connection.commit()

        environment = FixedCenterReset(Day4GraspEnv(config_path))
        observation_shape = environment.observation_space.shape
        action_shape = environment.action_space.shape
        if observation_shape is None or action_shape is None:
            raise RuntimeError("SAC requires finite-dimensional Box spaces")

        batch_size = 2
        model = SAC(
            "MlpPolicy",
            environment,
            policy_kwargs={"net_arch": [64, 64]},
            buffer_size=128,
            learning_starts=2,
            batch_size=batch_size,
            train_freq=1,
            gradient_steps=1,
            seed=int(args.seed),
            device="cpu",
            verbose=1,
        )
        actor_before = [
            parameter.detach().cpu().clone()
            for parameter in model.actor.parameters()
        ]

        recorder = SQLiteStepRecorder(connection, run_id)
        model.learn(
            total_timesteps=int(args.timesteps),
            callback=recorder,
            progress_bar=False,
        )

        actual_timesteps = int(model.num_timesteps)
        if model.replay_buffer is None:
            raise RuntimeError("SAC replay buffer was not created")
        replay_count = int(model.replay_buffer.size())

        sample_ok = False
        sample_detail = f"size={replay_count}, required={batch_size}"
        if replay_count >= batch_size:
            replay_sample = model.replay_buffer.sample(batch_size)
            sample_ok = finite_replay_sample(replay_sample)
            sample_detail += f", finite={int(sample_ok)}"
        checks["sample"] = (sample_ok, sample_detail)

        updates = int(getattr(model, "_n_updates", 0))
        parameter_changed = any(
            not torch.equal(before, after.detach().cpu())
            for before, after in zip(actor_before, model.actor.parameters())
        )
        update_ok = updates > 0 and parameter_changed
        checks["update"] = (
            update_ok,
            f"updates={updates}, actor_parameter_changed={int(parameter_changed)}",
        )

        model.save(model_path)
        save_ok = model_path.is_file() and model_path.stat().st_size > 0
        checks["save"] = (
            save_ok,
            f"path={relative_model_path}, bytes="
            f"{model_path.stat().st_size if model_path.exists() else 0}",
        )

        loaded_model = SAC.load(model_path, device="cpu")
        observation, _ = environment.reset(seed=int(args.seed) + 1)
        action, _ = loaded_model.predict(observation, deterministic=True)
        action = np.asarray(action, dtype=environment.action_space.dtype)
        load_ok = (
            action.shape == action_shape
            and bool(np.isfinite(action).all())
            and environment.action_space.contains(action)
        )
        checks["load"] = (
            load_ok,
            f"observation_shape={observation_shape}, action_shape={action.shape}, "
            f"finite={int(bool(np.isfinite(action).all()))}, "
            f"in_space={int(environment.action_space.contains(action))}",
        )

    except Exception:
        error_text = traceback.format_exc()

    finally:
        if environment is not None:
            try:
                environment.close()
            except Exception:
                if not error_text:
                    error_text = traceback.format_exc()

    if connection is not None and run_id is not None:
        try:
            for name in CHECK_NAMES[:-1]:
                passed, detail = checks[name]
                record_check(connection, run_id, name, passed, detail)

            step_count = int(
                connection.execute(
                    "SELECT COUNT(*) FROM steps WHERE run_id = ?",
                    (run_id,),
                ).fetchone()[0]
            )
            integrity = str(
                connection.execute("PRAGMA integrity_check").fetchone()[0]
            )
            table_names = {
                str(row[0])
                for row in connection.execute(
                    "SELECT name FROM sqlite_master WHERE type='table'"
                )
            }
            recorded_checks = int(
                connection.execute(
                    "SELECT COUNT(*) FROM checks WHERE run_id = ?",
                    (run_id,),
                ).fetchone()[0]
            )
            database_ok = (
                integrity == "ok"
                and {"runs", "steps", "checks"}.issubset(table_names)
                and step_count == actual_timesteps
                and recorded_checks == 4
            )
            checks["database"] = (
                database_ok,
                f"integrity={integrity}, steps={step_count}/{actual_timesteps}, "
                f"prechecks={recorded_checks}/4",
            )
            record_check(
                connection,
                run_id,
                "database",
                database_ok,
                checks["database"][1],
            )

            failed = [name for name, (passed, _) in checks.items() if not passed]
            if failed and not error_text:
                error_text = "failed checks: " + ", ".join(failed)
            overall = not error_text and not failed
            connection.execute(
                """
                UPDATE runs
                SET finished_at = ?, elapsed_sec = ?, status = ?, timesteps = ?,
                    replay_buffer_count = ?, updates = ?, parameter_changed = ?,
                    error = ?
                WHERE id = ?
                """,
                (
                    datetime.now().astimezone().isoformat(timespec="seconds"),
                    time.monotonic() - started,
                    "PASS" if overall else "FAIL",
                    actual_timesteps,
                    replay_count,
                    updates,
                    int(parameter_changed),
                    error_text,
                    run_id,
                ),
            )
            connection.commit()

            final_rows = connection.execute(
                """
                SELECT check_name, passed FROM checks
                WHERE run_id = ? ORDER BY check_name
                """,
                (run_id,),
            ).fetchall()
            database_final = (
                len(final_rows) == 5
                and {str(row[0]) for row in final_rows} == set(CHECK_NAMES)
            )
            if not database_final:
                checks["database"] = (False, "final five-row query failed")
                overall = False
                record_check(
                    connection,
                    run_id,
                    "database",
                    False,
                    checks["database"][1],
                )
                connection.execute(
                    "UPDATE runs SET status='FAIL', error=? WHERE id=?",
                    ("database final verification failed", run_id),
                )
                connection.commit()
        except Exception:
            checks["database"] = (False, traceback.format_exc())
            overall = False
        finally:
            connection.close()
    else:
        overall = False

    for name, marker in (
        ("sample", "DAY5_SAC_SAMPLE"),
        ("update", "DAY5_SAC_UPDATE"),
        ("save", "DAY5_SAC_SAVE"),
        ("load", "DAY5_SAC_LOAD"),
        ("database", "DAY5_DB"),
    ):
        print(f"{marker}={'PASS' if checks[name][0] else 'FAIL'}", flush=True)
    print(f"DAY5_SAC_SMOKE={'PASS' if overall else 'FAIL'}", flush=True)

    if not overall and error_text:
        print(error_text, file=sys.stderr, flush=True)
    return 0 if overall else 2


if __name__ == "__main__":
    sys.exit(main())
