import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from ppo_eval_schedule import ThreeLapEvaluation


class ThreeLapEvaluationTests(unittest.TestCase):
    def test_evaluation_keeps_best_across_slower_runs_failures_and_restart(self):
        learner = SimpleNamespace(ppo_learner=SimpleNamespace(policy=object()),
                                  agent=SimpleNamespace(obs_stats=object()), wandb_run=Mock())
        evaluate = Mock(side_effect=[316.2, 317.5, None, 315.8])
        with tempfile.TemporaryDirectory() as directory, patch.dict(
            sys.modules, {"ppo_eval": SimpleNamespace(evaluate_three_laps=evaluate)}
        ):
            path = Path(directory) / "evaluation.json"
            learner.checkpoints_save_folder = Path(directory) / "rolling"
            files = ("PPO_POLICY.pt", "BOOK_KEEPING_VARS.json")
            for steps in (10, 40):
                checkpoint = learner.checkpoints_save_folder / str(steps)
                checkpoint.mkdir(parents=True)
                for name in files:
                    (checkpoint / name).write_text(f"{steps}: {name}")
            schedule = ThreeLapEvaluation(10, "grid", "sophy-tires", path)
            for steps in (9, 10, 10, 20, 30):
                schedule(learner, steps)
            self.assertEqual(evaluate.call_count, 3)
            evaluate.assert_called_with(learner.ppo_learner.policy, learner.agent.obs_stats, "grid", "sophy-tires")
            metrics = [call.args[0] for call in learner.wandb_run.log.call_args_list]
            self.assertEqual([row["Cumulative Timesteps"] for row in metrics], [10, 20, 30])
            self.assertEqual([row["stats/best_three_lap_time_seconds"] for row in metrics], [316.2] * 3)
            self.assertNotIn("stats/three_lap_time_seconds", metrics[-1])
            shutil.rmtree(learner.checkpoints_save_folder / "10")
            archive = Path(directory) / "best_three_lap"
            self.assertEqual({p.name for p in archive.iterdir()}, {"10"})
            for name in files:
                self.assertEqual((archive / "10" / name).read_text(), f"10: {name}")
            resumed = ThreeLapEvaluation(10, "grid", "sophy-tires", path)
            resumed(learner, 39)
            self.assertEqual(evaluate.call_count, 3)
            resumed(learner, 40)
            self.assertEqual(json.loads(path.read_text()),
                             {"steps": 40, "seconds": 315.8, "best_steps": 40, "best_seconds": 315.8})
            self.assertEqual({p.name for p in archive.iterdir()}, {"10", "40"})
            for name in files:
                self.assertEqual((archive / "40" / name).read_text(), f"40: {name}")
