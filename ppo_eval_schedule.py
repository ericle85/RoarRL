import json
import time
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory


def archive_best_policy(source, archive, steps):
    destination = archive / str(steps)
    names = ("PPO_POLICY.pt", "BOOK_KEEPING_VARS.json")
    if all((destination / name).is_file() for name in names):
        return destination
    archive.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=archive) as directory:
        staging = Path(directory) / str(steps)
        staging.mkdir()
        for name in names:
            copyfile(source / name, staging / name)
        staging.replace(destination)
    return destination


class ThreeLapEvaluation:
    step_metric = "stats/three_lap_eval_steps"
    time_metric = "stats/three_lap_time_seconds"
    best_metric = "stats/best_three_lap_time_seconds"

    def __init__(self, interval, action_table, features, path=Path("three_lap_eval.json")):
        self.interval, self.action_table, self.features, self.path = interval, action_table, features, path
        self.history = json.loads(path.read_text()) if path.exists() else {}

    def define_metrics(self, wandb_run):
        if wandb_run is not None:
            wandb_run.define_metric(self.step_metric)
            for metric in (self.time_metric, self.best_metric):
                wandb_run.define_metric(metric, step_metric=self.step_metric)

    def __call__(self, learner, steps):
        if steps - self.history.get("steps", 0) < self.interval:
            return
        from ppo_eval import evaluate_three_laps

        start = time.perf_counter()
        seconds = evaluate_three_laps(learner.ppo_learner.policy, learner.agent.obs_stats,
                                      self.action_table, self.features)
        best = self.history.get("best_seconds")
        if seconds is not None and (best is None or seconds < best):
            source = Path(learner.checkpoints_save_folder) / str(steps)
            archive_best_policy(source, self.path.parent / "best_three_lap", steps)
            self.history.update(best_seconds=seconds, best_steps=steps)
        self.history.update(steps=steps, seconds=seconds)
        temporary = self.path.with_suffix(".tmp")
        temporary.write_text(json.dumps(self.history))
        temporary.replace(self.path)
        metrics = {"Cumulative Timesteps": steps, self.step_metric: steps,
                   "stats/three_lap_eval_finished": int(seconds is not None),
                   "stats/three_lap_eval_wall_seconds": time.perf_counter() - start}
        if seconds is not None:
            metrics[self.time_metric] = seconds
        if "best_seconds" in self.history:
            metrics[self.best_metric] = self.history["best_seconds"]
        print(f"RoarSim three-lap eval at {steps}: {seconds if seconds is not None else 'DNF'}; "
              f"best: {self.history.get('best_seconds')}", flush=True)
        if learner.wandb_run is not None:
            learner.wandb_run.log(metrics)
