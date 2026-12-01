"""
Train (or play back) the reach policy with Isaac Lab's RSL-RL PPO.

Registers the "Dxl-Reach-v0" task from dxl_reach.py, then hands every command-line
argument to Isaac Lab's own train / play entrypoint. Run with Isaac Sim's bundled Python
from inside ~/IsaacLab (see isaac/README.md for why not isaaclab.sh):

  cd ~/IsaacLab
  ./_isaac_sim/python.sh "<project>/isaac/train_reach.py" --num_envs 1024 --max_iterations 600
  ./_isaac_sim/python.sh "<project>/isaac/train_reach.py" play --task Dxl-Reach-Play-v0 --viz kit
  ./_isaac_sim/python.sh "<project>/isaac/train_reach.py" export --checkpoint <run>/model_599.pt \
        --export_method onnx-torchscript --export_save_path "<project>/model/policy"   # -> policy.onnx

Logs and checkpoints go to ~/IsaacLab/logs/rsl_rl/dxl_reach/<timestamp>/.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import warp as wp  # noqa: E402

wp.config.enable_backward = False                 # as in Isaac Lab's train.py

import dxl_reach  # noqa: E402,F401  (registers the gym tasks)
from isaaclab_rl.entrypoints import run_export_cli, run_play_cli, run_train_cli  # noqa: E402

if __name__ == "__main__":
    args = sys.argv[1:]
    mode = "train"
    if args and args[0] in ("train", "play", "export"):
        mode, args = args[0], args[1:]
    if "--task" not in args:
        args += ["--task", "Dxl-Reach-v0" if mode == "train" else "Dxl-Reach-Play-v0"]
    args = ["--rl_library", "rsl_rl", *args]
    runner = {"train": run_train_cli, "play": run_play_cli, "export": run_export_cli}[mode]
    raise SystemExit(runner(args))
