"""
Export a trained reach policy (RSL-RL checkpoint) to a small .npz of NumPy weights that
isaac/run_policy.py evaluates directly, so running the policy on the robot needs neither
PyTorch nor ONNX. (Isaac Lab's own exporter needs the optional 'leapp' package.)

The actor is the MLP from dxl_reach.DxlReachPPORunnerCfg: 24 -> 64 -> ELU -> 64 -> ELU -> 5,
no observation normalisation; the deployed action is the mean (no exploration noise).

  cd ~/IsaacLab
  ./_isaac_sim/python.sh "<project>/isaac/export_policy.py" logs/rsl_rl/dxl_reach/<run>/model_599.pt \
      "<project>/model/reach_policy.npz"
"""
import sys

import numpy as np
import torch

ckpt, out = sys.argv[1], sys.argv[2]
sd = torch.load(ckpt, map_location="cpu", weights_only=False)["actor_state_dict"]
# mlp.0 / mlp.2 / mlp.4 are the Linear layers (mlp.1 / mlp.3 are the ELU activations)
weights = {f"{name}_{kind}": sd[f"mlp.{idx}.{kind}"].numpy()
           for name, idx in (("l0", 0), ("l1", 2), ("l2", 4)) for kind in ("weight", "bias")}
np.savez(out, **weights)

# self-check: the NumPy forward pass must match PyTorch's on random observations
x = torch.randn(32, sd["mlp.0.weight"].shape[1])
mlp = torch.nn.Sequential(torch.nn.Linear(24, 64), torch.nn.ELU(), torch.nn.Linear(64, 64), torch.nn.ELU(),
                          torch.nn.Linear(64, 5))
mlp.load_state_dict({k[len("mlp."):]: v for k, v in sd.items() if k.startswith("mlp.")})
elu = lambda z: np.where(z > 0, z, np.expm1(z))
h = x.numpy()
h = elu(h @ weights["l0_weight"].T + weights["l0_bias"])
h = elu(h @ weights["l1_weight"].T + weights["l1_bias"])
h = h @ weights["l2_weight"].T + weights["l2_bias"]
err = np.abs(h - mlp(x).detach().numpy()).max()
print(f"wrote {out}; NumPy vs PyTorch max difference {err:.2e}")
assert err < 1e-5
