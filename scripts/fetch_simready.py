import sys
from pathlib import Path

from huggingface_hub import snapshot_download

ROOT = Path(__file__).resolve().parents[4]
names = Path(__file__).resolve().parents[1].joinpath("configs/simready_assets.txt").read_text().split()
snapshot_download(
    repo_id="nvidia/simready-assets",
    repo_type="dataset",
    local_dir=ROOT / "Assets" / "simready",
    allow_patterns=[f"{n}/*" for n in names] + [f"{n}/**" for n in names],
    ignore_patterns=["*instances_mujoco.usda", "*instances_newton.usda"],
    max_workers=8,
)
print("done", len(names), "assets ->", ROOT / "Assets" / "simready", file=sys.stderr)
