"""Train Humanoid-Safety tasks (walker A person-aware, calm walker) with the G1-Force-Movement stack. Run from ~/G1-Force-Movement
with its venv, e.g. via slurm/person_aware_train.sbatch. Arguments are passed to mjlab's train CLI."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import humanoid_carry_mjlab.registry  # noqa: E402,F401  (registry first: avoids a circular import)
import mjlab.tasks  # noqa: E402,F401
from mjlab.scripts.train import main  # noqa: E402

from hsafe.train import calm, compliance, person_aware, support  # noqa: E402

person_aware.register()
calm.register()
support.register()
compliance.register()

if __name__ == "__main__":
  main()
