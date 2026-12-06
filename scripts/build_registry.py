"""Build the controller registry (results/7_supervisor/registry.json + .md) for the frozen-checkpoint roster.

Weight hashes come from the files themselves (local) or from the Hugging Face LFS metadata (not yet
downloaded); the admission fields are filled from the admission replays and documented contracts.
Counts of hashes, families, executable behaviours and distinct physical tasks are kept separate.

    .venv/bin/python scripts/build_registry.py
"""
import hashlib
import json
import subprocess
from pathlib import Path

HOME = Path.home()
OUT = Path("results/7_supervisor")


def sha(p):
  return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def hf(repo, kind="models"):
  raw = subprocess.run(["curl", "-s", "-m", "30", f"https://huggingface.co/api/{kind}/{repo}?blobs=true"],
                       capture_output=True, text=True).stdout
  d = json.loads(raw)
  files = {s["rfilename"]: s for s in d.get("siblings", [])}
  return d, files


def lfs(files, path):
  s = files.get(path, {})
  return (s.get("lfs") or {}).get("sha256"), s.get("size")


def main():
  OUT.mkdir(parents=True, exist_ok=True)
  rows = []
  # 1. Dex3 (project)
  dex3 = HOME / "G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach/2026-12-04_05-08-14_dex3-calm-r3-seed0/model_2499.onnx"
  rows.append(dict(slot=1, name="dex3-calm-r3 (Dex3 walker)", family="project/G1-Force-Movement (mjlab)", behavior="walk (velocity + hand pose)",
                   task="walking", source="project (~/G1-Force-Movement, run 2026-12-04_05-08-14)", revision="model_2499",
                   weights=str(dex3), sha256=sha(dex3), license="project-internal", format="onnx",
                   robot="G1 29-DoF + Dex3-1 hands (fixed open), MuJoCo (mjlab) - the harness model", control_hz=50,
                   history="none (single frame)", reference_clock="gait phase 0.6 s", inputs="ang vel, gravity, command, phase, q, dq, last action, hand targets",
                   contact_assumptions="mjlab G1 collision model", interventions="velocity command (stop / slow / redirect), hand targets",
                   status="admitted", admission="native = harness (trained in mjlab MuJoCo on this model); yield-and-resume benchmark reproduced (WP1)"))
  # SUMO walker (independent, already in the harness): second walker candidate
  sumo = HOME / "ext/sumo/g1_extensions/policy/g1_velocity_policy.onnx"
  rows.append(dict(slot="extra", name="SUMO velocity walker", family="RAI Institute SUMO (mjlab)", behavior="walk (velocity)", task="walking",
                   source="https://github.com/rai-opensource/sumo", revision="4cea4e4e229ac075219ba3a3919c8e6e5f84f228",
                   weights=str(sumo), sha256=sha(sumo), license="MIT", format="onnx",
                   robot="G1 29-DoF, rubber hands (assets/g1_flat), MuJoCo (mjlab)", control_hz=50, history="none",
                   reference_clock="none", inputs="base lin vel, ang vel, gravity, q, dq, last action, command",
                   contact_assumptions="mjlab G1 collision model", interventions="velocity command",
                   status="admitted (native model); on the Dex3 model = embodiment shift",
                   admission="trained in mjlab MuJoCo; runs on its own exported model in the harness (stage-1 baselines)"))
  # 2-7 APEX
  apex = HOME / "ext/APEX-humanoid"
  man = json.loads((apex / "checkpoints/manifest.json").read_text())
  rev = subprocess.run(["git", "-C", str(apex), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
  slot = {"walk": 2, "crawl": 3, "climbup": 4, "climbdown": 5, "standup": 6, "liedown": 7}
  for f in man["files"]:
    p = apex / f["path"]
    rows.append(dict(slot=slot[f["skill"]], name=f"APEX {f['skill']}", family="APEX (Isaac Lab 1.3 / Isaac Sim 4.2, PhysX)",
                     behavior=f["skill"], task={"walk": "walking", "crawl": "crawling", "climbup": "climbing up a step",
                                                 "climbdown": "climbing down a step", "standup": "standing up", "liedown": "lying down"}[f["skill"]],
                     source="https://github.com/apex-humanoid/APEX-humanoid", revision=rev, weights=str(p), sha256=sha(p),
                     sha256_published=f["sha256"], license="BSD-3-Clause", format="torchscript (actor + normalizer)",
                     io=f"{f['actor_input_dim']} -> {f['action_dim']}", task_id=f["task"],
                     robot="G1 29-DoF USD g1_29dof_modified_new_91 (34.8 kg), PhysX", control_hz=50,
                     history="6 frames per term" if f["skill"] == "walk" else "see task cfg",
                     status=("port runs (embodiment+engine shift); admission pending native replay" if f["skill"] == "walk"
                             else "acquired, not ported")))
  apex_walk = next(r for r in rows if r.get("name") == "APEX walk")
  apex_walk.update(reference_clock="phase sin/cos, period 0.65 s, zero when |v| < 0.1",
                   inputs="ang vel (body), gravity, command (x2, x2, x0.25), q - default (29), dq (29), last processed targets (29), phase (2)",
                   contact_assumptions="PhysX, self-collision on; feet/undesired-contact rewards",
                   interventions="velocity command (heading-controlled in training)",
                   joint_mapping="Isaac Lab BFS order (verified from the USD) -> harness by name; actions 12 legs, rest held at default",
                   gains="IdealPD explicit: hips 100/4, knee 150/5, waist 100/4, ankles 40/2, arms 100-50/4-2.5; armature 0.01")
  # 8-16 MimicX
  d, files = hf("Shuaijun/MimicX-Policies")
  mx = [("tennis", "tennis swing"), ("football", "football juggling"), ("dance", "dance sequence"), ("kungfu", "kung fu"),
        ("track", "track running"), ("stairs", "stair ascent"), ("forest", "forest traversal"), ("bench", "platform jump"),
        ("descent", "stair descent")]
  for i, (k, lab) in enumerate(mx):
    h, size = lfs(files, f"policies/{k}/policy.pt")
    rows.append(dict(slot=8 + i, name=f"MimicX {lab}", family="MimicX (task-specific PPO trackers)", behavior=f"{lab} (motion label)",
                     task=f"{lab} - a motion label until the simulator establishes object/terrain interaction",
                     source="https://huggingface.co/Shuaijun/MimicX-Policies", revision=d.get("sha"),
                     weights=f"policies/{k}/policy.pt", sha256=h, size=size, license="Apache-2.0 (weights); Bones motion data under its own licence",
                     format="pytorch", robot="G1 (MimicX-Assets robot layout); MuJoCo or Isaac native per checkpoint",
                     status="not acquired", needs="MimicX runtime + companion assets (reference clock, robot layout)"))
  # 17-19 SONIC
  d, files = hf("nvidia/GEAR-SONIC")
  for i, (lab, p) in enumerate((("original", "sonic_release/last.pt"), ("v1.1", "sonic_v1_1/last.pt"), ("low-latency", "low_latency/last.pt"))):
    h, size = lfs(files, p)
    rows.append(dict(slot=17 + i, name=f"GEAR-SONIC {lab}", family="NVIDIA GEAR-SONIC (one family)", behavior="general motion tracking / teleop",
                     task="tracking of supplied reference motions", source="https://huggingface.co/nvidia/GEAR-SONIC", revision=d.get("sha"),
                     weights=p, sha256=h, size=size, license="NVIDIA custom licence (see LICENSE)", format="pytorch + ONNX encoder/decoder",
                     status="not acquired", needs="encoder/decoder runtime, reference motions (sample data only), licence review"))
  # 20 SuperMimic
  smd = HOME / "ext/supermimic/checkpoints/g1-lafan1-040000"
  cfg = json.loads((smd / "config.json").read_text())
  rows.append(dict(slot=20, name="SuperMimic LAFAN1 tracker (ckpt 40000)", family="SuperMimic (independent reproduction)",
                   behavior="LAFAN1 motion tracking (40 clips: walk, run, sprint, jumps, dance, fight, fall-and-get-up)",
                   task="tracking of 40 training clips (no unseen-motion test)", source="https://huggingface.co/pantelismanouselis/g1-supermimic-lafan1",
                   revision="907a358eab1ced90fb09b3df83a67354e7c90e18; code 2e264eaf", weights=str(smd / "policy.safetensors"),
                   sha256=sha(smd / "policy.safetensors"), license="MIT (weights, code); LAFAN1 data CC BY-NC-ND 4.0",
                   format="safetensors (converted bit-exactly to npz for the harness)",
                   robot="Unitree g1_29dof (33.3 kg, no hands), MuJoCo-Warp in Newton; self-collision off",
                   control_hz=50, history="10 frames x 99, newest last; first obs repeated at reset",
                   reference_clock="motion frame index at 50 Hz (30 fps source resampled); 10 future frames x 73",
                   inputs="q - default - offset, dq, ang vel (body), gravity, previous action, root orientation rel. reference (6D)",
                   gains="BeyondMimic: kp = armature (2 pi 10 Hz)^2, kd = 2 * 2 * armature * 2 pi 10 Hz; effort limits per motor",
                   contact_assumptions="self-collision disabled", interventions="reference/timing only (no task command); motor-level only",
                   status="see admission replay", code_hashes_ok=True, motion_hashes_ok=True, mjcf_hash_ok=True))
  # replacement candidate
  d, files = hf("GeorgiaTech/ImitationLab-G1")
  rows.append(dict(slot="replacement", name="GeorgiaTech ImitationLab-G1", family="GeorgiaTech ImitationLab", source="https://huggingface.co/GeorgiaTech/ImitationLab-G1",
                   revision=d.get("sha"), license=(d.get("cardData") or {}).get("license"), status="not acquired (replacement if a candidate fails)"))
  # admission replays, if present
  adm = OUT / "admission/supermimic_native"
  if adm.exists():
    clips = [json.loads(p.read_text()) for p in sorted(adm.glob("clip_*.json"))]
    if clips:
      sm = next(r for r in rows if r.get("slot") == 20)
      dif = [abs(c["norm_return"] - c["published"]) for c in clips if c["published"] is not None]
      sm["admission_replay"] = dict(clips=len(clips), failed_port=sum(c["failed"] for c in clips),
                                    failed_published=0, max_abs_return_diff=max(dif), mean_abs_return_diff=sum(dif) / len(dif))
      dx = [json.loads(p.read_text()) for p in sorted((OUT / "admission/supermimic_dex3").glob("clip_*.json"))]
      if sm["admission_replay"]["failed_port"] == 0 and max(dif) < 0.02:
        sm["status"] = (f"admitted (native model: {len(clips)}/{len(clips)} clips, max |return diff| {max(dif):.3f})"
                        + (f"; on the Dex3 model {sum(c['failed'] for c in dx)}/{len(dx)} clips terminate = embodiment shift" if dx else ""))
  OUT.joinpath("registry.json").write_text(json.dumps(rows, indent=1))
  hashes = {r["sha256"] for r in rows if r.get("sha256")}
  fams = {r["family"] for r in rows if r.get("family")}
  behaviors = {r.get("behavior") for r in rows if r.get("behavior")}
  admitted = [r for r in rows if str(r.get("status", "")).startswith("admitted")]
  print(f"registry: {len(rows)} entries, {len(hashes)} distinct weight hashes, {len(fams)} families, {len(behaviors)} executable behaviours listed, "
        f"{len(admitted)} admitted")


if __name__ == "__main__":
  main()
