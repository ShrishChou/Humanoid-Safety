# Compliance first: a humanoid that reacts to forces like a controlled spring–damper

Status: plan, 2026-12-04. It replaces the Phase 2/3 formulation in `SAFE_CONTROL_SYSTEM.md`; that formulation's runs are invalid (see `results/5_safe_control_system/phase2_support_recovery/README.md`).

## What was wrong with the formulation

Phases 2 and 3 framed the problem as **recovery**: survive a push, get back on task, and collect a bonus for touching an object. Under that objective:

- the best response is to stiffen up and step, as fast as necessary;
- objects are optional extras;
- when the penalties pile up, falling is cheapest.

That is the erratic "stay up at all costs" behaviour we set out to remove.

**Compliance** is a different target. The robot should *move with* a force in a prescribed, controlled way, like a mass–spring–damper:

- a short shove gives a small, smooth displacement and a smooth return;
- a steady push gives a steady give, proportional to the force, or walking with the force when stiffness is low;
- when the give runs into a wall or desk, the contact becomes part of the compliant response: the robot leans into it softly and the support carries the load.

Using objects then falls out of compliance. It is not a separate skill the policy may or may not bother with.

## Formulation (FACET-style impedance reference, extended to a humanoid)

**1. Commanded impedance.**

- The policy receives, as part of its command, desired stiffness and damping for the torso/CoM (horizontal) and for each hand: `K_torso, D_torso, K_hand, D_hand`.
- These are sampled per episode in training and set by the operator in deployment.
- K → 0 means admittance: walk with the force.

**2. Reference model.**

- In simulation, a virtual mass–spring–damper per point is driven by the true external wrench: `M x_ref'' + D x_ref' + K x_ref = F_ext`.
- `x_ref` is the offset from where the task (velocity command, hand target) would put the point.

**3. Reward = compliance.**

- Track `x_ref` and `x_ref'`: torso offset relative to the commanded path, hand offset relative to the hand target.
- Plus smoothness (calm-r3 levels) and low peak contact forces.
- Plus the existing task terms, which stay active and make the robot follow the task when nothing pushes it.
- An alive bonus keeps per-step reward positive. A fall is a hard failure (large penalty), so ending an episode is never the cheap option.

**4. Force input.**

- Privileged true force first. Then the Phase 1 fused estimate: observer v2 plus the learned classifier.
- This is where Phase 1 plugs in. Without force sensing the policy cannot separate a push from its own motion.

**5. Disturbances.** Instantaneous (impulses) and sustained (ramps, holds, slowly turning directions) on the torso and on the hands, while walking, standing and reaching.

## Objects enter through the compliance target

- Walls and desks are placed in the direction the robot is pushed, at 0.3–1.0 m, so following the reference makes contact unavoidable.
- The reference model clips at the support. Once the body or hands meet a surface, the reference stops there (the support is part of the environment's compliance).
- Reward terms for contact:
  - low impact force when touching (hands and forearms preferred, never head or torso);
  - a still, supported equilibrium while the force persists;
  - a smooth return when it ends.
- Movable objects with support capacity come next (wall vs box): the object must not move, and must not be pushed into a person.

## Order of work (each step: metrics plus videos)

| step | what | pass criterion |
|---|---|---|
| C0 | Fix the reward balance in the existing environment (alive bonus, termination cost) as a sanity run. | Episodes last the full 20 s; no learned falling. |
| C1 | Compliance on open floor: torso and hand forces, impulse plus sustained, commanded K/D, privileged force. | Torso and hand offsets follow the reference (error ≤ 30% of peak offset); peak joint rates at or below calm-r3; no falls up to the tested force. |
| C2 | Walls and desks in the yield path. | Contact by hands/forearms with peak force well below the no-reference baseline; a stable supported lean; smooth return. |
| C3 | Movable objects with support capacity; person behind. | Leans on a wall or desk; does not load a box or caster chair past its capacity; no person contact. |
| C4 | Replace privileged force with the Phase 1 fused estimate. | C1–C3 metrics within 20%. |
| C5 | Actuated Dex3-1 fingers (open palm vs edge grip, 2 synergy actions per hand). | Edge grip on a desk improves the supported lean. |

## Hand

Use the **Unitree Dex3-1** (3 fingers, 7 DoF). It is the hand in force- and contact-heavy G1 work ([force-capable loco-manipulation, 2511.21169](https://arxiv.org/pdf/2511.21169); [VIRAL, 2511.15200](https://arxiv.org/pdf/2511.15200); [CoorDex hardware, 2606.23680](https://arxiv.org/pdf/2606.23680)) and the one Unitree ships with the G1.

The 5-finger Inspire RH56DFTP appears mostly in imitation and teleoperation work ([InterMimicGen, 2610.06850](https://arxiv.org/pdf/2610.06850)).

Our G1 already carries the Menagerie Dex3-1 geometry and inertia. The fingers are fixed open for now, since palm contact is the robust bracing contact; they get actuated in C5.
