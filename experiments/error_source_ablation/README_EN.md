# Mechanical error-source ablation on the group's code

This is an additional experiment, not a replacement controller. The original seven Python modules and tests in `source_snapshot/` are unchanged from the supplied ZIP (commit 1b18687e15754a2343472ebf06b0f2524cf4eb3e). Do not overwrite the group's existing result CSV.

## Run
Install requirements.txt, then run `python run_ablation.py` and `python make_plots.py` from this folder. Each run writes its own outputs here. The runner imports the snapshot and memoizes deterministic inverse kinematics and noise-free oracle compensation only; it does not cache physical or measured trajectories. The 36 original test functions were executed directly and all passed; pytest itself was not used.

## Protocol
Four mechanical conditions: ideal (rigid, no locking noise), compliance only, random locking offsets only, combined. All preserve camera noise SD 0.3 mm per coordinate with one sample per check. Compliance uses the group's main stiffness 10 Nm/rad; locking SD 0.7 degrees. Five fixed targets, six payloads (0–250 g), 20 seeds (0–19), four original controllers: 600 cases/controller/condition, 9600 total evaluations. Threshold 1 mm and extra lock budget 4 unchanged. Each new lock receives another random draw, including recovery locks. Same physical and camera seed assignments are paired across conditions. Because policies can branch differently, subsequent errors are paired by event index, not necessarily identical physical actions.

The controllers are rigid-model OL; nominal-100 g compliance-compensated OL (knows actual stiffness); oracle true-parameter OL; unchanged original graded feedback (does not receive actual payload/stiffness). Removing compliance makes stiffness infinite for the plant and the informed planning models. This maintains the same information rules, not identical commanded trajectories across all conditions.

## Findings (mean true error in mm)
| Condition | Rigid OL | 100 g compensated OL | True-parameter OL | Graded feedback |
|---|---:|---:|---:|---:|
| Ideal mechanics | ~0 | ~0 | ~0 | ~0 |
| Compliance only | 2.502 | 1.051 | ~0 | 0.524 |
| Locking only | 1.464 | 1.464 | 1.464 | 0.558 |
| Combined | 2.922 | 1.906 | 1.467 | 0.566 |

True-parameter OL removes almost all deterministic compliance error in this same-model numerical benchmark, but cannot anticipate random capture offsets. Feedback improves mean error in both nonideal single-source conditions. Its remaining error also reflects camera noise, stopping threshold, control decisions, budgets and geometry; it is not a measurement of a mechanical error floor.

Closed-loop true <=1mm rates: ideal 100%, compliance 93%, locking 87%, combined 93.5%. Average lock counts: 2, 2.137, 2.420, 2.437. Lower mean error does not require higher threshold-attainment fraction. Removing a physical error may change which recovery action the unchanged policy selects, so closed-loop results need not improve monotonically.

At the combined setting, measured acceptance while true error exceeds 1 mm occurs in 36/600 cases. Never equate measured convergence with true accuracy. Removing mechanical uncertainty does not mean removing observation noise.

## Interpretation of removal effects
Use `paired_removal_effects.csv`: combined -> locking_only removes compliance; combined -> compliance_only removes locking noise. Negative error change means lower error. For rigid OL these reduce mean error by 1.458 and 0.420 mm respectively. These are conditional intervention effects at the specified assumptions, not universal causal percentages or additive contributions. Vectors and nonlinear equilibrium can cancel or reinforce each other; informed planning and feedback also change commands/actions.

Bootstrap intervals resample 20 seed clusters, retaining fixed target/payload tasks. They describe simulation randomness only, not a population of physical robots. No-locking-error open-loop repeats are deterministic duplicates across seeds; they are not 600 independent physical trials.

## Reproduction/limits
The 2400 combined-case results were checked against the supplied repository's k=10 results: lock counts and level histories agree exactly; max final-error difference 0.000222 mm (numerical/runtime differences), not a claim of bit-identical reproduction. All 9600 runs reachable and within source lock budget; core source hashes unchanged. Raw failures/true non-attainment are retained.

Same uncalibrated source physics, joint limits and optimizer remain. This study does not validate hardware fidelity, global energy minimization, continuous paths, torque capacity, real timing or Gaussian-tail physical feasibility. The original optimizer lacks explicit convergence checks and rigid capture can sample past joint limits; these implementation limitations have not been silently fixed. The group comment tying 0.7 degrees to paper repeatability is not independently validated. No stiffness-amplitude sweep or recovery-level ablation is included.

Files: results.csv (raw), summary.csv, by_target_payload.csv, paired_removal_effects.csv, protocol.json, checks.json, original_test_checks.json, original_results_comparison.json, two PNG figures. `结果说明.md` explains the conclusions in Chinese.
