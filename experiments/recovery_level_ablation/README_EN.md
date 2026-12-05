# Recovery-level ablation on the group controller

## Question
Does enabling distal relocking (L1) or full reforming (L2) improve the original graded controller over its base-only stage (L0)? This experiment compares restricted policies, not individual actions assigned to identical intermediate states.

## Reproduce
Install requirements.txt and run `python run_study.py`, then `python make_plots.py` from this folder. The group source modules in source_snapshot/ remain unchanged. level_controller.py subclasses the source controller and copies its run loop, adding only L1/L2 availability guards and logging of initial state/measurement. All shared geometry, L0 behavior, correction updates, camera, lock noise, stopping rules and budgets are preserved. Deterministic IK is cached, never plant state or observations.

## Protocol
- Original group archive commit 1b18687e15754a2343472ebf06b0f2524cf4eb3e.
- Both joint compliance and random capture error enabled: stiffness 10 Nm/rad, locking SD 0.7 degrees. Camera SD 0.3 mm per coordinate, ONE sample/check.
- Nominal rigid open-loop initialization, not oracle/model-compensated initialization.
- Five original targets, six payloads (0 to 250 g), 20 seeds (0–19): 600 paired cases per variant per tolerance.
- Variants: L0 only; L0+L1; L0+L1+L2. Disabled stages cannot be used; if the next permitted correction is unavailable, the policy stops with that result.
- Main tolerance 1 mm and preplanned 0.1 mm stress condition. Same plant/noise realizations across all policies and tolerances, including initial lock state and first observed markers.
- Original extra lock budget 4 (total <=6); each correction call allows at most three L0 motor rotations; max outer checks 30. All new locks draw fresh offsets. Subsequent noise is paired by event index, not necessarily the same physical action after policies diverge.
- Both measured stopping and L0 radial eligibility use the selected tolerance, as in the source. Tightening tolerance changes BOTH. No extra optimization or unconditional L0 fallback is added. This is not a claim about the best possible base-only controller.
- 3,600 primary evaluations. Sixty additional equivalence checks execute the original full controller for comparison.

## Main results
| Tolerance | Variant | Mean true error (mm) | True attainment | Mean total locks |
|---|---|---:|---:|---:|
| 1 mm | L0 | 1.181 | 79.33% | 2.000 |
| 1 mm | L0+L1 | 0.569 | 93.50% | 2.422 |
| 1 mm | Full | 0.566 | 93.50% | 2.437 |
| 0.1 mm | L0 | 2.738 | 1.67% | 2.000 |
| 0.1 mm | L0+L1 | 0.679 | 2.33% | 5.610 |
| 0.1 mm | Full | 0.654 | 3.33% | 5.908 |

At 1 mm, enabling L1 gives +14.17 percentage points with +0.422 average lock engagements; 86 paired cases fail->pass and one pass->fail. The paired 20-seed-cluster bootstrap interval for the attainment difference is +8.5 to +21.17 pp. Adding L2 changes no case's true success at this tolerance; it is used in four cases and reduces mean error by only 0.00236 mm, with +0.015 mean locks. This does not establish L2 has no value outside these tasks.

At 0.1 mm all absolute attainment rates are low. Adding L2 gives seven fail->pass and one pass->fail (+1 pp net), but the bootstrap interval includes zero, and its mean-error change interval also includes zero. Do not claim reliable 0.1 mm positioning or robust incremental L2 benefit. Extra stages can reduce mean error without attaining the tighter criterion, and relocking may worsen some paired cases.

The strict condition has the SAME sensing noise, and its gate prevents most L0-only cases from attempting a base rotation (60/600 use L0 vs 386/600 at 1 mm). Poor performance cannot be attributed solely to random lock noise or solely to sensing; stopping/eligibility and finite budgets also matter. This study is not a replacement for the earlier separate error-source experiment or a noiseless diagnostic.

## Validation
All 3,600 evaluations have identical paired initialization/first measurements, obey budgets and disabled-level guards, are reachable, and yield finite errors. Core source hashes unchanged. Sixty full-policy checks exactly match the source controller's error, lock count, levels and convergence flag. The 600 full-policy 1 mm runs also match the preceding combined-error experiment exactly. See checks.json and previous_full_strategy_comparison.json.

Do not equate source `converged` with true accuracy: the source's final additional measurement does not refresh that flag, and sensing may yield false acceptance. episodes.csv retains source_converged, measured_success (from final measurement), true_success and false_measured_pass separately. The full policy at 1 mm has 36 measured-pass/true-fail cases. At 0.1 mm this rises to 50.

## Limits
Study parameters are uncalibrated. Existing source optimizer, capture-limit, actuation and collision limitations are preserved. No real timing/hardware claim. Seed clusters repeat over fixed tasks; confidence intervals describe this simulation randomization, not unknown robots or target distributions. The test set uses the original targets and seeds; it is not held-out validation. Previous experiments in the interview-PPT chat used different initialization, sensing averaging, tasks and controllers; do not combine those statistics.

## Files
- episodes.csv: all primary evaluations, both measured and true accuracy and operation counts.
- summary.csv and by_target_payload.csv: aggregated results.
- paired_comparisons.csv: outcome transitions and seed-cluster bootstrap intervals.
- protocol.json, checks.json, full_policy_equivalence.json, previous_full_strategy_comparison.json: reproduction checks.
- 01_level_accuracy_and_cost.png and 02_paired_success_transitions.png: figures.
- source_snapshot/, level_controller.py, run_study.py, make_plots.py: runnable code.
