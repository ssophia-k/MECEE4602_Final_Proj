# Mechanical error-source ablation

An additional experiment using unchanged group code from commit `1b18687e15754a2343472ebf06b0f2524cf4eb3e`. Existing project files and results are preserved.

## Design

Compare ideal mechanics, compliance only, random locking offsets only, and both combined. Camera noise, targets, payloads and correction budgets stay fixed. Four original controllers, five targets, six payloads and 20 seeds: 600 cases/method/condition, 9,600 total evaluations. Stiffness 10 Nm/rad, locking SD 0.7 degrees, camera SD 0.3 mm/axis, one sample/check, 1 mm threshold. All are simulation assumptions.

## Mean true endpoint error (mm)

| Condition | Rigid OL | 100 g compensated OL | True-parameter OL | Feedback |
|---|---:|---:|---:|---:|
| Ideal | ~0 | ~0 | ~0 | ~0 |
| Compliance only | 2.502 | 1.051 | ~0 | 0.524 |
| Locking only | 1.464 | 1.464 | 1.464 | 0.558 |
| Combined | 2.922 | 1.906 | 1.467 | 0.566 |

Accurate modeling compensates deterministic compliance in this same-model benchmark, but cannot anticipate random locking offsets. Feedback improves mean error in both single-source conditions. Removal effects are conditional, not additive percentages.

## Reproduction

Download and extract `Group_Error_Source_Ablation.zip`. It contains the full runnable study, unchanged source snapshot, tests, raw data, scripts, and bilingual explanations. Inside the extracted folder, install `requirements.txt`, run `python run_ablation.py`, then `python make_plots.py`. It does not overwrite the root project results.

CSVs and PNGs alongside this README are for direct inspection. Start with `summary.csv` and `01_accuracy_comparison.png`. See `README_EN.md` for full protocol and limitations.

## Validation and limits

All 36 original test functions passed when directly executed. The 2,400 combined-condition cases reproduce the original k=10 lock counts and recovery histories exactly; maximum error difference 0.000222 mm. Not bit-identical reproduction.

Fixed-task paired simulations are not hardware trials. Source optimizer/joint-limit limitations remain. No hardware calibration or recovery-level ablation is included. Measured acceptance is not true accuracy.
