# Recovery-level ablation

This study asks how much each recovery stage adds to the original group controller. Core group source files are unchanged.

- L0: base rotation only.
- L0+L1: also allow distal-joint relocking.
- Full: also allow complete arm re-forming (L2).

## Main result: 1 mm criterion

| Policy | Mean true error (mm) | True success | Mean total lock engagements |
|---|---:|---:|---:|
| L0 only | 1.181 | 79.33% | 2.000 |
| L0+L1 | 0.569 | 93.50% | 2.422 |
| Full | 0.566 | 93.50% | 2.437 |

Enabling L1 improves attainment by 14.17 percentage points at about 0.422 extra locks per episode. In 600 paired cases, 86 failures become successes and one success becomes a failure. L2 is used in only four cases and adds no true successes at 1 mm. This supports the incremental benefit of L1 on these tasks; it does not establish that L2 is generally unnecessary.

![Accuracy and operation cost](01_level_accuracy_and_cost.png)

![Paired outcome transitions](02_paired_success_transitions.png)

## Protocol and limits

Five original targets, six payloads (0–250 g), 20 seeds; 600 paired cases per policy per tolerance, 3,600 evaluations total. Compliance and random locking error are both enabled, with the original noisy-camera model and nominal rigid open-loop initialization. Initial states and first measurements are identical across policies. Original controller gates and budgets are preserved.

At the 0.1 mm stress criterion, all policies have low true attainment (1.67%, 2.33%, 3.33%). Tightening tolerance changes both stopping and L0 eligibility; these results do not demonstrate reliable 0.1 mm positioning. Study parameters are assumptions, not hardware calibration.

## Reproduce

Download and extract [Group_Recovery_Level_Ablation.zip](Group_Recovery_Level_Ablation.zip). Inside the extracted folder, install requirements.txt, run `python run_study.py`, then `python make_plots.py`. The ZIP contains runnable scripts and the unchanged source_snapshot directory. The loose files here provide convenient access to results and documentation.

See [README_EN.md](README_EN.md) for the full protocol, uncertainty estimates and limitations; [结果说明.md](结果说明.md) for Chinese explanation. CSV files contain raw and aggregated results. JSON files document checks: 60 exact full-policy equivalence comparisons and 600 exact matches to the preceding combined-error experiment.
