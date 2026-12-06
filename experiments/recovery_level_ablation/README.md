# Reviewed recovery-policy comparison

This revision supersedes the original gated-L0 / 20-seed upload. Headline results match the final presentation and use only the locally executed cohort.

## Main result: true error at most 1 mm, both mechanical errors enabled

| Recovery policy | Success rate (%) | Mean locks | Motor turns |
|---|---:|---:|---:|
| Base only (ungated) | 84.60 | 2.000 | 4.01 |
| Base + distal (L0 + L1) | 93.73 | 2.356 | 4.88 |
| Full (L0 + L1 + L2) | 94.00 | 2.373 | 4.92 |

![Main reviewed results](01_level_accuracy_and_cost.png)

Allowing L1 increases attainment by **9.13 percentage points** with **0.356** extra mean lock engagements. Adding L2 raises attainment by only 0.27 percentage points in this cohort. It rarely changes outcomes. A stable positive incremental L2 benefit is not established. Operation counts include initial forming; locks do not include releases.

## What the policies actually compare

Base-only is the reviewed **ungated** baseline: after an initial failed measurement, call the source correct_l0 once, allowing at most three motor rotations. It does not relock. It is not a globally optimal base-only controller.

Base + distal and Full retain the original radial eligibility gate and action selection. L1 is preferred when feasible and affordable. L2 becomes available when L1 cannot be selected and at least two extra locks remain; failed L1 does not automatically trigger L2. Each correction call can allow up to three L0 rotations. The shared budget is four additional lock engagements, not four actions. L1 uses one lock; L2 uses two. L1 can include its own base-alignment call.

These are whole-policy comparisons. The L0+L1 and Full policies do not necessarily include every ungated-baseline action: when their gate fails and no relocking action is available, they may stop without another base alignment. Thus the result is not a perfectly nested action-level causal effect. Do not attribute the tighter-condition difference entirely to relocking noise.

## Tighter 0.1 mm diagnostic

Reliable 0.1 mm positioning was not achieved with the current 0.3 mm/axis sensing noise. Stop tolerance and L0 eligibility are coupled in these source policies. Small attainment differences must not be ranked as stable superiority. `summary.csv` retains all policies and both tolerances, including gated L0 as a diagnostic rather than the headline baseline.

## Measurement and validation

Combined Full has 171/3,000 (5.7%) false controller stops (controller says success while true error exceeds 1 mm). `checks.json` verifies that 3,000 combined Full cases exactly match the source experiment's closed-loop cases under the same uniform clipping rule. The old 600-case equivalence checks are historical, not validation of these new capture assumptions. `n_L0` style counters count decisions and omit internal L1 alignments; use actual motor-rotation counts to describe actuation effort.

## Reproduce and inspect

Download the ZIP in this folder and extract it. The source snapshot, tested runner, canonical raw data and this publication script are included.

```bash
python -m pip install -r requirements.txt
python publish_current.py
```

The command above rebuilds the published tables, figures and explanations from the stored data. To rerun the simulation first:

```bash
python run_reviewed.py --capture-rule clip --workers 4
python publish_current.py
```

The simulation runner evaluates both studies (81,000 rows). It stores new runs in `consistent_limits/`; publication prefers that directory over the packaged `canonical/` snapshot. `requirements-pinned.txt` records the versions of the original run. No fresh simulation was performed for this GitHub update. Core group modules are isolated in `source_snapshot/` and are not replaced in the project root.

## Scope and limitations

Five fixed targets and six payloads (0–250 g), 100 distinct random streams per target/payload, 3,000 cases per method and condition. All published headline numbers use the locally executed cohort only. Camera noise is 0.3 mm per coordinate per observation. Locking SD is 0.7 degrees and compliant stiffness is 10 Nm/rad. These values and the uniform hard-stop clipping rule are study assumptions. Results do not establish hardware performance or generalization to arbitrary targets.

Measured acceptance is different from true endpoint accuracy. Additional measurement or action opportunities are part of the tested recovery policy. The comparison measures the complete feedback strategy, including sensing, motor corrections and possible relocking, rather than isolating the effect of camera sensing alone.

Codex assisted the supplemental study, analysis and documentation. Claude assisted review. Fresh-stream data supplied during review are not pooled into these presentation results. The original 20-seed uploads are superseded by this revision; Git history retains them.
