# Reviewed error-source comparison

This revision supersedes the original 20-seed upload and matches the final presentation. Units below are mean **true final endpoint error in mm**, 3,000 cases per method and condition.

## Main presentation comparison

| Error condition | Rigid open loop | Feedback recovery | True-parameter open loop (reference) |
|---|---:|---:|---:|
| Flex only | 2.50 | **0.51** | ≈ 0 |
| Random locking only | 1.52 | **0.54** | 1.52 |
| Flex + random locking | 2.93 | **0.54** | 1.48 |

![Main reviewed results](01_accuracy_comparison.png)

Compare **rigid open loop with feedback recovery** as the main contrast. Both start from the same uncompensated rigid plan, without the true payload or stiffness. The feedback policy subsequently measures the configuration and corrects it. Mean error decreases in all three conditions.

The grey/reference column is a different information condition: it knows true payload and stiffness, but cannot anticipate future random locking offsets. It nearly eliminates flex alone and outperforms feedback there. Its comparison with feedback is a whole-method benchmark, not a one-variable isolation of feedback.

Feedback updates commands from measured angle deviations. It does not receive the true payload/stiffness, but it does perform compensation during recovery. Relocking draws fresh random offsets.

## Additional baseline retained in the data

| Error condition | Rigid OL | 100 g compensated OL | True-parameter OL | Feedback |
|---|---:|---:|---:|---:|
| Ideal mechanics | ≈ 0 | ≈ 0 | ≈ 0 | ≈ 0 |
| Flex only | 2.50 | 1.05 | ≈ 0 | 0.51 |
| Random locking only | 1.52 | 1.52 | 1.52 | 0.54 |
| Flex + random locking | 2.93 | 1.91 | 1.48 | 0.54 |

The 100 g compensated baseline knows actual stiffness but assumes a fixed 100 g payload. The final presentation omits this extra column for readability. Ideal mechanics is a diagnostic condition, not a headline result. `closed_no_compensation` is an additional diagnostic in the raw file, not the primary feedback policy.

## Interpreting removal effects

`paired_removal_effects.csv` compares combined with locking-only (remove flex), or combined with flex-only (remove locking). Negative error change means improvement. They are conditional intervention effects at these assumptions, not additive percentages of total error. Do not attribute differences between the two single-source feedback rows to universally different importance of the two physical errors.

## Measurement and effort

Combined full feedback has 171/3,000 (5.7%) controller-stopped but true-error-above-1-mm cases. This is distinct from false acceptance on a final evaluation-only measurement. Operation counts include initial forming. See `measurement_diagnostics.csv` and the second figure.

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
