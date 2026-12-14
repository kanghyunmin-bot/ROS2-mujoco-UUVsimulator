# Station trial figures

`tools/plot_station_traces.py` reads one or more existing
`station-trials.json` reports from `tools.station_trial_report`. It does not
revalidate the original motion, sensor, resource, or timing traces. Perform that
validation before making the reports. Each group is supplied as
`LABEL=SCENARIO=PATH`. The label identifies the revision or device being
compared, while the scenario describes the input workload. The tool rejects
mixed scenario strings and mixed revisions within a label and engine. These
labels are operator declarations and are not verified by the report format.
Use separate output directories for the earlier short-maneuver, disarmed-tail
station runs and the sustained dynamic-maneuver runs.

For the archived paired station trials, run from the repository root:

```bash
.venv/bin/python -m tools.plot_station_traces \
  --group 'baseline=short-maneuver-idle-tail=/home/khm/UUV-SIM/stage2-ff51c74/qualify/rollup2/station-trials.json' \
  --output /home/khm/UUV-SIM/stage5-comparison/station-plots
```

The output directory must not already exist. Add more `--group` arguments to
compare compatible reports. Use a different label when comparing the same
engine on different devices or revisions. The group legend keeps each engine
and revision separate. Never assign the same scenario to runs with materially
different input conditions merely to produce one graph.

The four SVGs display the within-trial P50, P95, P99, P99.9 and maximum
computation time, over-budget and late-finish percentages, sampled CPU, RSS,
compute VRAM and resource-window coverage, and a scatter plot pairing initial
start offset with computation time at each trial's worst completion. The
individual dots are separate runs. Horizontal marks show the median of each
run-level statistic across repeats. These marks are not pooled distributions
or confidence intervals. The scatter labels are the group and repeat numbers.

Missing metrics are omitted and shown as unavailable when an entire panel has
no observations. Older reports do not contain P99.9 or maximum computation
time. A zero VRAM value is retained only when the source reports at least one
VRAM sample. Compute VRAM excludes graphics-only allocations. CPU uses the
process-tree sampling scope and RSS can count shared pages more than once.
Resource coverage describes the available resource-sampling interval, not GPU
utilization. A start offset can include earlier backlog. Neither the offset nor
the compute duration identifies its cause.

`station-plots.csv` contains every plotted trial and `station-plots.json`
contains those rows, group medians and ranges, source file paths and SHA-256
hashes, creation time, command and limitations. The original trial report
contains the commit, timing window and trace digest. Preserve the input reports
and source experiment folders alongside these derived figures.
