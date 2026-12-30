# Results notes

These notes describe only the two CSV snapshots included in this repository.

## `experiment_results.csv`

- Rows: 17
- Recorded labels: {'SUCCESS': 17}
- Mean detection latency: 1.075 s
- Mean recovery duration: 4.088 s
- Mean total response time: 5.163 s

This file contains success-labelled records only. It is not an all-attempt ledger and must not be used alone to report the overall success rate. There are also zero-valued detection-latency entries; confirm their meaning in the original experiment records before using this file as a headline performance claim.

## `trial_outcomes.csv` — Phase II snapshot

- Attempts in supplied snapshot: 2
- Outcomes: {'SUCCESS': 2}
- Mean detection latency: 0.600 s
- Mean recovery elapsed: 2.050 s
- Mean total elapsed: 2.650 s

The two supplied Phase II entries are both marked `SUCCESS`, with final speed recorded as 0.006 km/h. This is an initial functional check with only two recorded attempts, not a statistically conclusive reliability estimate and not evidence that other attempted trials never failed.

## Consistency note

The CV previously shared for the internship applications mentions a separate 10-trial summary (mean detection latency 0.871 s and mean total response 5.391 s). Those values do not match the 17-row `experiment_results.csv` snapshot included here. Do not present them as the same dataset. Before sending performance figures to a recruiter, confirm which 10-trial source file those CV values came from or update the CV to match the dataset you intend to cite.
