# Corrections to `report.md` (written later the same night)

The snapshot above stays as written. Three of its numbers were wrong, found while re-reading the
retained-run archive for flight/960's header. All verified against `tmp/e2e/history.csv` and the
run dirs themselves.

## Battery table rows

| run | commit | dirty | jobs | n | passed | wall |
|---|---|---|---|---|---|---|
| `20261219T230948Z` | b1930a8d | no | 3 | 770 | **641** | 2498.7 s |
| `20261219T231006Z` | — | — | — | 772 | 643 | 653.8 s |
| `20261220T145127Z` | 2563b369 | yes | 3 | 770 | 631 | 418.9 s |
| `20261220T182527Z` | 9e855383 | yes | 2 | 772 | 757 | 3756.7 s |

The report's first row merges the two Dec-19 runs into "642/770 at 654.3 s"; the clean b1930a8d
battery is **641/770 over 2498.7 s**, and the 631/770 row belongs to **2563b369**, not fe79feb3.
The "later tonight (fa87e290)" row has no history row of its own — the runs behind it are the
411ddb99-era fixes above.

## The 8th red at 9e855383

The report says "8 of them" and lists six + two re-measures. The eighth is
`flight/fuel-link-symmetric`: `KNOWN-RED STALE: #1331 now passes` (full_sweep_1825.log:242).
That bed's tag was removed in 411ddb99.

## flight/960 was not "a known red at the batch tip"

The sweep-era prose and #1681's body both imply the bed crested the old 5.1e3 line slightly.
It did not: at the clean b1930a8d battery (`20261219T230948Z`) it billed **6216.1 m/s and reached
apo 284.6 km**, reddening the 250 km ceiling too. The pre-batch run (`20261217T020840Z`, 6fd372b8)
billed 5097.6 at 150.0 × 151.7 km — clear of 5.1e3 by 2.4 m/s. Today: 5126.4 / 151.4 km.

So the #1681 question is not "where did ~300 m/s go" but "why does this flight's bill move ~1.1
km/s between runs of the same ask". #1681 has a correction comment with the same table; the bed
header cites both run dirs.
