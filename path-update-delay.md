# Keeping a valid path when the follower runs late

Team NSSUR's 2026 student vehicle could enter `PATH_LOST` even when the follower had produced a usable result. I reproduced the fault during offline verification and worked on the supervisor's path-history and result-matching changes.

## What happened

The supervisor paired a follower result with the metadata from the exact path that produced it. Path metadata arrived at 10 Hz. With a 150 ms delay in the follower, the supervisor could receive a newer path before it consumed the pending result. A two-entry history could then discard the still-fresh source metadata.

| Time | Event |
| --- | --- |
| 0 ms | Path 0 is published |
| 100 ms | The next path is published |
| 150 ms | The delayed follower result for path 0 arrives |
| 200 ms | A newer path arrives before the supervisor evaluates the waiting result |

In this representative timing sequence, the two-entry history retains paths from 100 ms and 200 ms. The waiting result still points at 0 ms.

## What changed

- Match metadata to the result's original source timestamp.
- Keep eligible metadata while both its source age and its original receipt age are within the existing freshness window. The reference implementation uses 350 ms by default.
- Cap the history at 16 entries and preserve the original receipt time on duplicates. Expired metadata and unrelated paths remain ineligible.

The production snapshot remains in the [source archive](nssur-autonomous-vehicle-source.zip). Inside the archive, see `scripts/autonomy_supervisor_node.py`, especially `_prune_startup_cache` and `_cache_lane_assist_epoch`. The associated `scripts/test_lane_assist_epoch_join.py` exercises 10, 80 and 150 ms follower delays as well as expiry and the fixed capacity.

## Run the standalone reproduction

The [Python example](path_update_replay.py) uses synthetic timestamps and the standard library. It reproduces the scheduling sequence above without ROS 2, recorded data or vehicle hardware.

```sh
python3 path_update_replay.py
```

```text
10 Hz path updates | result delay 150 ms | evaluation at 200 ms
Two-entry history: no metadata for result source 0 ms
Bounded history: matched original metadata for source 0 ms
Expiry, exact-source matching, duplicate receipt and capacity checks passed
```

The project recorded 515 passing offline regression tests during the first fix pass. Later integration work recorded 518 passing offline regressions and two emergency-stop integration checks. These are separate historical runs. The example above checks the timing and history rules with synthetic inputs. Vehicle pretests and the official braking test were separate events.
