"""Reproduce a delayed path-result join with synthetic timestamps.

Run with Python 3.9 or later. This model never imports ROS or sends commands.
"""
from __future__ import annotations

from dataclasses import dataclass

DEFAULT_FRESHNESS_MS = 350
LEGACY_HISTORY_LIMIT = 2
BOUNDED_HISTORY_LIMIT = 16


@dataclass(frozen=True)
class PathUpdate:
    source_ms: int
    receipt_ms: int


def matching_path(
    updates: list[PathUpdate],
    result_source_ms: int,
    evaluate_at_ms: int,
    history_limit: int,
) -> PathUpdate | None:
    """Find fresh metadata for the exact source of a delayed result."""
    fresh_updates: dict[int, PathUpdate] = {}
    for update in updates:
        if update.receipt_ms <= evaluate_at_ms:
            # Repeated metadata keeps its first receipt time.
            fresh_updates.setdefault(update.source_ms, update)
    for source_ms, update in tuple(fresh_updates.items()):
        source_age_ms = evaluate_at_ms - source_ms
        receipt_age_ms = evaluate_at_ms - update.receipt_ms
        if not (
            0 <= source_age_ms <= DEFAULT_FRESHNESS_MS
            and 0 <= receipt_age_ms <= DEFAULT_FRESHNESS_MS
        ):
            del fresh_updates[source_ms]
    retained = sorted(fresh_updates)[-history_limit:]
    if result_source_ms in retained:
        return fresh_updates[result_source_ms]
    return None


def main() -> None:
    first = PathUpdate(0, 0)
    updates = [first, PathUpdate(100, 100), PathUpdate(200, 200)]

    # The delayed follower result arrives at 150 ms and refers to path 0.
    # At the 200 ms control evaluation, the newest path update is already in.
    legacy = matching_path(updates, 0, 200, LEGACY_HISTORY_LIMIT)
    bounded = matching_path(updates, 0, 200, BOUNDED_HISTORY_LIMIT)
    assert legacy is None
    assert bounded == first

    duplicate = PathUpdate(0, 190)
    assert matching_path(updates + [duplicate], 0, 200, BOUNDED_HISTORY_LIMIT) == first
    assert matching_path(updates + [duplicate], 0, 351, BOUNDED_HISTORY_LIMIT) is None
    assert matching_path(updates, 50, 200, BOUNDED_HISTORY_LIMIT) is None
    burst = [PathUpdate(stamp_ms, stamp_ms) for stamp_ms in range(21)]
    assert matching_path(burst, 4, 20, BOUNDED_HISTORY_LIMIT) is None
    assert matching_path(burst, 5, 20, BOUNDED_HISTORY_LIMIT) == PathUpdate(5, 5)

    print("10 Hz path updates | result delay 150 ms | evaluation at 200 ms")
    print("Two-entry history: no metadata for result source 0 ms")
    print("Bounded history: matched original metadata for source 0 ms")
    print("Expiry, exact-source matching, duplicate receipt and capacity checks passed")


if __name__ == "__main__":
    main()
