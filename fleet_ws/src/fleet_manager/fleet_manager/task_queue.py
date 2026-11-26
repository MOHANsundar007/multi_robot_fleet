"""Priority task queue (highest priority first, FIFO within a priority)."""

from __future__ import annotations

import heapq
import itertools
from typing import Dict, Iterator, List, Tuple


class TaskQueue:
    """Indexed priority queue of task ids supporting O(log n) push and lazy removal."""

    def __init__(self) -> None:
        """Create an empty queue."""
        self._heap: List[Tuple[int, int, str]] = []
        self._entries: Dict[str, Tuple[int, int, str]] = {}
        self._counter = itertools.count()

    def push(self, task_id: str, priority: int) -> None:
        """Insert or re-prioritise ``task_id``."""
        if task_id in self._entries:
            self.remove(task_id)
        entry = (-int(priority), next(self._counter), task_id)
        self._entries[task_id] = entry
        heapq.heappush(self._heap, entry)

    def remove(self, task_id: str) -> bool:
        """Remove ``task_id``; return False if it was not queued."""
        return self._entries.pop(task_id, None) is not None

    def pop(self) -> str:
        """Remove and return the highest-priority task id."""
        while self._heap:
            entry = heapq.heappop(self._heap)
            if self._entries.get(entry[2]) == entry:
                del self._entries[entry[2]]
                return entry[2]
        raise IndexError('pop from empty TaskQueue')

    def ordered(self) -> List[str]:
        """Return queued ids in service order without modifying the queue."""
        return [e[2] for e in sorted(self._entries.values())]

    def __contains__(self, task_id: object) -> bool:
        """Return True if ``task_id`` is queued."""
        return task_id in self._entries

    def __len__(self) -> int:
        """Return the number of queued tasks."""
        return len(self._entries)

    def __iter__(self) -> Iterator[str]:
        """Iterate over ids in service order."""
        return iter(self.ordered())
