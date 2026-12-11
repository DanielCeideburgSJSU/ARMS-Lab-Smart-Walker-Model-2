"""D* Lite path planner for 8-connected grids.

Implements the D* Lite algorithm for dynamic path planning on a grid with
8-connected neighbors (including diagonals). Supports updating obstacles,
moving the start, and incremental shortest-path computation.

Notes:
- This is a standalone algorithm module; it does not use ROS topics directly.
- Public API:
    - `DStarLite(width, height, start, goal, blocked=set())`
    - `update_obstacle(cell, blocked=True/False)`
    - `move_start(new_start)`
    - `compute_shortest_path(step_budget=None)`
    - `get_shortest_path(max_len=None)`
"""

from __future__ import annotations
from typing import Tuple, List, Dict, Set, Optional, Iterable
import heapq
import math

INF = float('inf')
Coord = Tuple[int, int]

class DStarLite:
    """Dynamic shortest-path planner using D* Lite on a grid.

    General behavior:
    - Maintains `g`, `rhs` values per cell and a priority queue `U` of vertices.
    - Supports on-the-fly obstacle updates and start movement with incremental
        recomputation controlled by `km`.

    Attributes:
    - W, H: Grid width and height.
    - start, goal: Current start and goal coordinates.
    - last: Previous start used for key updates.
    - blocked: Set of blocked cells.
    - inflated: Optional per-cell cost inflation (added to successor costs).
    - g, rhs: Cost-to-come and one-step lookahead per cell.
    - U: Priority queue of vertices to process.
    - entry_finder: Map of current keys for queue validity.
    - km: D* Lite path change accumulator.
    """
    def __init__(self, width: int, height: int, start: Coord, goal: Coord, blocked: Optional[Set[Coord]] = None, inflated: Dict[Coord, float] = None):
        self.W = width
        self.H = height
        self.start = start
        self.last = start
        self.goal = goal

        self.blocked: Set[Coord] = set(blocked) if blocked else set()
        self.inflated = inflated if inflated else {}

        # D* Lite core state
        self.g: Dict[Coord, float] = {}
        self.rhs: Dict[Coord, float] = {}

        self.U: List[Tuple[Tuple[float, float], Coord]] = []  # priority queue
        self.entry_finder: Dict[Coord, Tuple[float, float]] = {}
        self.km: float = 0.0

        # Initialize
        for y in range(self.H):
            for x in range(self.W):
                self.g[(x, y)] = INF
                self.rhs[(x, y)] = INF
        
        self.ensure_contains(start)
        self.ensure_contains(goal)
        self.rhs[self.goal] = 0.0
        self._push(self.goal, self._calc_key(self.goal))

    def resize(self, new_width: int, new_height: int):
        """Resize the grid to at least `new_width x new_height`.

        Parameters:
        - new_width: Desired minimum width.
        - new_height: Desired minimum height.

        Behavior:
        - Extends `g` and `rhs` dictionaries for new cells and updates `W`, `H`.

        Returns:
        - None.
        """
        if new_width <= self.W and new_height <= self.H:
            return 
        for y in range(0,min(self.H,new_height)):
            for x in range(self.W,new_width):
                self.g[(x,y)] = INF
                self.rhs[(x,y)] = INF
        for y in range(self.H,new_height):
            for x in range(0,new_width):
                self.g[(x,y)] = INF
                self.rhs[(x,y)] = INF
        self.W = max(self.W,new_width)
        self.H = max(self.H,new_height)

    def ensure_contains(self, cell: Coord):
        """Ensure the grid contains `cell`; resize if needed.

        Parameters:
        - cell: Coordinate `(x, y)` to check.

        Raises:
        - `ValueError` if any coordinate is negative.
        """
        x,y = cell
        if x < 0 or y < 0:
            raise ValueError("Negative coordinates")
        if x >= self.W or y >= self.H:
            self.resize(max(self.W,x+1),max(self.H,y+1))

    # 8-connected neighbors
    def neighbors(self, u: Coord) -> Iterable[Coord]:
        """Yield 8-connected neighbors within grid bounds.

        Parameters:
        - u: Coordinate `(x, y)`.

        Returns:
        - Iterable of neighbor coordinates.
        """
        x, y = u
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.W and 0 <= ny < self.H:
                    yield (nx, ny)

    # Symmetric predecessors == neighbors for grid
    def predecessors(self, u: Coord) -> Iterable[Coord]:
        """Return predecessors (identical to neighbors for undirected grid)."""
        return self.neighbors(u)

    def traversable(self, u: Coord) -> bool:
        """Check whether a cell is free (not blocked)."""
        return u not in self.blocked

    def edge_cost(self, u: Coord, v: Coord) -> float:
        """Return traversal cost between adjacent cells, enforcing no corner-cutting.

        Parameters:
        - u, v: Adjacent coordinates.

        Returns:
        - `INF` if either endpoint is blocked or diagonal corner-cutting is invalid.
        - `sqrt(2)` for valid diagonals; `1.0` for axis-aligned moves.
        """
        if (not self.traversable(u)) or (not self.traversable(v)):
            return INF
        dx = abs(u[0] - v[0])
        dy = abs(u[1] - v[1])
        # Prevent diagonal corner-cutting: both adjacent sides must be free
        if dx == 1 and dy == 1:
            if (not self.traversable((u[0], v[1]))) or (not self.traversable((v[0], u[1]))):
                return INF
            return math.sqrt(2.0)
        return 1.0

    # Octile heuristic
    def h(self, a: Coord, b: Coord) -> float:
        """Octile heuristic between two cells."""
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        D = 1.0
        D2 = math.sqrt(2.0)
        return D * (dx + dy) + (D2 - 2 * D) * min(dx, dy)

    def _calc_key(self, u: Coord) -> Tuple[float, float]:
        """Compute the D* Lite key for a vertex `u` based on `g`, `rhs`, `start`, and `km`."""
        val = min(self.g[u], self.rhs[u])
        return (val + self.h(self.start, u) + self.km, val)

    # Priority queue helpers
    def _push(self, u: Coord, key: Tuple[float, float]):
        """Push a vertex with its key onto the priority queue and record the entry."""
        heapq.heappush(self.U, (key, u))
        self.entry_finder[u] = key

    def _remove_if_present(self, u: Coord):
        """Remove a vertex from the validation map if present (lazy deletion support)."""
        if u in self.entry_finder:
            del self.entry_finder[u]

    def _top(self) -> Optional[Tuple[Tuple[float, float], Coord]]:
        """Return the valid top of the queue, skipping stale entries."""
        while self.U:
            (key, u) = self.U[0]
            if self.entry_finder.get(u) == key:
                return (key, u)
            heapq.heappop(self.U)  # stale
        return None

    def _pop(self) -> Optional[Tuple[Tuple[float, float], Coord]]:
        """Pop and return the valid top of the queue, skipping stale entries."""
        while self.U:
            key, u = heapq.heappop(self.U)
            if self.entry_finder.get(u) == key:
                del self.entry_finder[u]
                return (key, u)
        return None

    def update_vertex(self, u: Coord):
        """Update `rhs(u)` and queue membership based on current neighbor costs.

        Parameters:
        - u: Vertex to update.

        Behavior:
        - Sets `rhs(u)` to minimal `g(s) + c(u,s) + inflation` over successors.
        - Updates priority queue entry to reflect consistency (`g != rhs`).
        """
        if u != self.goal:
            # rhs(u) = min_{s in Succ(u)} c(u,s) + g(s)
            inflation = 0
            if u in self.inflated:
                inflation = self.inflated[u]
            min_val = INF
            for s in self.neighbors(u):
                c = self.edge_cost(u, s)
                if c == INF:
                    continue
                val = self.g[s] + c + inflation
                if val < min_val:
                    min_val = val
            self.rhs[u] = min_val

        self._remove_if_present(u)
        if self.g[u] != self.rhs[u]:
            self._push(u, self._calc_key(u))

    def compute_shortest_path(self, step_budget: Optional[int] = None):
        """Run the main D* Lite loop to enforce consistency.

        Parameters:
        - step_budget: Optional limit on processing steps for incremental updates.

        Behavior:
        - Processes the priority queue until the start is consistent or budget is met.

        Returns:
        - None. Side-effect: updates `g`, `rhs` across the grid.
        """
        steps = 0
        while True:
            top = self._top()
            if top is None:
                break
            key, u = top
            if key >= self._calc_key(self.start) and self.rhs[self.start] == self.g[self.start]:
                break

            self._pop()
            if key < self._calc_key(u):
                # Update key
                self._push(u, self._calc_key(u))
            elif self.g[u] > self.rhs[u]:
                # Improve g
                self.g[u] = self.rhs[u]
                for p in self.predecessors(u):
                    self.update_vertex(p)
            else:
                # Make u locally inconsistent by increasing g
                g_old = self.g[u]
                self.g[u] = INF
                # Update u and its predecessors
                self.update_vertex(u)
                for p in self.predecessors(u):
                    self.update_vertex(p)

            steps += 1
            if step_budget is not None and steps >= step_budget:
                break

    def move_start(self, new_start: Coord):
        """Move the start vertex and update `km` based on movement.

        Parameters:
        - new_start: New start coordinate.
        """
        self.km += self.h(self.last, new_start)
        self.last = new_start
        self.start = new_start

    def update_obstacle(self, cell: Coord, blocked: bool = True):
        """Update obstacle state for a cell and refresh affected vertices.

        Parameters:
        - cell: Coordinate to mark/unmark as blocked.
        - blocked: Whether the cell is blocked; if False, removes from blocked set.
        """
        was = (cell in self.blocked)
        if blocked and not was:
            self.blocked.add(cell)
        elif not blocked and was:
            self.blocked.remove(cell)
        else:
            return  # no change

        # Update affected vertices (cell and its neighbors)
        affected = set([cell])
        affected.update(self.predecessors(cell))
        for u in affected:
            self.update_vertex(u)

    def get_shortest_path(self, max_len: Optional[int] = None) -> List[Coord]:
        """Greedy extraction of a shortest path from current `g` and `rhs`.

        Parameters:
        - max_len: Optional limit on path length.

        Returns:
        - List of coordinates forming the path starting at `start` toward `goal`.
          May terminate early if unreachable or stuck.
        """
        path = [self.start]
        current = self.start
        visited = set([current])
        if not self.traversable(self.goal):
            return path

        limit = max_len if max_len is not None else (self.W * self.H)
        for _ in range(limit):
            if current == self.goal:
                return path
            # Pick neighbor with minimal g + cost
            best_next = None
            best_val = INF
            for s in self.neighbors(current):
                c = self.edge_cost(current, s)
                if c == INF:
                    continue
                val = self.g[s] + c
                if val < best_val:
                    best_val = val
                    best_next = s
            if best_next is None:
                # No way forward
                return path
            if best_next in visited:
                # Stuck in loop
                return path
            path.append(best_next)
            visited.add(best_next)
            current = best_next
        return path