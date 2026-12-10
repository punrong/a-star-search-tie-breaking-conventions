# A* Search: Tie-Breaking Conventions

An educational implementation of A* search in Python, exploring how priority-queue ordering and tie-breaking influence pathfinding on grids and graphs.

## Background

A* ranks candidate nodes using `f(n) = g(n) + h(n)`, where `g(n)` is the accumulated path cost and `h(n)` estimates the remaining cost. When nodes have equal `f` values, secondary ordering can affect which nodes are expanded first and which equally good path is returned.

The examples use unit movement costs and Manhattan-distance heuristics. They illustrate search behavior rather than provide a benchmark of optimized A* implementations.

## Repository structure

| Script | Purpose |
|---|---|
| `astarsearch_cost_lowest.py` | Grid-based A* example with cost-oriented naming |
| `astarsearch_h_lowest.py` | Grid-based A* example with heuristic-oriented naming |
| `astarsearch_random.py` | Graph-based A* example; currently uses lower-heuristic tie-breaking |
| `astarsearch_smaller_h.py` | Graph-based A* example using lower-heuristic tie-breaking |

## Getting started

```bash
git clone https://github.com/punrong/a-star-search-tie-breaking-conventions.git
cd a-star-search-tie-breaking-conventions
python astarsearch_cost_lowest.py
python astarsearch_h_lowest.py
python astarsearch_random.py
python astarsearch_smaller_h.py
```

Each script includes an example start state, goal state, and grid or adjacency graph. Modify these examples to explore different search scenarios.

## Further experiments

To compare tie-breaking policies rigorously, use the same graph, heuristic, and endpoints for every implementation; report path cost, expanded nodes, and runtime. The two graph-based scripts currently appear to implement the same lower-heuristic policy, despite their different filenames. A randomized tie-break would need to be implemented separately.
