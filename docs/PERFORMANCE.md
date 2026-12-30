# Performance evidence

Measurements are from the development container (Linux x86_64, GCC 15,
RelWithDebInfo build) using `benchmarks/bench.cpp`. Numbers are
machine-dependent; re-measure with the commands below before quoting them
elsewhere.

```bash
./build/rdte_bench 5000 1000          # highway platoon, 5000 cars, 1-lane/direction following + lane changes
./build/rdte_bench 0 2000 junction    # signalised-free four-way junction with generators
./build/rdte_scenario                 # LHT signalised junction scenario
```

Results on 2026-12-29 (this container):

| scenario | result |
|---|---|
| Highway, 5,000 cars, 500 s simulated | ≈ 2.0M agent-steps/s |
| Highway, 2,000 cars, 1,000 s simulated | ≈ 2.0M agent-steps/s |
| Junction generators, 1,000 s simulated (~150 active, queued) | ≈ 2.8M agent-steps/s |

Design points that matter at scale:

- Decisions are made from an immutable snapshot, so per-agent work is
  independent (no sequential "update in place" bias).
- Lane occupancy lists are kept sorted; leader/follower/alongside lookups
  binary-search them (an earlier linear-scan version was O(n²) on long
  lanes and ~3× slower on the 2,000-car highway bench — fixed).
- Per-step scratch buffers (snapshot, occupancy, decisions) are reused
  across steps. Qualifications from the coverage audit: the safety clamp
  rebuilds its occupancy vectors each step, and leader-search buffers are
  per-step locals — so "no per-step allocations" overstates it. No
  profiler evidence is recorded in-repo yet (ROADMAP M6).
- Conflict evaluation is gated to 150 m along-path distance and searches
  feeder-lane queues by binary search over the sorted occupancy lists.
- Fidelity levels can reduce decision frequency and perception distance
  for far agents in game use.

The safety clamp intervention counter is the regression signal to watch in
scenario runs: it was 0 in the scenario example and in the test suite's
junction/roundabout/merge scenarios.
