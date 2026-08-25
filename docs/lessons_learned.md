# Lessons Learned — The Multi-Agent Debugging Journey

This is an honest account of the real engineering process behind the multi-agent capstone, kept because the debugging process is at least as instructive as the final result — and because a project that only shows the polished end state hides the actual skill involved in getting there.

## 1. The livelock: reactive replanning's fatal flaw

The first multi-agent design was a live simulation: a running mission state machine that detected events (a target found, a threat spotted, a phase boundary crossed) and triggered a fresh nonlinear solve mid-flight in response. When a solve failed, the responsible fix seemed simple: roll back the state change and retry next tick.

That fix was incomplete. A failed solve rolls back the *decision* (e.g., "this aircraft should now be SOLO"), but the aircraft's *real position* never changes — nothing was actually solved. On the very next tick, the exact same trigger condition is still true, so the exact same doomed solve gets attempted again. And again. Indefinitely.

This exact pattern was found and patched **four separate times**, at four different trigger points (a waypoint-intercept assignment, a moving-threat detection, a search-lane-advance check, and a rejoin transition) before the pattern itself became the real finding: this wasn't four bugs, it was one architectural flaw appearing wherever a live decision depended on a solve that might fail.

**The fix**: stop making live decisions at all. Solve the entire mission once, up front. If nothing is decided during simulation, nothing can livelock during simulation.

## 2. The shared-time-grid trap

Multi-vehicle trajectory optimization needs a well-defined notion of "the same instant" across vehicles, for separation constraints to mean anything — solved by putting every vehicle on one shared total flight time `T`.

This works well when vehicles have comparable path lengths. It fails — genuinely, unfixably — when they don't: forcing a long patrol route and a short point-to-point trip onto the exact same duration can require one vehicle's speed to leave its physical `[min_speed, max_speed]` bounds. No amount of solver resolution, multi-start guessing, or patience fixes this, because it isn't a hard-to-find optimum — it's a mathematical contradiction.

**The fix**: give each vehicle its own free flight time (`solve_swarm_independent_time`). The real tradeoff, stated plainly: real-time pairwise separation is no longer meaningful once vehicles don't share a time axis — acceptable specifically when vehicles only share space briefly before diverging.

## 3. The identical-point contradiction

Requiring two vehicles to be at the *exact same coordinate* at the *same shared time node* is not "hard" — it's a literal contradiction with any positive minimum-separation constraint. This bug appeared twice independently: once when two hunters were both assigned the literal same rally point, and once in an isolated energy-comparison demo where two vehicles were assigned the same literal target. Both looked identical in the failure log (`Infeasible_Problem_Detected` at every resolution) and both had the identical root cause.

**The fix, now a standing design rule enforced by a regression test** (see `test_mission_mocked.py`): every waypoint and every launch position must be distinct across vehicles, with real margin beyond the minimum separation distance.

## 4. An unexplained joint-solve failure, and the honest choice under time pressure

Combining the formation-flight energy objective (`formation_pairs`) with the three-vehicle joint solve produced total failure regardless of the energy weight used — including at `w_energy=0.0`, which ruled out the objective itself as the cause. The pairing machinery's extra symbolic expressions were the likely culprit, but root-causing it fully would have taken more time than was available.

**The decision, stated honestly rather than hidden**: drop the formation-pairing machinery from the main joint solve, and validate the same real energy physics in a smaller, isolated 2-vehicle calculation instead — reported alongside the main mission, computed separately, and explicitly documented as a known simplification. A partially-understood optimization left in the critical path is worse than a fully-understood one moved out of it.

## The general, transferable lesson

Across all four issues, the same debugging discipline applied: get real evidence (the actual solver error, the actual failure timestamp pattern) before proposing a fix, verify a fix actually landed in the file *and* the built artifact before trusting it, and be willing to change the architecture — not just add another patch — once the same failure shape repeats. That process, more than any single algorithm, is the actual skill this project built.
