"""Offline eval: fixed-time (naive and Webster-tuned) vs the old prototype rule vs actuated vs adaptive.

Every policy meets exactly the same vehicles (10 seeds x 1 hour per scenario) and runs
through the same firmware sequencer, so differences come from the policy and from its
own camera noise. Policies are compared with the better of the two Webster plans, seed
by seed, with a 95% confidence interval on the mean difference.
"""

from __future__ import annotations

from math import sqrt
from statistics import mean, stdev

from .policies import Actuated, Adaptive, FixedTime, Greedy, webster
from .sim import SCENARIOS, simulate

SEEDS = range(10)
T95 = 2.262  # Student's t, two-sided 95%, for the 9 degrees of freedom of 10 seeds


def critical_flows(approaches, phases: int, start: float = 0.0, end: float = 3600.0) -> list[float]:
    """Average critical (busiest-lane) flow per phase from start to end, in veh/s."""
    flows = [0.0] * phases
    times = range(int(start), int(end), 10)
    for a in approaches:
        avg = sum(a.rate(t) for t in times) / len(times) / a.lanes
        flows[a.phase] = max(flows[a.phase], avg)
    return flows


def busiest_flows(approaches, phases: int, duration: float = 3600.0, window: float = 900.0) -> list[float]:
    """Critical flows in the busiest 15 minutes, the usual design period for a fixed plan."""
    starts = range(0, int(duration - window) + 1, 60)
    return max((critical_flows(approaches, phases, s, s + window) for s in starts), key=sum)


def _plan(greens: list[float]) -> str:
    return "/".join(f"{g:g}" for g in greens)


def factories(approaches, phases: int):
    average = webster(critical_flows(approaches, phases))
    busiest = webster(busiest_flows(approaches, phases))
    out = [
        lambda: FixedTime(greens=[25.0], name="fixed 25 s"),
        lambda: FixedTime(greens=average, name=f"Webster, hour's mean {_plan(average)}"),
    ]
    if busiest != average:
        out.append(lambda: FixedTime(greens=busiest, name=f"Webster, peak 15 min {_plan(busiest)}"))
    return out + [Greedy, Actuated, Adaptive]


def paired(a: list[float], b: list[float]) -> tuple[float, float]:
    """Mean of a - b over the seeds, and the half-width of its 95% confidence interval."""
    d = [x - y for x, y in zip(a, b)]
    return mean(d), T95 * stdev(d) / sqrt(len(d))


def run(scenarios=None, seeds=SEEDS) -> dict[str, dict[str, dict]]:
    out: dict[str, dict[str, dict]] = {}
    for name in scenarios or SCENARIOS:
        approaches, phases, _ = SCENARIOS[name]
        out[name] = {}
        for make in factories(approaches, phases):
            results = [simulate(approaches, phases, make(), seed=s) for s in seeds]
            out[name][results[0].policy] = {
                "mean_delays": [r.mean_delay for r in results],
                "mean_delay": mean(r.mean_delay for r in results),
                "p95_delay": mean(r.p95_delay for r in results),
                "max_delay": max(r.max_delay for r in results),
                "max_queue": max(r.max_queue for r in results),
                "max_red_wait": max(r.max_red_wait for r in results),
                "left_in_queue": mean(r.left_in_queue for r in results),
                "switches": mean(r.switches for r in results),
            }
    return out


def best_webster(by_policy: dict[str, dict]) -> str:
    return min((p for p in by_policy if p.startswith("Webster")), key=lambda p: by_policy[p]["mean_delay"])


def main() -> int:
    results = run()
    print("Delay per vehicle in seconds (mean, 95th percentile, worst single vehicle), 10 seeds x 1 h each.")
    print("max q = longest queue on one approach; left = still queued after the hour (their delay counts too).")
    print("Last column: difference in mean delay from the better (*) Webster plan, paired by seed, +- 95% CI.\n")
    ok = True
    for name, by_policy in results.items():
        print(f"{name}: {SCENARIOS[name][2]}")
        print(f"  {'policy':<38}{'mean':>7}{'p95':>7}{'worst':>7}{'max q':>7}{'left':>6}{'switch/h':>10}")
        base = best_webster(by_policy)
        for policy, m in by_policy.items():
            change = ""
            if policy == base:
                change = "  *"
            elif not policy.startswith(("fixed", "Webster")):
                d, ci = paired(m["mean_delays"], by_policy[base]["mean_delays"])
                change = f"  {d:+.1f} +- {ci:.1f} s ({100 * d / by_policy[base]['mean_delay']:+.0f}%)"
                if policy == Actuated.name and d + ci >= 0:
                    ok = False
            print(f"  {policy:<38}{m['mean_delay']:>7.1f}{m['p95_delay']:>7.1f}{m['max_delay']:>7.1f}{m['max_queue']:>7}"
                  f"{m['left_in_queue']:>6.1f}{m['switches']:>10.0f}{change}")
        print()
    print("The default (actuated) beats the better Webster plan in every scenario, beyond the 95% interval."
          if ok else "The default (actuated) does NOT clearly beat the better Webster plan in every scenario.")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
