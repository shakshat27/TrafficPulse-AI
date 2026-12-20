"""Offline eval: fixed-time (naive and Webster-tuned) vs the old prototype rule vs actuated vs adaptive.

Every policy runs on the same seeded traffic (10 seeds x 1 hour per scenario)
through the same firmware sequencer, so differences come from the policy alone.
"""

from __future__ import annotations

from statistics import mean

from .policies import Actuated, Adaptive, FixedTime, Greedy, webster
from .sim import SCENARIOS, simulate

SEEDS = range(10)


def hourly_flows(approaches, phases: int, duration: float = 3600.0) -> list[float]:
    """Average critical (busiest-approach) flow per phase over the hour, in veh/s."""
    flows = [0.0] * phases
    for a in approaches:
        avg = sum(a.rate(t) for t in range(0, int(duration), 10)) / (duration / 10)
        flows[a.phase] = max(flows[a.phase], avg)
    return flows


def factories(approaches, phases: int):
    plan = webster(hourly_flows(approaches, phases))
    return [
        lambda: FixedTime(greens=[25.0], name="fixed 25 s"),
        lambda: FixedTime(greens=plan, name=f"fixed Webster {'/'.join(f'{g:g}' for g in plan)}"),
        Greedy,
        Actuated,
        Adaptive,
    ]


def run(scenarios=None, seeds=SEEDS) -> dict[str, dict[str, dict[str, float]]]:
    out: dict[str, dict[str, dict[str, float]]] = {}
    for name in scenarios or SCENARIOS:
        approaches, phases, _ = SCENARIOS[name]
        out[name] = {}
        for make in factories(approaches, phases):
            results = [simulate(approaches, phases, make(), seed=s) for s in seeds]
            out[name][results[0].policy] = {
                "mean_delay": round(mean(r.mean_delay for r in results), 1),
                "p95_delay": round(mean(r.p95_delay for r in results), 1),
                "max_delay": max(r.max_delay for r in results),
                "max_queue": max(r.max_queue for r in results),
                "max_red_wait": max(r.max_red_wait for r in results),
                "left_in_queue": round(mean(r.left_in_queue for r in results), 1),
                "switches": round(mean(r.switches for r in results)),
            }
    return out


def main() -> int:
    results = run()
    print("Delay per vehicle in seconds (mean, 95th percentile, worst single vehicle), 10 seeds x 1 h each.")
    print("max q = longest queue on one approach; left = still queued at the end; lower is better.\n")
    for name, by_policy in results.items():
        print(f"{name}: {SCENARIOS[name][2]}")
        print(f"  {'policy':<30}{'mean':>7}{'p95':>7}{'worst':>7}{'max q':>7}{'left':>6}{'switch/h':>10}")
        base_name = next(p for p in by_policy if p.startswith("fixed Webster"))
        fixed = by_policy[base_name]["mean_delay"]
        for policy, m in by_policy.items():
            change = "" if policy.startswith("fixed") else f"  {100 * (m['mean_delay'] - fixed) / fixed:+.0f}% vs Webster"
            print(
                f"  {policy:<30}{m['mean_delay']:>7}{m['p95_delay']:>7}{m['max_delay']:>7}{m['max_queue']:>7}"
                f"{m['left_in_queue']:>6}{m['switches']:>10}{change}"
            )
        print()
    ok = all(
        r["actuated (gap-out)"]["mean_delay"] < next(v for k, v in r.items() if k.startswith("fixed Webster"))["mean_delay"]
        for r in results.values()
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
