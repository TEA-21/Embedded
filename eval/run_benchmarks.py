import argparse
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.scenarios import (
    make_s1,
    make_s2,
    make_s3,
    make_s4,
    make_s5,
    make_s6,
    make_s7,
    make_s8,
    make_s9_50car,
    make_s10_100car,
)
from sim.world import run_simulation


def check_static_ram_bytes() -> int:
    lib_path = ROOT / "build" / "libv2v_core.a"
    if not lib_path.exists():
        return -1
    proc = subprocess.run(["size", str(lib_path)], capture_output=True, text=True, check=True)
    total_static = 0
    for line in proc.stdout.splitlines()[1:]:
        parts = line.split()
        if len(parts) >= 3:
            total_static += int(parts[1]) + int(parts[2])
    return total_static


def main() -> int:
    parser = argparse.ArgumentParser(description="Run V2V KPI benchmarks")
    parser.add_argument("--seeds", type=int, default=100, help="Seeds per scenario")
    args = parser.parse_args()
    n_seeds = args.seeds

    col_hits = 0
    col_total = 0
    safe_false_runs = 0
    safe_total = 0
    latencies_ms: list[float] = []
    max_hot_us = 0.0
    p99_hot_samples: list[float] = []
    s7_rx = 0
    s7_ecdsa = 0
    s7_peak_cbr = 0.0
    s8_attacks = 0
    s8_corruptions = 0
    total_heap_allocs = 0

    scenario_details: dict[str, dict] = {}

    def eval_collision(name: str, builder):
        nonlocal col_hits, col_total, max_hot_us, total_heap_allocs
        hits = 0
        lats = []
        for s in range(n_seeds):
            spec = builder(s)
            res = run_simulation(spec, seed=1000 + s)
            total_heap_allocs += res.total_heap_allocs
            max_hot_us = max(max_hot_us, res.max_steps1_7_us)
            p99_hot_samples.extend(res.steps1_7_samples_us)
            deadline_ms = (spec.t_impact_s - 2.5) * 1000.0
            valid_alerts = [a for a in res.alerts if not a.is_attack]
            if any(a.delivered_ms <= deadline_ms for a in valid_alerts):
                hits += 1
            for a in valid_alerts:
                lats.append(a.e2e_latency_ms)
                latencies_ms.append(a.e2e_latency_ms)
        col_hits += hits
        col_total += n_seeds
        scenario_details[name] = {
            "tpr": hits / n_seeds,
            "hits": hits,
            "runs": n_seeds,
            "mean_latency_ms": (sum(lats) / len(lats)) if lats else 0.0,
        }

    def eval_safe(name: str, builder, count: int):
        nonlocal safe_false_runs, safe_total, max_hot_us, total_heap_allocs
        false_runs = 0
        for s in range(count):
            spec = builder(s)
            res = run_simulation(spec, seed=2000 + s)
            total_heap_allocs += res.total_heap_allocs
            max_hot_us = max(max_hot_us, res.max_steps1_7_us)
            p99_hot_samples.extend(res.steps1_7_samples_us)
            if any(not a.is_attack for a in res.alerts):
                false_runs += 1
        safe_false_runs += false_runs
        safe_total += count
        scenario_details[name] = {"fpr": false_runs / count, "false_runs": false_runs, "runs": count}

    eval_collision("S1", make_s1)
    eval_collision("S2", make_s2)
    eval_safe("S3", make_s3, n_seeds)
    eval_collision("S4", make_s4)
    eval_safe("S5", make_s5, n_seeds)

    # S6: 50/50 split
    s6_col_n = max(1, n_seeds // 2)
    s6_safe_n = max(1, n_seeds - s6_col_n)
    s6_hits = 0
    s6_lats = []
    for s in range(s6_col_n):
        spec = make_s6(s, True)
        res = run_simulation(spec, seed=3000 + s)
        total_heap_allocs += res.total_heap_allocs
        max_hot_us = max(max_hot_us, res.max_steps1_7_us)
        p99_hot_samples.extend(res.steps1_7_samples_us)
        deadline_ms = (spec.t_impact_s - 2.5) * 1000.0
        valid_alerts = [a for a in res.alerts if not a.is_attack]
        if any(a.delivered_ms <= deadline_ms for a in valid_alerts):
            s6_hits += 1
        for a in valid_alerts:
            s6_lats.append(a.e2e_latency_ms)
            latencies_ms.append(a.e2e_latency_ms)
    col_hits += s6_hits
    col_total += s6_col_n
    scenario_details["S6_col"] = {
        "tpr": s6_hits / s6_col_n,
        "hits": s6_hits,
        "runs": s6_col_n,
        "mean_latency_ms": (sum(s6_lats) / len(s6_lats)) if s6_lats else 0.0,
    }
    eval_safe("S6_safe", lambda s: make_s6(s, False), s6_safe_n)

    # S7
    for s in range(n_seeds):
        res = run_simulation(make_s7(s), seed=4000 + s)
        total_heap_allocs += res.total_heap_allocs
        max_hot_us = max(max_hot_us, res.max_steps1_7_us)
        p99_hot_samples.extend(res.steps1_7_samples_us)
        s7_rx += res.total_rx_packets
        s7_ecdsa += res.total_ecdsa_calls
        s7_peak_cbr = max(s7_peak_cbr, res.peak_cbr)
    ecdsa_savings = 1.0 - (s7_ecdsa / max(1, s7_rx))
    scenario_details["S7"] = {
        "rx_packets": s7_rx,
        "ecdsa_calls": s7_ecdsa,
        "ecdsa_savings": ecdsa_savings,
        "peak_cbr": s7_peak_cbr,
    }

    # S8
    for s in range(n_seeds):
        res = run_simulation(make_s8(s), seed=5000 + s)
        total_heap_allocs += res.total_heap_allocs
        max_hot_us = max(max_hot_us, res.max_steps1_7_us)
        p99_hot_samples.extend(res.steps1_7_samples_us)
        s8_attacks += res.attack_packets
        s8_corruptions += res.attack_alerts_or_corruptions
    sec_rejection = 1.0 - (s8_corruptions / max(1, s8_attacks))
    scenario_details["S8"] = {
        "attack_packets": s8_attacks,
        "attack_corruptions": s8_corruptions,
        "rejection_rate": sec_rejection,
    }

    # S9_50car (high-density collision threat + 48-car platoon)
    s9_n = min(n_seeds, 10)
    s9_hits = 0
    s9_lats: list[float] = []
    s9_peak_cbr = 0.0
    s9_min_tx_power_dbm = 22
    s9_max_n_active = 0
    for s in range(s9_n):
        spec = make_s9_50car(s)
        res = run_simulation(spec, seed=6000 + s)
        total_heap_allocs += res.total_heap_allocs
        max_hot_us = max(max_hot_us, res.max_steps1_7_us)
        p99_hot_samples.extend(res.steps1_7_samples_us)
        s9_peak_cbr = max(s9_peak_cbr, res.peak_cbr)
        s9_min_tx_power_dbm = min(s9_min_tx_power_dbm, res.min_tx_power_dbm)
        s9_max_n_active = max(s9_max_n_active, res.max_n_active)
        deadline_ms = (spec.t_impact_s - 2.5) * 1000.0
        threat_alerts = [
            a for a in res.alerts
            if not a.is_attack and a.rx_idx in (0, 1) and a.peer_id in (900, 901)
        ]
        if any(a.delivered_ms <= deadline_ms for a in threat_alerts):
            s9_hits += 1
        for a in threat_alerts:
            s9_lats.append(a.e2e_latency_ms)
    s9_tpr = s9_hits / max(1, s9_n)
    s9_max_lat_ms = max(s9_lats) if s9_lats else 0.0
    scenario_details["S9_50car"] = {
        "tpr": s9_tpr,
        "hits": s9_hits,
        "runs": s9_n,
        "mean_latency_ms": (sum(s9_lats) / len(s9_lats)) if s9_lats else 0.0,
        "max_latency_ms": s9_max_lat_ms,
        "peak_cbr": s9_peak_cbr,
        "min_tx_power_dbm": s9_min_tx_power_dbm,
        "max_n_active": s9_max_n_active,
    }

    # S10_100car (100-vehicle gridlock stress)
    s10_n = min(n_seeds, 5)
    s10_rx = 0
    s10_peak_cbr = 0.0
    s10_min_tx_power_dbm = 22
    s10_max_n_active = 0
    for s in range(s10_n):
        res = run_simulation(make_s10_100car(s), seed=7000 + s)
        total_heap_allocs += res.total_heap_allocs
        max_hot_us = max(max_hot_us, res.max_steps1_7_us)
        p99_hot_samples.extend(res.steps1_7_samples_us)
        s10_rx += res.total_rx_packets
        s10_peak_cbr = max(s10_peak_cbr, res.peak_cbr)
        s10_min_tx_power_dbm = min(s10_min_tx_power_dbm, res.min_tx_power_dbm)
        s10_max_n_active = max(s10_max_n_active, res.max_n_active)
    scenario_details["S10_100car"] = {
        "runs": s10_n,
        "rx_packets": s10_rx,
        "peak_cbr": s10_peak_cbr,
        "min_tx_power_dbm": s10_min_tx_power_dbm,
        "max_n_active": s10_max_n_active,
    }

    static_ram = check_static_ram_bytes()
    tpr = col_hits / max(1, col_total)
    fpr = safe_false_runs / max(1, safe_total)
    max_lat_ms = max(latencies_ms) if latencies_ms else 0.0
    p99_hot_us = float(np.percentile(p99_hot_samples, 99)) if p99_hot_samples else 0.0

    kpis = {
        "tpr": tpr,
        "fpr": fpr,
        "max_hot_path_us": max_hot_us,
        "p99_hot_path_us": p99_hot_us,
        "max_e2e_latency_ms": max_lat_ms,
        "ecdsa_savings": ecdsa_savings,
        "peak_cbr": s7_peak_cbr,
        "security_rejection_rate": sec_rejection,
        "heap_allocs": total_heap_allocs,
        "static_ram_bytes": static_ram,
    }
    passed = (
        tpr >= 0.995
        and fpr <= 0.01
        and p99_hot_us < 50.0
        and max_lat_ms < 100.0
        and ecdsa_savings >= 0.80
        and s7_peak_cbr < 0.30
        and sec_rejection >= 1.0
        and total_heap_allocs == 0
        and 0 <= static_ram < 65536
        and s9_tpr >= 0.99
        and len(s9_lats) > 0
        and s9_max_lat_ms < 100.0
        and s9_peak_cbr < 0.30
        and s9_min_tx_power_dbm <= 4
        and s10_peak_cbr < 0.30
        and s10_min_tx_power_dbm <= 0
        and s10_max_n_active >= 50
    )

    out = {"seeds": n_seeds, "all_passed": passed, "kpis": kpis, "scenarios": scenario_details}
    metrics_path = ROOT / "eval" / "metrics.json"
    metrics_path.parent.mkdir(parents=True, exist_ok=True)
    metrics_path.write_text(json.dumps(out, indent=2), encoding="utf-8")

    hist_path = ROOT / "eval" / "history.log"
    with hist_path.open("a", encoding="utf-8") as f:
        f.write(
            f"[{datetime.now().isoformat(timespec='seconds')}] seeds={n_seeds} passed={passed} "
            f"TPR={tpr:.4f} FPR={fpr:.4f} p99_hot={p99_hot_us:.2f}us lat={max_lat_ms:.2f}ms "
            f"savings={ecdsa_savings:.4f} CBR={s7_peak_cbr:.4f} sec={sec_rejection:.4f} "
            f"heap={total_heap_allocs} ram={static_ram}B\n"
        )

    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
