#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plot W04 software pairing window comparison (1 / 5 / 15 ms)."""

import argparse
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim-json", required=True)
    ap.add_argument("--dual-json", required=True)
    ap.add_argument("--out-png", required=True)
    args = ap.parse_args()

    sim = json.load(open(args.sim_json, encoding="utf-8"))
    dual = json.load(open(args.dual_json, encoding="utf-8"))

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.4), dpi=130)
    for ax, title, data in [
        (axes[0], "Cloned DV20 (+5ms offset, drop 1/100, dup, restart)", sim),
        (axes[1], "Free-running live DV20 + 25fps replay (unsynced)", dual),
    ]:
        labels = [f"{w['window_ms']:.0f} ms" for w in data["windows"]]
        rates = [w["pair_rate"] * 100.0 for w in data["windows"]]
        bars = ax.bar(labels, rates, color=["#94a3b8", "#2563eb", "#16a34a"], width=0.55)
        ax.set_ylim(0, 112)
        ax.set_ylabel("Pair Rate (%)")
        ax.set_title(title, fontsize=10)
        ax.grid(axis="y", alpha=0.25)
        for b, r, w in zip(bars, rates, data["windows"]):
            ax.text(b.get_x() + b.get_width() / 2, r + 2.0,
                    f"{r:.1f}%\n({w['valid_pairs']})", ha="center", va="bottom", fontsize=8)

    fig.tight_layout()
    os.makedirs(os.path.dirname(args.out_png), exist_ok=True)
    fig.savefig(args.out_png)
    plt.close(fig)
    print(f"[SAVED] {args.out_png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
