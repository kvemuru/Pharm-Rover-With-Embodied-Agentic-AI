"""Fit a distribution to repeated distance measurements at one real distance.

Take several measurements of the same object at the same real distance, for example:
    python3 /workspace/depth/ask_depth.py "red ball" --true 1.0    # repeat 10 times
Then read those measurements from depth_log.csv:
    python3 /workspace/depth/fit_distribution.py --true 1.0
    python3 /workspace/depth/fit_distribution.py --true 1.0 --last 10 --calibrated
Or pass the model distances directly:
    python3 /workspace/depth/fit_distribution.py --true 1.0 --model 1.38 1.41 1.40 ...

The model distances are fitted with a Gaussian. The full width at half maximum
(FWHM) is reported in meters and as a percentage of the real distance. A plot of
the histogram and the fitted distribution is saved under results/.
"""

import argparse
import csv
import math
import os

import numpy as np
from scipy.stats import norm

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "results", "depth_log.csv")
RESULTS = os.path.join(HERE, "results")
FWHM_PER_SIGMA = 2.0 * math.sqrt(2.0 * math.log(2.0))


def load_measurements(path, true_m, target, field, tolerance, last):
    try:
        with open(path, newline="") as f:
            rows = list(csv.DictReader(f))
    except OSError as error:
        raise SystemExit(f"Could not read {path}: {error}")
    selected = []
    for row in rows:
        if row.get("target_found") != "True":
            continue
        if not row.get("true_m") or not row.get(field):
            continue
        if abs(float(row["true_m"]) - true_m) > tolerance:
            continue
        if target and row.get("target", "").strip().lower() != target.strip().lower():
            continue
        selected.append(row)
    if not selected:
        raise SystemExit(f"No measurements at {true_m:g} m in {path}. "
                         "Run ask_depth.py with --true first.")
    model = selected[-1].get("model", "")
    same_model = [row for row in selected if row.get("model", "") == model]
    skipped = len(selected) - len(same_model)
    if last:
        same_model = same_model[-last:]
    values = np.array([float(row[field]) for row in same_model])
    return values, model, skipped


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--true", dest="true_m", type=float, required=True,
                        help="the real distance in meters")
    parser.add_argument("--model", nargs="+", type=float, default=None,
                        help="model distances in meters (default: read depth_log.csv)")
    parser.add_argument("--log", default=LOG, help="depth log to read")
    parser.add_argument("--target", default=None,
                        help="only use rows for this target, for example 'red ball'")
    parser.add_argument("--calibrated", action="store_true",
                        help="use the calibrated target_m instead of target_raw_m")
    parser.add_argument("--last", type=int, default=10,
                        help="use the last N matching measurements (0 = all)")
    parser.add_argument("--tolerance", type=float, default=1e-6,
                        help="how close a logged true distance must be, in meters")
    parser.add_argument("--bins", type=int, default=0,
                        help="histogram bins (0 = automatic)")
    parser.add_argument("--output", default=None, help="plot file to save")
    args = parser.parse_args()
    if args.last < 0:
        raise SystemExit("--last must be 0 (all) or a positive number.")

    field = "target_m" if args.calibrated else "target_raw_m"
    field_name = "target_m (calibrated)" if args.calibrated else "target_raw_m (raw)"
    if args.model:
        values = np.array(args.model, dtype=float)
        model = "given on the command line"
        field_name = "given values"
        skipped = 0
    else:
        values, model, skipped = load_measurements(
            args.log, args.true_m, args.target, field, args.tolerance, args.last)
    if len(values) < 3:
        raise SystemExit("Need at least 3 measurements to fit a distribution.")

    mean, sigma = norm.fit(values)
    if not np.isfinite(sigma) or sigma <= 0:
        raise SystemExit("All model distances are identical; cannot fit a width.")
    fwhm = FWHM_PER_SIGMA * sigma
    bias = mean - args.true_m
    bias_percent = 100.0 * bias / args.true_m
    fwhm_percent = 100.0 * fwhm / args.true_m
    standard_error = sigma / math.sqrt(len(values))

    output = args.output
    if output is None:
        os.makedirs(RESULTS, exist_ok=True)
        suffix = "calibrated" if args.calibrated else "raw"
        output = os.path.join(RESULTS, f"fit_distribution_{args.true_m:g}m_{suffix}.png")
    else:
        parent = os.path.dirname(os.path.abspath(output))
        os.makedirs(parent, exist_ok=True)

    bins = args.bins if args.bins > 0 else "auto"
    half_max = norm.pdf(mean, mean, sigma) / 2.0
    left, right = mean - fwhm / 2.0, mean + fwhm / 2.0
    pad = max(3.0 * sigma, 0.01 * max(abs(mean), abs(args.true_m), 1e-3))
    x = np.linspace(min(values.min(), args.true_m, left) - pad,
                    max(values.max(), args.true_m, right) + pad, 400)

    fig, ax = plt.subplots(figsize=(8, 4.8))
    ax.hist(values, bins=bins, density=True, alpha=0.55, color="#4c72b0",
            edgecolor="black", label=f"measurements (n={len(values)})")
    ax.plot(x, norm.pdf(x, mean, sigma), color="#c44e52", lw=2,
            label=f"Gaussian fit: mean = {mean:.3f} m, sigma = {sigma:.3f} m\n"
                  f"FWHM = {fwhm:.3f} m ({fwhm_percent:.1f} %)")
    ax.axvline(args.true_m, color="#2ca02c", ls=":", lw=2,
               label=f"real distance = {args.true_m:.2f} m")
    ax.axhline(half_max, color="gray", ls="--", lw=1)
    ax.hlines(half_max, left, right, color="#c44e52", lw=4, alpha=0.35)
    ax.annotate("", xy=(right, half_max), xytext=(left, half_max),
                arrowprops=dict(arrowstyle="<->", color="#c44e52", lw=1.5))
    ax.text(mean, half_max, f"  FWHM {fwhm:.3f} m", va="bottom", ha="center",
            color="#c44e52", fontsize=9)
    ax.set_xlabel("model distance (m)")
    ax.set_ylabel("probability density")
    ax.set_title(f"Model distance at real distance {args.true_m:.2f} m")
    ax.grid(True, alpha=0.25)
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(output, dpi=150)
    plt.close(fig)

    print(f"Model: {model}" + (f"   (skipped {skipped} from other models)" if skipped else ""))
    print(f"Measurements: {len(values)}   field: {field_name}")
    print(f"Real distance:        {args.true_m:.3f} m")
    print(f"Fitted mean:          {mean:.3f} m")
    print(f"Fitted sigma:         {sigma:.3f} m")
    print(f"FWHM:                 {fwhm:.3f} m   ({fwhm_percent:.1f} % of real distance)")
    print(f"Bias (mean - real):   {bias:+.3f} m   ({bias_percent:+.1f} %)")
    print(f"Standard error:       {standard_error:.3f} m")
    print(f"Range:                {values.min():.3f} to {values.max():.3f} m")
    print(f"Plot saved:           {output}")


if __name__ == "__main__":
    main()
