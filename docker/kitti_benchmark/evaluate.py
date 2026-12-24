"""Ground truth preparation and evaluation for the KITTI 10 m benchmark (Table I of the paper).

    evaluate.py init <pairs.txt> <pose folder> <calib folder> <initial.txt>
        relative lidar poses source -> target from the pose files, the start of the G-ICP refinement
    evaluate.py score <ground truth.txt> <result folder>
        success rate (< 2 m and < 5 deg), RTE and RRE over the successes, median time

The transforms are read from the output of kitti_benchmark; all errors are computed here.
"""
import sys
from pathlib import Path

import numpy as np

PAPER = {  # Table I: success [%], RTE [cm], RRE [deg]
    "kiss_gs_quatro": (100.00, 18.10, 0.94),
    "gicp_after_kiss": (100.00, 1.10, 0.02),
    "teaser_gs_so3": (99.64, 9.36, 0.59),
    "teaser_gs_quatro": (99.64, 13.15, 0.94),
    "gicp_identity": (37.95, 8.56, 0.22),
}
# Largest accepted RTE [cm] and RRE [deg]: paper + 20 %, wider for G-ICP. The success rate must be at least 99 %.
LIMITS = {"kiss_gs_quatro": (21.7, 1.13), "gicp_after_kiss": (3.0, 0.10)}
MIN_SUCCESS = 99.0


def homogeneous(values):
    """4 x 4 matrix from 12 numbers in row order."""
    return np.vstack([np.asarray(values, float).reshape(3, 4), [0, 0, 0, 1]])


def read_poses(path):
    """Camera poses of a KITTI pose file."""
    return [homogeneous(line.split()) for line in Path(path).read_text().splitlines()]


def read_transforms(path):
    """{(seq, source, target): (T, seconds, inliers)} from an output file of kitti_benchmark."""
    table = {}
    for line in Path(path).read_text().splitlines():
        t = line.split()
        table[(t[0], int(t[1]), int(t[2]))] = (
            homogeneous(t[3:15]),
            float(t[15]),
            int(t[16]),
        )
    return table


def write_initial(pairs, poses, calib, out):
    """Relative lidar poses inv(Tr) inv(P_target) P_source Tr."""
    cache = {}
    lines = []
    for line in Path(pairs).read_text().splitlines():
        seq, i, j = line.split()
        if seq not in cache:
            rows = (Path(calib) / f"{seq}.txt").read_text().splitlines()
            row = [r for r in rows if r.startswith("Tr")][0]
            cache[seq] = (
                read_poses(Path(poses) / f"{seq}.txt"),
                homogeneous(row.split()[1:]),
            )
        P, Tr = cache[seq]
        T = np.linalg.inv(Tr) @ np.linalg.inv(P[int(j)]) @ P[int(i)] @ Tr
        lines.append(" ".join([seq, i, j] + [f"{x:.9g}" for x in T[:3].ravel()]))
    Path(out).write_text("\n".join(lines) + "\n")


def errors(truth, estimate):
    """Translation error [m] and rotation error [deg]."""
    cosine = (np.trace(estimate[:3, :3].T @ truth[:3, :3]) - 1) / 2
    distance = np.linalg.norm(truth[:3, 3] - estimate[:3, 3])
    return distance, np.degrees(np.arccos(np.clip(cosine, -1, 1)))


def score(truth_file, folder):
    """Print the table; return 1 if the KISS-Matcher rows are outside the limits."""
    truth = {k: v[0] for k, v in read_transforms(truth_file).items()}
    print(
        f"{'method':<24}{'pairs':>6}{'success':>10}{'RTE cm':>8}{'RRE deg':>9}{'median s':>10}   Table I"
    )
    seconds = {}
    checks = []
    for file in sorted(Path(folder).glob("*.txt")):
        table = read_transforms(file)
        keys = [k for k in truth if k in table]
        e = np.array([errors(truth[k], table[k][0]) for k in keys])
        good = (e[:, 0] < 2) & (e[:, 1] < 5)
        success = 100 * good.mean()
        rte, rre = (
            (100 * e[good, 0].mean(), e[good, 1].mean())
            if good.any()
            else (np.nan, np.nan)
        )
        seconds[file.stem] = np.median([table[k][1] for k in keys])
        paper = PAPER.get(file.stem)
        text = "%.2f %%, %.2f cm, %.2f deg" % paper if paper else "-"
        row = f"{file.stem:<24}{len(keys):>6}{success:>8.2f} %{rte:>8.2f}{rre:>9.3f}{seconds[file.stem]:>10.4f}"
        print(f"{row}   {text}")
        if success > 90:
            for k, (et, er) in ((k, x) for k, x, ok in zip(keys, e, good) if not ok):
                print(
                    f"    failed: {k[0]} {k[1]}-{k[2]}: {et:.2f} m, {er:.2f} deg, {table[k][2]} inliers"
                )
        if file.stem in LIMITS:
            max_rte, max_rre = LIMITS[file.stem]
            checks.append(success >= MIN_SUCCESS and rte <= max_rte and rre <= max_rre)
    if "teaser_gs_so3" in seconds and "kiss_gs_quatro" in seconds:
        ratio = seconds["teaser_gs_so3"] / seconds["kiss_gs_quatro"]
        print(
            f"time of FPFH + TEASER++ / KISS-Matcher: {ratio:.2f} (paper: 14 Hz against 6 Hz, 2.3)"
        )
    if checks:
        print("accuracy near Table I:", "PASS" if all(checks) else "FAIL")
    return 0 if all(checks) else 1


if __name__ == "__main__":
    if sys.argv[1] == "init":
        write_initial(*sys.argv[2:6])
    else:
        sys.exit(score(sys.argv[2], sys.argv[3]))
