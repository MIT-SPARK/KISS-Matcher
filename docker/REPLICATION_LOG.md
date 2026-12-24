# Replication log

```yaml
venue: ICRA
year: 2025
repo: MIT-SPARK__KISS-Matcher
url: https://github.com/MIT-SPARK/KISS-Matcher
commit: 8b58b11
paper: "KISS-Matcher: Fast and Robust Point Cloud Registration Revisited"
languages: C++, Python
ros: ROS 2 Humble (folder ros/, not built; the image uses rclcpp for the authors' ground segmentation)
upstream_docker: none
replication_files: Dockerfile, docker/kitti_benchmark/ (kitti_benchmark.cpp, CMakeLists.txt, fetch_kitti.py, evaluate.py, run_benchmark.sh, kitti_10m_pairs.txt)
base_image: ros:humble-perception
gpu_required: "no"
data: "downloaded: 1112 single scans of KITTI odometry 08, 09, 10 (2.2 GB, range requests), SemanticKITTI poses (179 MB zip), example clouds of the repository (158 MB)"
demo: KITTI 10 m benchmark of Table I (30 pairs by default, all 556 with PAIRS=556), KISS-Matcher against FPFH + TEASER++, with and without G-ICP
run_command: "docker build -t kiss-matcher:kitti . && docker run --rm kiss-matcher:kitti"
result: success
result_detail: "KITTI 10 m benchmark, all 556 pairs, main + Patchwork + yaw solver: success 99.82 % (555/556) in both runs, RTE 19.6 and 20.0 cm, RRE 0.94 deg (Table I: 100 %, 18.10 cm, 0.94 deg); + G-ICP 99.82 %, 1.97 cm, 0.024 deg (100 %, 1.10 cm, 0.02 deg); 1.51x and 1.59x faster than FPFH + TEASER++ on 2 CPUs (paper 2.3x); preset criterion passed; without ground removal, which the library does not include, 98.02 %; MulRan and Kimera-Multi not run"
fixes: "newer pip and packaging for the Python bindings in the ROS base image; Patchwork header included before KISS-Matcher (macro NOT_ASSIGNED clash); cmake steps of make cppinstall run without sudo; system TBB; own benchmark program and evaluator, since none is published"
image_size: 3.45 GB
build_minutes: 6
work_minutes: 115
date: "2026-12-24"
```

## Summary

The files in this folder are a shorter version of the benchmark program used for the results below: the same methods and settings
for Table I, without the extra experiments (Figs. 7 and 8, map examples, Python bindings). The complete version is in the branch
`osrr-replication` of our fork, `OpenSourceRoboticsRepos/MIT-SPARK__KISS-Matcher`.

The row "Proposed" of Table I is reproduced with the current public code on the paper's own list of 556 KITTI pairs. One pair
fails where the paper has none, which is not a significant difference; the errors agree within 11 % (RTE) and 1 % (RRE).
Two settings are needed for that row, and the README does not list them: scans whose ground was removed with Patchwork, and the
yaw-only solver (`use_quatro=true`). The paper describes the first as "geometric suppression" (Section III.B) and names Patchwork
in the caption of Fig. 8; the second is in the author's files and commands of issue #32, not in the paper's description of
"Proposed". The library alone, on raw scans, reaches 98.02 %. KISS-Matcher was 1.5 to 1.6 times as fast as FPFH + TEASER++ on two CPUs; the paper has 2.3 on
a desktop i9. The MulRan and Kimera-Multi experiments and the learning-based baselines were not run.

## Repository

- C++17 core `cpp/kiss_matcher` (Faster-PFH, ROBIN k-core pruning, GNC and Quatro solvers), pybind11 bindings `python/`,
  examples `cpp/examples` (need PCL and TEASER++, open a viewer), ROS 2 SLAM package `ros/`.
- HEAD is `8b58b11` (13 Aug 2026), later than release v1.0.2. The paper is from September 2024, the first release, v0.1.0,
  from February 2025.
- The library has no ground removal. The paper's "geometric suppression" is Patchwork, another repository of the first author.
- No benchmark script: the Python README says "KITTI 10m Benchmark: TBU soon". In issue #32 the first author published the
  result files behind Table I (pair list and error of each pair) with the evaluation script, and wrote: "while optimizing for
  speed, I'm no longer able to reproduce that exact performance (I should fix this ASAP)".

## Steps

1. Read the paper (text, LaTeX source, page images) and the issues. Target: Table I, KITTI 10 m benchmark, 556 pairs.
1. Downloaded the result files of issue #32. My evaluator gives the published row from them: 556 pairs, 100.00 %, RTE 18.10 cm,
   RRE 0.944 deg; with G-ICP 1.10 cm, 0.021 deg. The folder and file names give the settings of the row
   "Proposed": normal radius 0.9 m, FPFH radius 1.5 m (3.0 and 5.0 times the voxel size of 0.3 m; the text of the paper says 3.5),
   ground suppression with distance threshold 0.125 m (the Patchwork default), and the yaw-only Quatro solver
   (file `Quatro_abs_errors.txt`). With the SO(3) solver the same files give 99.64 %, 15.13 cm, 0.918 deg.
1. Ground truth. The pair distances in the authors' files equal the SemanticKITTI poses for sequences 08 and 09 and the official
   KITTI poses for 10 (largest difference 0.0001 m). As the author describes, I refined them with PCL G-ICP ("GT-S").
   Independent check: the refined transforms published with GeoTransformer ("GT-G", 555 pairs) differ by a median of 2.9 cm and
   0.06 deg. Two of the GT-G transforms look wrong (08 59-78 has a height difference of 3.7 m between scans 9 m apart).
1. Data: 323 of the scans were already available locally; the other 789 were read out of the public KITTI archive with range requests. The
   80 GB file was not downloaded.
1. Wrote the pass criterion (02:40 on 24 Dec 2026, addendum on the poses 02:42, before the first registration at 02:49; a note on the loop test, not deciding, was appended at 03:12). Main, `use_quatro=true`,
   voxel 0.3 m, all else default, after Patchwork: **A** success >= 551/556 (a lower count differs from 556/556 at the 5 % level,
   Fisher), RTE at most 21.7 cm, RRE at most 1.13 deg (paper + 20 %). **B** the same + G-ICP: >= 551/556, at most 3 cm and 0.10 deg.
   **C** median time of FPFH + TEASER++ / KISS-Matcher >= 1.5 (paper: 14 Hz against 6 Hz). It was not changed.
1. Build problems, all solved in our own files:
   - `pip install ./python` in the image `ros:humble-perception`: `TypeError: canonicalize_name() got an unexpected keyword argument 'validate'`. The old `packaging` of that image enters pip's build environment; pip 25.3 and packaging 25.0 fix it.
     This is not a problem of the repository: its README upgrades pip first, and in a clean `ubuntu:22.04` container the
     package builds and installs with and without that step (checked on 24 Dec 2026).
   - Found in that check: after the README's source installation (`pip install -e python/` or `pip install ./python`) on a clean
     Ubuntu 22.04 without a system TBB, `import kiss_matcher` fails with `libtbb.so.12: cannot open shared object file`. The
     library is installed in `lib/` beside the extension, but the extension has no RPATH. `INSTALL_RPATH "$ORIGIN/lib"` in
     `python/CMakeLists.txt` fixes it. Our image was not affected, since it has the TBB of the system.
   - Patchwork included after KISS-Matcher does not compile: `FasterPFH.hpp` defines the macro `NOT_ASSIGNED`, which is a
     constant in Patchwork. Including Patchwork first solves it; so does a constant in the namespace `kiss_matcher` instead
     of the macro (both checked with minimal files).
   - `make cppinstall` calls sudo when `/.dockerenv` is absent, as in BuildKit; the Dockerfile runs its cmake steps directly.
     `USE_SYSTEM_TBB=ON`, so that PCL and KISS-Matcher share one TBB.
1. First smoke run, 4 pairs: speed ratio 1.43, below the limit of C, so the demo printed FAIL on those 4 pairs; accuracy was fine.
   The criterion is defined for the full list and was kept.
1. Full list, two runs of the main setting, plus other settings, FPFH + TEASER++ and G-ICP alone.
1. Extras: descriptor times, pruning times, loop test, map-level examples, unit tests of the bindings.

All containers ran with `--cpus=2` and no GPU, one at a time; builds with 2 jobs.

## Result

Table I, 556 pairs, success = below 2 m and 5 deg, ground truth GT-S.

| Method | Paper: success, RTE, RRE | Run 1 | Run 2 |
| --- | --- | --- | --- |
| **KISS-Matcher, ground removed, Quatro (criterion A)** | 100.00 %, 18.10 cm, 0.94 deg | 99.82 %, 19.59 cm, 0.936 deg | 99.82 %, 20.01 cm, 0.938 deg |
| **the same + G-ICP (criterion B)** | 100.00 %, 1.10 cm, 0.02 deg | 99.82 %, 1.97 cm, 0.024 deg | not run |
| the same without ratio test | - | not run | 100.00 %, 17.82 cm, 0.931 deg |
| parameters of the paper's text (3.5v, 0.99, 3000, 1.5v) | - | not run | 99.82 %, 20.02 cm, 0.939 deg |
| KISS-Matcher, ground removed, SO(3) solver | 99.64 %, 15.13 cm, 0.918 deg (author's files) | not run | 98.56 %, 18.37 cm, 1.063 deg |
| KISS-Matcher, raw scans, Quatro | - | 98.02 %, 13.88 cm, 0.939 deg | not run |
| KISS-Matcher, raw scans, SO(3) (library default) | - | not run | 98.02 %, 10.96 cm, 0.721 deg |
| FPFH + TEASER++ (our settings) | 99.64 %, 9.36 cm, 0.59 deg | 97.84 %, 16.38 cm, 0.883 deg | 98.38 %, 16.09 cm, 0.909 deg |
| FPFH + Quatro (our settings) | 99.64 %, 13.15 cm, 0.94 deg | not run | 100.00 %, 21.15 cm, 0.935 deg |
| G-ICP alone (our settings) | 37.95 %, 8.56 cm, 0.22 deg | not run | 2.52 %, 9.68 cm, 0.048 deg |

- Criterion A: passed in both runs. The failed pair is 08 3235-3246 each time (5 and 6 inliers), so it can be recognized as weak.
  The author's files have the same pair as a failure of another solver (FGR), so it is a hard one.
- Criterion B: passed. Our mean RTE is 0.9 cm above the paper's; the G-ICP settings of the authors are not published.
- Criterion C (speed ratio of the medians): 1.51 in run 1 and 1.59 in run 2, limit 1.5. Passed, but narrowly, and below the 2.3
  of the paper. Median times 0.374 s against 0.566 s, and 0.296 s against 0.469 s, on a loaded host with 2 CPUs.
- Against the independent ground truth GT-G: 552 of 555 in both runs, RTE 20.3 and 20.7 cm, RRE 0.94 deg. One of the three failures is the
  pair 08 59-78, where GT-G itself looks wrong.
- Pair by pair, our rotation errors correlate with those in the author's files (r = 0.99; translation 0.70). Much of this is
  expected: a yaw-only solver leaves the roll and pitch between the scans as error, so RRE says little about the matching.

Default demo of this folder, 30 pairs in a fresh container:

```
method                   pairs   success  RTE cm  RRE deg  median s   Table I
gicp_after_kiss             30  100.00 %    1.35    0.017    0.1310   100.00 %, 1.10 cm, 0.02 deg
kiss_gs_quatro              30  100.00 %   18.87    0.774    0.2279   100.00 %, 18.10 cm, 0.94 deg
kiss_raw_quatro             30  100.00 %   12.45    0.743    0.4167   -
teaser_gs_so3               30   96.67 %   12.40    0.731    0.3588   99.64 %, 9.36 cm, 0.59 deg
    failed: 10 1030-1041: 0.29 m, 6.33 deg, 13 inliers
time of FPFH + TEASER++ / KISS-Matcher: 1.57 (paper: 14 Hz against 6 Hz, 2.3)
accuracy near Table I: PASS
```

Other experiments, not part of the criterion:

| Experiment | Paper | Ours |
| --- | --- | --- |
| Fig. 8(a), FPFH / Faster-PFH, 1 thread, raw scans | 0.473 / 0.201 s = 2.35 | 0.444 / 0.212 s = 2.10 (93 scans) |
| the same, ground removed | 0.303 / 0.132 s = 2.30 | 0.259 / 0.126 s = 2.06 |
| the same, several threads, raw / ground removed | 4.5 / 4.8 (i9-13900) | 2.18 / 2.11 (2 threads) |
| Fig. 8(b), TEASER++ / k-core, 3000 correspondences | up to several orders of magnitude | 0.187 / 0.048 s = 3.9 (one map pair, solver included) |
| Fig. 7, loops of 10 to 12 m, voxel 0.1 / 0.3 / 0.5 m | 74.2 / 95.4 / 94.5 % (KITTI + MulRan) | 92.8 / 99.4 / 98.6 % (500 own pairs, KITTI 00 and 05) |

- The paper's times of Fig. 8(a) come from comments in its LaTeX source. Our first single-thread run gave a ratio of 1.24; it was
  invalid, because PCL still used two threads. It was repeated with `OMP_THREAD_LIMIT=1`.
- Fig. 7: the same order of the voxel sizes, but not the same pairs, so the percentages cannot be compared.
- Map-level examples of the repository, Python bindings, 3 runs each. Share of source voxels with a target
  voxel beside them, before and after: KITTI 07 to 00: 0.38, 0.57; KITTI 00 to KITTI-360 09: 0.19, 0.89 to 0.90; three HeLiPR pairs
  turned by 180 deg: 0.02 to 0.09, 0.76 to 0.87; VBR Colosseo: 0.36, 0.88 to 0.89. The overlap of the three runs differs by at most 0.05. These maps have no
  ground truth, and they are not the Kimera-Multi maps of Fig. 6. For VBR, the zip has a reference transform of the authors; it differs
  from ours by a 90 deg roll of the source and then agrees within 0.6 deg in rotation.
- Unit tests of the bindings: 7 of 7 pass.

## How to reproduce

```bash
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/MIT-SPARK__KISS-Matcher.git
cd MIT-SPARK__KISS-Matcher
docker build -t kiss-matcher:kitti .
docker run --rm kiss-matcher:kitti          # last 30 pairs of sequence 10, downloads about 120 MB
# all 556 pairs, 2.2 GB of scans kept in ./kitti
mkdir -p kitti
docker run --rm --user "$(id -u)" -e HOME=/tmp -e PAIRS=556 -e DATA=/data -e OUT=/data/out -v "$PWD/kitti:/data" kiss-matcher:kitti
# other settings of the first table
docker run --rm -e METHODS=kiss_gs_quatro_noratio,kiss_gs_so3,kiss_raw_so3,teaser_gs_quatro kiss-matcher:kitti
```

The program ends with PASS when the KISS-Matcher rows have a success rate of at least 99 % (the same limit as 551 of 556) and errors
within the limits of criteria A and B. The speed ratio is printed without a verdict, because it depends on the load of the machine.

## Limitations / notes

- Not run: MulRan (Figs. 5, 7, 8; the download needs a request form), Kimera-Multi maps (Fig. 6), the submap test, Fig. 1(b) with its
  20x at 200K points, all learning-based methods, STD, MapClosures, FPFH + FGR, and the ROS 2 SLAM package.
- Our FPFH + TEASER++ baseline uses the matcher of `cpp/examples` (at most 600 correspondences) and a noise bound of one voxel. The
  authors' settings are not published. It is less accurate than in the paper, so our numbers do not show that KISS-Matcher is
  more accurate than TEASER++. Its normal estimation runs on one thread, as in the authors' example code.
- G-ICP alone reaches 2.5 % here and 37.95 % in the paper. Is it our correspondence distance of 1.0 m? Not confirmed.
- Patchwork is the authors' own code at its current commit, `70a2854`, with the values of its `velodyne64.yaml` and a fixed sensor
  height. Its time is in neither pipeline.
- The library is not deterministic (issues #89 and #111), so counts can change by a pair or two between runs.
- The ground truth is a G-ICP result from KITTI poses, as in the paper. "+ G-ICP" is therefore compared with the same kind of
  algorithm, and its 1 to 2 cm are not an independent accuracy. Against GT-G it is 4.5 cm and 0.13 deg.
- Times were measured while other jobs ran on the host; only the ratios mean something.
- KITTI and SemanticKITTI data are under CC BY-NC-SA; nothing of them is in the image except the list of pair numbers.

## Check of this folder (2026-12-24)

The image of this folder was built from a fresh clone and run on all 556 pairs, a third run of the main setting:

```
method                   pairs   success  RTE cm  RRE deg  median s   Table I
gicp_after_kiss            556   99.82 %    2.00    0.023    0.1928   100.00 %, 1.10 cm, 0.02 deg
kiss_gs_quatro             556   99.82 %   19.96    0.936    0.3626   100.00 %, 18.10 cm, 0.94 deg
kiss_raw_quatro            556   98.02 %   13.95    0.942    0.6350   -
teaser_gs_so3              556   98.38 %   16.14    0.922    0.5583   99.64 %, 9.36 cm, 0.59 deg
time of FPFH + TEASER++ / KISS-Matcher: 1.54 (paper: 14 Hz against 6 Hz, 2.3)
accuracy near Table I: PASS
```

The refined ground truth is itself not exactly repeatable: between two refinements the translations differ by a median of 0.3 cm and
at most 11 cm. This may contribute to the 2 cm after G-ICP.

## Reviewer note (2026-12-24)

All twelve result files of the two full runs were evaluated again with a separate script: the numbers of successes, RTE, RRE and the two
speed ratios (1.51 and 1.59) agree with the tables above. The criterion is dated 02:40, before the first registration at 02:49, and was not changed.
`success` stands for Table I on KITTI, the main benchmark, which was run in full. The speed criterion passed narrowly, and
MulRan, the Kimera-Multi maps and the learning-based baselines were not run.
