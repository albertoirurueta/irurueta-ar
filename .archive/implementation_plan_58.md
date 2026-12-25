# Fit ErrorOptimizationCameraCalibrator with the block (Schur complement) Levenberg-Marquardt fitter

## Task summary

`ErrorOptimizationCameraCalibrator` fits the common parameters (intrinsic and distortion) and 6 pose parameters per view
with a dense Levenberg-Marquardt solver. Each pass costs O(N·M²) + O(M³), so it takes hours with 500 views. Each marker
depends only on the common parameters and on its own view, so the views can be eliminated with the Schur complement,
which makes a pass roughly linear in the number of views.

Source: GitHub issue #58
Base branch: develop
Evidence: text; target: pr

Decided by the user:

- **Reuse the block fitter of `irurueta-numerical`.** It already exists there (its issues #68 and #70) and is published
  in 1.9.0-SNAPSHOT. The four dependencies it was built with are upgraded together: `irurueta-numerical`
  1.9.0-SNAPSHOT, `irurueta-algebra` 1.8.0-SNAPSHOT, `irurueta-statistics` 1.5.0-SNAPSHOT and `irurueta-sorting`
  1.5.0-SNAPSHOT. All four must be released before `irurueta-ar` can be (the enforcer rule already checks it).

Choices made, open to change during review:

- **Each coordinate of a marker is a separate sample**, fitted with `BlockLevenbergMarquardtMultiDimensionFitter`. The
  block fitters need more samples than parameters. `QRPattern2D` has 4 markers per view against 6 parameters per view,
  so with one sample per marker every QR calibration would be rejected ("too few samples"). With two samples per
  marker the condition is `2N > M`.
- **The fitter gets half of the configured tolerance, so its meaning does not change.** The solver compares chi square
  divided by `samples - parameters`, and there are now two samples per marker, so the same tolerance would stop the fit
  earlier than today. Measured on 100 seeds: unscaled, one calibration (seed 80) stops at a focal length of 10292 px
  instead of 822 px and still reports convergence; with half the tolerance it matches the dense solver. The public
  default stays at 1e-4.
- **The public API does not change.** Only package-private members used by the tests change type.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "A pass of the fit no longer builds or solves a dense M x M system; its cost grows about linearly with the number of views." | code review (block fitter, no M-sized matrix or Jacobian) + performance: time per pass at 20, 100 and 500 views | Task 2, Task 5 | text |
| 2 | "`ErrorOptimizationCameraCalibratorBenchmarkTest` (`-Dbenchmark=true`) shows the time per pass for 20, 100 and 500 views before and after, and a 500 views calibration runs to convergence." | performance: benchmark table; the "before" figures are the ones already in the docs page | Task 3, Task 5, Task 7.2 | text |
| 3 | "Accuracy and non-convergence rate with 20 views are not worse than with the dense solver." | performance: non-convergence and defaults-grid cases, block against dense, same seeds and dependencies + unit test `fit_whenComparedWithDenseFitter_givesSameParameters` | Task 2.6, Task 5 | text |
| 4 | "The `testCalibrate*` cases use 100-500 views again, or the remaining limit is justified with the new measurements." | unit tests `calibrate_when*Pattern*` | Task 4 | text |
| 5 | "The \"Performance and convergence\" section of `camera-calibration.adoc` and `CHANGELOG.md` are updated." | review + Antora build (`/iru-update-docs`) | Task 7 | none |

## Current code state

- Stack: Java 21 library, Maven (no wrapper), single module, JUnit 5, Mockito, JaCoCo, Checkstyle, PMD/CPD, SpotBugs.
- `src/main/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibrator.java`:
  - `estimateRadialDistortion` (:507) builds `x` and `y` (N x 2, one marker per row), creates the evaluator, finds
    `unusablePoints`/`ignoredPoints`, and calls `fit(...)` once, or twice when the outliers change.
  - `fit(...)` (:698) creates `LevenbergMarquardtMultiVariateFitter`, and keeps the fitted or the initial parameters,
    whichever have the lower sum of squares. `fitter.getA()` is the array returned by the evaluator, modified in place.
  - `createEvaluator` (:875) returns the evaluator. It already computes a compact Jacobian (common parameters plus the
    6 of the view), copying them into `scratchParams` (size M), and then expands it into the dense 2 x M Jacobian.
  - `viewParamPos` (:257) holds the position of the first parameter of each view, or -1 without homography.
  - `closeFitPass()` (:1099) runs when sample 0 is evaluated, and drives progress and `fitPasses`.
  - `evaluateFunction` (:1202) evaluates a marker from the full parameters. `findIgnoredPoints` (:1134) also uses it.
- `irurueta-numerical` 1.9.0-SNAPSHOT, package `com.irurueta.numerical.fitting`:
  - `BlockLevenbergMarquardtMultiDimensionFitter(evaluator, Matrix x, double[] y, double sig, int numCommon,
    int[] blockSizes, int[] sampleBlocks)`. It throws `IllegalArgumentException` for an invalid structure and
    `FittingException` from `fit()` for "too few samples", "too many iterations", "singular system for block b" and
    "singular reduced system of common parameters".
  - `BlockLevenbergMarquardtMultiDimensionFunctionEvaluator.evaluate(i, block, point, commonParams, blockParams,
    commonDerivatives, blockDerivatives)` returns the value. Its arrays are reused between calls, and every element of
    both derivative arrays must be written on each call.
  - Its iteration loop, damping and convergence test are the ones of the dense solver. It solves with Cholesky, and
    treats a pivot below 1e-13 of its diagonal as singular, which is stricter than the Gauss-Jordan of the dense one.
- Other users of the fitters are the refiners of `com.irurueta.ar.epipolar.refiners`, which keep the dense fitter. None
  of them reads `getChisq()`, whose value changed in 1.9.0-SNAPSHOT.
- Tests: `ErrorOptimizationCameraCalibratorTest` (97 tests, about 40 s) uses the evaluator or `fit(...)` in
  `estimateRadialDistortion_whenSomeMarkersGoToInfinity_ignoresThem`, `dataFromParams_whenParamsComeFromData_restoresData`,
  `evaluate_whenComparedWithFiniteDifferences_returnsMatchingJacobian`,
  `fit_whenStartingFromPerturbedGroundTruth_converges`, `fit_whenNotConverged_keepsLowestSumOfSquares` and
  `fit_whenMeanDistanceIsHigherButSumOfSquaresIsLower_keepsFit`. The views are set by `MIN_NUM_SAMPLES` = 20 and
  `MAX_NUM_SAMPLES` = 30 (:123), and shared by all `calibrate_when*Pattern*` tests, including the ones without
  distortion, which do not run the fit.
- Checked before writing this plan, in a scratch copy:
  - with the four dependencies upgraded and no other change, the full suite passes (3208 tests, 0 failures, 3 skipped);
  - a prototype of Group 2 converges with 500 views. Times taken with other processes running, so only indicative
    (seed 1, 0.5 px, defaults, tolerance not scaled):

    | Views | M | Passes | Time per pass | Total | Dense time per pass (docs) |
    |---|---|---|---|---|---|
    | 20 | 125 | 546 | 12 ms | 6.6 s | 15 ms |
    | 100 | 605 | 74 | 54 ms | 4.2 s | 1.40 s |
    | 200 | 1205 | 66 | 107 ms | 7.5 s | not measured |
    | 500 | 3005 | 78 | 235 ms | 19.6 s | 513 s |

  - the same prototype against the dense solver, both with the upgraded dependencies: 100 calibrations with 20 views,
    0.5 px, simulation and estimator seeds 0-99, 1000 iterations and default tolerance. This is the baseline of
    criterion 3:

    | Solver | Not converged | Median passes | Median f error | Median pp error | Median k1 error | Total passes |
    |---|---|---|---|---|---|---|
    | dense | 2 (seed 28 singular, seed 34 iteration limit) | 122.5 | 1.0603% | 5.9078 px | 2.1599% | 23198 |
    | block, tolerance not scaled | 2 (same seeds and causes) | 122 | 1.0515% | 5.9079 px | 2.1709% | 21682 |
    | block, half the tolerance | 2 (same seeds and causes) | 120.5 | 1.0604% | 5.9073 px | 2.1604% | 23116 |

    With half the tolerance, only seed 36 differs from the dense solver by more than 0.001 px in the fitted error, and it
    is lower (1.1067 against 1.1163 px).

## Implementation steps

### Group 1 — Dependencies

Parallelizable: yes (single task)

- [x] Task 1. Upgrade the irurueta dependencies _(java)_ — no Java changes; line coverage 94.197% (9480/10064), branch
  86.122% (2507/2911), no Checkstyle/PMD/CPD/SpotBugs findings.
  - [x] Task 1.1. In `pom.xml`, set `irurueta-statistics` and `irurueta-sorting` to 1.5.0-SNAPSHOT, `irurueta-algebra` to
    1.8.0-SNAPSHOT and `irurueta-numerical` to 1.9.0-SNAPSHOT. `irurueta-geometry` stays at 1.7.0-SNAPSHOT. Done: `pom.xml` updated.
  - [x] Task 1.2. In `CLAUDE.md`, update the "Current irurueta dependencies" versions, add
    `BlockLevenbergMarquardtMultiDimensionFitter` to the fitters of `irurueta-numerical`, and update the "Snapshot
    versions" sentence that says only `irurueta-geometry` and `irurueta-numerical` are snapshots. Done: `CLAUDE.md` updated.
  - [x] Task 1.3. Check that the published snapshots are enough for CI, with an empty local repository (see "Snapshot
    versions" in `CLAUDE.md`): `BlockLevenbergMarquardtMultiDimensionFitter` must be in the published
    `irurueta-numerical` jar. Done: checked with an empty local repository: class present in published numerical 1.9.0-20261224.143447-5, test-compile succeeds.
  - [x] Task 1.4. Run the full test suite through the `iru-gate-runner` agent. Done: 3208 run, 0 failures, 3 skipped.

### Group 2 — Block solver

Parallelizable: yes (single task; depends on Group 1)

- [x] Task 2. Fit with `BlockLevenbergMarquardtMultiDimensionFitter` _(java)_ — implemented in
  `ErrorOptimizationCameraCalibrator.java`; tests in `ErrorOptimizationCameraCalibratorTest.java` (104 run, 0 failures) and
  `CalibrationSimulation.java`. Full suite 3215 run, 0 failures, 3 skipped; class coverage line 90.98% (484/532), branch
  82.52% (170/206); no Checkstyle (main and test)/PMD/CPD/SpotBugs findings; `mvn site` BUILD SUCCESS.
  - Deviations: the dense comparison uses 12 noisy simulated views and a 1e-5 relative tolerance; the fitter tolerance
    is floored at `Double.MIN_VALUE`.
  - Guard checked: without the tolerance halving, `calibrate_whenConvergenceIsSlow_doesNotStopEarly` fails (focal length
    10292 px instead of 800).
  - For Task 7.1: QR calibrations often do not converge. Seeds 1-20, 20 views, 0.5 px, QR code 0.4 m wide: block 6/20
    converged, dense 11/20; fitted error of the block solver is never higher than the dense one.
  - [x] Task 2.1. In `ErrorOptimizationCameraCalibrator`, make `createEvaluator` return a
    `BlockLevenbergMarquardtMultiDimensionFunctionEvaluator`. Sample `r` is coordinate `r % 2` of marker `r / 2`.
    - Both coordinates come from a single evaluation of the marker, so a pass does not project each marker twice. Keep
      the last evaluated marker, its result and its compact Jacobian. Reuse them only when the marker **and the values**
      of the common and view parameters are the same (compare with a copy, because the solver reuses its arrays).
    - Copy the matching row of the compact Jacobian into `commonDerivatives` and `blockDerivatives`, writing every
      element, zeros included, for ignored and unevaluable markers.
    - Keep the current behaviour: ignored markers give no error, unevaluable ones give `UNEVALUABLE_RESIDUAL` during a
      fit, `closeFitPass()` runs once per pass (sample 0) and `accumulateChiSq` once per marker.
  - [x] Task 2.2. Remove `scratchParams` and everything else of size M that is touched once per marker. Split
    `evaluateFunction` so that it takes the compact parameters and the position of the view in them, and let
    `findIgnoredPoints` call it with the full parameters.
  - [x] Task 2.3. Replace `viewParamPos` with, or derive from it, the block of each sample (views without homography have
    none), and keep the number of common parameters in a field set by `createEvaluator`.
  - [x] Task 2.4. In `fit(...)`, keep the signature `fit(evaluator, x, y, idealFallbackPatternMarkers)` with the N x 2
    matrices, and build from them the 2N samples, the block sizes (6 for each view with homography) and the block of
    each sample. Extract it into a private method that creates the fitter. An `IllegalArgumentException` caused by an
    invalid structure, for example no views, must not escape `calibrate()`: record it in `fitFailureMessage` and return
    false, as today with the `FittingException` of the constructor. Pass
    `levenbergMarquardtTolerance / Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH` to `setTol`, with a comment that says
    why. `closeFitPass()` keeps using the configured tolerance.
  - [x] Task 2.5. Update the Javadoc of the class, `isFitConverged()` (a singular system is now one of the views or the
    reduced one), `getNumFitParameters()` (no dense matrix any more) and `fit(...)`. Do not change the measured rates yet
    (Task 6).
  - [x] Task 2.6. Tests in `ErrorOptimizationCameraCalibratorTest`:
    - adapt the six tests listed in "Current code state" to the new evaluator. The Jacobian test keeps checking every
      common and view parameter against central differences, for both coordinates;
    - `fit_whenComparedWithDenseFitter_givesSameParameters`: wrap the block evaluator into a
      `LevenbergMarquardtMultiDimensionFunctionEvaluator` that expands the derivatives, fit the same perturbed and noisy
      data with both fitters, and compare all the parameters;
    - `evaluate_whenParametersChangeBetweenCoordinates_doesNotReuseMarker`: evaluate coordinate 0, change a parameter in
      the same array, and check that coordinate 1 uses the new value;
    - `calibrate_whenConvergenceIsSlow_doesNotStopEarly`: `CalibrationSimulation(80, 20, 0.5)` with estimator seed 80 and
      the defaults converges to a focal length within 5% of the true one (it guards the tolerance scaling);
    - `fit_whenTooFewSamples_keepsInitialParameters`: with fewer samples than parameters, `isFitConverged()` is false,
      the initial parameters are kept and `getFitFailureMessage()` is set;
    - `calibrate_whenQrPatternWithNoise_improvesReprojectionError`: a seeded QR calibration with 20 views runs the fit and
      lowers the sum of squares. With the dense solver its degrees of freedom were negative.
  - [x] Task 2.7. Run `ErrorOptimizationCameraCalibratorTest`, its coverage (at least 80% of lines) and the quality gates
    through `iru-gate-runner`, against a baseline taken before the change. Then run
    `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'`, which also checks the Javadoc of private members.

### Group 3 — Benchmark and views of the tests

Parallelizable: yes — Task 3 edits only `ErrorOptimizationCameraCalibratorBenchmarkTest.java` and Task 4 only
`ErrorOptimizationCameraCalibratorTest.java` (both depend on Group 2)

- [x] Task 3. Run the 500 views case of the benchmark to convergence _(java)_ — `ErrorOptimizationCameraCalibratorBenchmarkTest.java`; edited case runs; full suite 3215 run, 0 failures, 3 skipped; no Checkstyle (main and test)/PMD/CPD/SpotBugs findings. Trial run in a scratch copy under load (not for publication): 20/100/500 views converged, 549/76/82 passes, 10.4/43.5/197.5 ms per pass, 519/435/395 µs per pass and view.
  - [x] Task 3.1. In `calibrate_whenViewCountVaries_recordsTimeAndConvergence`, measure 20, 100 and 500 views in the same
    way. Remove the capped and extrapolated case with its constants (`CAPPED_ITERS`, `CAPPED_VIEWS`,
    `EXTRAPOLATION_VIEWS`) and the comments about the dense solver.
  - [x] Task 3.2. Add the time per pass and view (µs) to that table, so that linear growth can be read directly.
- [x] Task 4. Use 100-500 views in the calibration tests again _(java)_ — `ErrorOptimizationCameraCalibratorTest.java`:
  `MIN_NUM_SAMPLES` = 100, `MAX_NUM_SAMPLES` = 500, `TIMES` = 10 (unchanged), `FIT_MAX_ITERS` removed. Full suite 3215
  run, 0 failures, 3 skipped (a first run had one failure in the unrelated, unseeded
  `LMedSRobustSinglePoint3DTriangulatorTest.triangulate_whenViewsContainOutliers_returnsExpectedPoint`, which passed on
  the rerun); class coverage line 91.73% (488/532), branch 85.92% (177/206); total line 94.30%, branch 86.21%; no
  Checkstyle/PMD/CPD/SpotBugs findings.
  - Class runtime (surefire seconds, 104 tests; 10 cores, `uptime` 1-minute load): 20-30 views 67.3 (load 17 to 80),
    20.9 (9 to 8), 26.9 (7 to 6); 100-500 views 28.9 (73 to 47), 21.8 (11 to 9), 28.5 (8 to 7).
  - Five runs with 100-500 views, all 104 tests passed: 21.7, 20.7, 18.3, 18.7, 19.5 s (load 6 to 3).
  - The runtime does not grow because, in the tests with distortion, the fit stops at a singular system of one view
    and the initial estimate is kept (their cameras see the pattern from very far). Temporary probe, one run each:
    block with 100-500 views 30 of 30 fits singular on pass 1; block with 20-30 views 29 of 30 singular (passes 1 to
    295), 1 converged; dense (HEAD) with 20-30 views 9 of 30 converged, 20 singular, 1 iteration limit. The tests
    pass in all cases because their assertions hold for the initial estimate.
  - [x] Task 4.1. Measure the class with `MIN_NUM_SAMPLES` = 100 and `MAX_NUM_SAMPLES` = 500, and remove `FIT_MAX_ITERS`
    and its two uses if the runtime allows it.
  - [x] Task 4.2. Rule: the class (about 40 s today) must stay under about 3 minutes. If it does not, reduce first the
    repetitions (`TIMES`) of the tests that run the fit, then keep `FIT_MAX_ITERS`, and only then lower the maximum number
    of views, never below 100. Replace the Javadoc of the constants, which describes the dense solver, with the new
    measurements and the reason for any remaining limit.
  - [x] Task 4.3. These tests use unseeded random data. Run the class 5 times and check that none fails.

### Group 4 — Measurements

Parallelizable: yes (single task; depends on Group 3)

- [x] Task 5. Measure the block solver against the dense one
  - [x] Task 5.1. Run the time and convergence case alone, with nothing else running, because its times are published.
    Check that a 500 views calibration converges, and that the time per pass and view is about constant.
  - [x] Task 5.2. Run the non-convergence and the defaults grid cases. They can run at the same time in separate copies
    of the repository, because their counts do not depend on the load. Medians of time taken this way are not published.
    Check in each copy that the compiled class uses the block fitter (`javap -c`) before trusting its numbers.
  - [x] Task 5.3. Compare with the dense solver at 20 views, seeds 0-99, against the dense row of the table in "Current
    code state". Add the per-run medians to the non-convergence table of the benchmark if they are missing. Criterion 3 is met when, with the defaults, the block solver has no more non-converged runs, and
    median focal length, principal point and k1 errors no more than 1% (relative) above the dense ones. If not, stop and
    report it, instead of changing the defaults.
  - [x] Task 5.4. Write the numbers in the progress note of this task, for Tasks 6 and 7.

  Progress note (all numbers measured 2026-12-25 on this 10-core Mac, JBR 21.0.10). Task 5 is done; criterion 3 is MET.
  The only repository change is in `ErrorOptimizationCameraCalibratorBenchmarkTest.java`: the non-convergence table now
  has median passes and median f, pp and k1 errors (first attempt of every calibration that did not fail, converged or
  not). No main code, defaults or other tests changed. Test sources compile; no Checkstyle (main and test), PMD, CPD or
  SpotBugs findings. The full suite was not run again (the edited class is skipped without `-Dbenchmark=true`). No new
  files, so no license headers were generated.

  - Time and convergence, published figures (run 5 of 5, run alone; circles, 0.5 px, defaults, seed 1; `javap -c`: block
    fitter). `uptime` 1-minute load 2.23 before, 2.22 after:

    | views | N (markers) | M (parameters) | total ms | fit ms | passes | ms/pass | µs/pass/view | converged | initial err (px) | fitted err (px) | f err (%) | pp err (px) | k1 err (%) |
    |---|---|---|---|---|---|---|---|---|---|---|---|---|---|
    | 20 | 880 | 125 | 3001 | 2974 | 549 | 5.42 | 270.9 | true | 5.5413 | 0.5922 | 0.6182 | 7.4398 | 0.3121 |
    | 100 | 4400 | 605 | 1934 | 1836 | 76 | 24.16 | 241.6 | true | 3.2133 | 0.6008 | 1.3743 | 3.9998 | 3.0792 |
    | 500 | 22000 | 3005 | 9401 | 9077 | 82 | 110.70 | 221.4 | true | 6.2314 | 0.6042 | 0.1425 | 1.0481 | 1.2266 |

  - All 5 timing runs (passes and errors identical in all; 500 views converged in all). Other programs that were not ours
    loaded the machine during runs 1 to 3 (Android Studio and an `npm ci`, Spotlight, another project's Java builds):

    | run | load before -> after (1 min) | ms/pass 20 / 100 / 500 | µs/pass/view 20 / 100 / 500 | total ms 20 / 100 / 500 |
    |---|---|---|---|---|
    | 1 | 2.27 -> 8.63 | 5.77 / 28.19 / 117.95 | 288.5 / 281.9 / 235.9 | 3205 / 2239 / 10045 |
    | 2 | 8.63 -> 16.15 | 9.33 / 34.30 / 122.05 | 466.4 / 343.0 / 244.1 | 5164 / 2806 / 10434 |
    | 3 | 7.76 -> 6.55 | 7.63 / 29.89 / 137.16 | 381.4 / 298.9 / 274.3 | 4244 / 2393 / 11584 |
    | 4 | 2.86 -> 2.73 | 5.32 / 24.21 / 111.26 | 266.0 / 242.1 / 222.5 | 2948 / 1944 / 9456 |
    | 5 | 2.23 -> 2.22 | 5.42 / 24.16 / 110.70 | 270.9 / 241.6 / 221.4 | 3001 / 1934 / 9401 |

  - Duration of the whole benchmark (`mvn test -Dtest=ErrorOptimizationCameraCalibratorBenchmarkTest -Dbenchmark=true`,
    block solver, all three cases): 12 min (720 s wall clock, 718.0 s of tests), with the single-threaded dense run at the
    same time; load 2.15 at start, 3.39 at end. Its time case gave 5.84 / 26.64 / 122.10 ms per pass (not published).
    The dense non-convergence and grid cases alone took 56 min (3346 s), so their times are not comparable.

  - Non-convergence, block (whole benchmark run):

    | views | runs | not converged | calibration failed | iteration limit | singular matrix | other | retry converges (3 attempts) | total passes (retries included) | median passes | median f err (%) | median pp err (px) | median k1 err (%) | digest of passes |
    |---|---|---|---|---|---|---|---|---|---|---|---|---|---|
    | 12 | 100 | 2 | 0 | 2 | 0 | 0 | 2 | 28252 | 134.0 | 1.4613 | 8.7213 | 3.2607 | da61b6d1 |
    | 20 | 100 | 2 | 0 | 1 | 1 | 0 | 2 | 23318 | 120.5 | 1.0604 | 5.9073 | 2.1604 | 2e8d63fd |

    Dense (HEAD calculator, same upgraded dependencies and seeds; `javap -c`: `LevenbergMarquardtMultiVariateFitter`).
    Its total passes and digests equal the ones of the current docs page (20 views: 23405, 49c2345f; 12 views: 28486,
    dd8bb181):

    | views | runs | not converged | calibration failed | iteration limit | singular matrix | other | retry converges (3 attempts) | total passes (retries included) | median passes | median f err (%) | median pp err (px) | median k1 err (%) | digest of passes |
    |---|---|---|---|---|---|---|---|---|---|---|---|---|---|
    | 12 | 100 | 2 | 0 | 2 | 0 | 0 | 2 | 28486 | 136.0 | 1.4613 | 8.7063 | 3.2606 | dd8bb181 |
    | 20 | 100 | 2 | 0 | 1 | 1 | 0 | 2 | 23405 | 122.5 | 1.0603 | 5.9078 | 2.1599 | 49c2345f |

    Runs that did not converge (the table is the same, row for row, for both solvers):

    | views | seed | reason | initial f err (px) | initial mean err (px) | passes | retry converges |
    |---|---|---|---|---|---|---|
    | 12 | 24 | iteration limit | 24238.436 | 424.9549 | 2002 | true |
    | 12 | 34 | iteration limit | 6326.527 | 34.8998 | 1001 | true |
    | 20 | 28 | singular matrix | 420.865 | 46.1312 | 1 | true |
    | 20 | 34 | iteration limit | 6326.527 | 36.3890 | 1001 | true |

  - Criterion 3 (20 views, seeds 0-99, defaults), block against dense: not converged 2 against 2 (same seeds 28
    singular and 34 iteration limit); median f error 1.0604% against 1.0603% (+0.008% relative); median pp error 5.9073
    against 5.9078 px (-0.008%); median k1 error 2.1604% against 2.1599% (+0.025%); median passes 120.5 against 122.5;
    total passes 23318 against 23405. All errors are within the 1% limit. The dense figures equal the dense row of "Current
    code state" except total passes (23405 here, 23198 there; the block row there has 23116 against 23318 here).
    Per seed, only seed 36 differs by more than 0.001 px in fitted error, and block is lower (1.1067 against 1.1163 px).
    12 views: not converged 2 against 2 (seeds 24 and 34), median errors f +0.005%, pp +0.17%, k1 +0.001% relative, no
    seed differs by more than 0.001 px.

  - Defaults grid, block (20 views, 30 seeds per row; median total ms is not for publication). Rule winner: tolerance
    1e-04, 1000 iterations (row 10), the current defaults:

    | tolerance | max iters | not converged | median total ms | median passes | median f err (%) | median pp err (px) | median k1 err (%) | meets rule |
    |---|---|---|---|---|---|---|---|---|
    | 1e-12 | 1000 | 1 | 1134 | 188 | 0.9314 | 4.9220 | 2.1744 | true |
    | 1e-12 | 200 | 5 | 1167 | 188 | 1.0596 | 6.9931 | 2.7110 | false |
    | 1e-12 | 100 | 13 | 970 | 158 | 1.5321 | 8.3682 | 3.2570 | false |
    | 1e-09 | 1000 | 1 | 942 | 153 | 0.9316 | 4.9234 | 2.1744 | true |
    | 1e-09 | 200 | 5 | 944 | 153 | 1.0596 | 6.9933 | 2.7113 | false |
    | 1e-09 | 100 | 11 | 875 | 139 | 1.5321 | 8.3681 | 3.2570 | false |
    | 1e-06 | 1000 | 1 | 896 | 145 | 0.9316 | 4.9234 | 2.1744 | true |
    | 1e-06 | 200 | 5 | 892 | 145 | 1.0596 | 6.9933 | 2.7113 | false |
    | 1e-06 | 100 | 11 | 842 | 137 | 1.5321 | 8.3681 | 3.2571 | false |
    | 1e-04 | 1000 | 1 | 862 | 139 | 0.9316 | 4.9250 | 2.1748 | true |
    | 1e-04 | 200 | 5 | 863 | 139 | 1.0326 | 6.8974 | 2.6697 | false |
    | 1e-04 | 100 | 11 | 825 | 134 | 1.5324 | 8.3696 | 2.8756 | false |
    | reference (other estimator seeds) |  | 1 | 1151 | 208 | 0.6618 | 4.8032 | 2.1348 | spread of the initial estimate only |

    Defaults grid, dense (same seeds; same winner, and the same number of non-converged runs in every row):

    | tolerance | max iters | not converged | median total ms | median passes | median f err (%) | median pp err (px) | median k1 err (%) | meets rule |
    |---|---|---|---|---|---|---|---|---|
    | 1e-12 | 1000 | 1 | 5607 | 184 | 0.9315 | 4.9223 | 2.1745 | true |
    | 1e-12 | 200 | 5 | 5501 | 184 | 1.0596 | 6.9936 | 2.7115 | false |
    | 1e-12 | 100 | 13 | 4565 | 152 | 1.5320 | 8.3677 | 3.2570 | false |
    | 1e-09 | 1000 | 1 | 4550 | 152 | 0.9314 | 4.9231 | 2.1744 | true |
    | 1e-09 | 200 | 5 | 4564 | 152 | 1.0596 | 6.9933 | 2.7109 | false |
    | 1e-09 | 100 | 11 | 4314 | 144 | 1.5320 | 8.3676 | 3.2568 | false |
    | 1e-06 | 1000 | 1 | 4423 | 147 | 0.9315 | 4.9226 | 2.1744 | true |
    | 1e-06 | 200 | 5 | 4424 | 147 | 1.0596 | 6.9936 | 2.7113 | false |
    | 1e-06 | 100 | 11 | 4149 | 138 | 1.5320 | 8.3676 | 3.2568 | false |
    | 1e-04 | 1000 | 1 | 4402 | 141 | 0.9317 | 4.9230 | 2.1742 | true |
    | 1e-04 | 200 | 5 | 4243 | 141 | 1.0326 | 6.8954 | 2.6693 | false |
    | 1e-04 | 100 | 11 | 4082 | 135 | 1.5324 | 8.3685 | 2.8760 | false |
    | reference (other estimator seeds) |  | 1 | 6604 | 218 | 0.6621 | 4.8045 | 2.1347 | spread of the initial estimate only |

    Defaults row (1e-04, 1000), block against dense: f 0.9316 against 0.9317%, pp 4.9250 against 4.9230 px (+0.04%),
    k1 2.1748 against 2.1742% (+0.03%), not converged 1 against 1.

  - Not covered by criterion 3 and unfavourable to the block solver (found in Groups 2 and 3, not measured again here; do
    not leave out of the documentation where relevant): QR patterns, seeds 1-20, 20 views, converged 6/20 block against
    11/20 dense; random cameras of the unit tests, 20-30 views, 1/30 converged block against 9/30 dense (block reports a
    singular view system more often).

### Group 5 — Documentation

Parallelizable: yes — Task 6 edits only `ErrorOptimizationCameraCalibrator.java`, Task 7 only `CHANGELOG.md` and `docs/`
(both depend on Group 4)

- [x] Task 6. Update the measured rates in the Javadoc _(java)_ — `ErrorOptimizationCameraCalibrator.java` (comments only): `isFitConverged()` rates, causes, QR and far-view limits; tolerance comment now says about a quarter fewer passes. Full suite 3215 run, 0 failures, 3 skipped; class coverage line 90.60% (482/532), branch 82.04% (169/206); total line 94.29%, branch 85.94%; no Checkstyle (main and test)/PMD/CPD/SpotBugs findings; `mvn site` BUILD SUCCESS. License header already present.
  - [x] Task 6.1. Update the non-convergence rate and its causes in `isFitConverged()`, and the comment of
    `DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE` if the grid no longer supports it.
  - [x] Task 6.2. Run `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` and check that it ends in `BUILD SUCCESS`.
- [x] Task 7. Document the change — `CHANGELOG.md`, `camera-calibration.adoc` (also added `:stem: latexmath`), `whats-new.adoc`; Antora build succeeds with no errors or warnings.
  - [x] Task 7.1. `CHANGELOG.md` `[Unreleased]`, **Changed**: the block solver and what it means for 100-500 views, the
    calibrations with few markers per view (QR patterns) that are now fitted with positive degrees of freedom, and the
    four dependency versions, updating the existing entry about dependencies (#58).
  - [x] Task 7.2. Run `/iru-update-docs` for `docs/modules/ROOT/pages/calibration/camera-calibration.adoc`, section
    "Performance and convergence":
    - describe the arrow structure and the Schur complement, with the new cost per pass;
    - a table of time per pass before (dense, the figures already published) and after, for 20, 100 and 500 views, and the
      total time and passes after;
    - replace the advice to use few views and the paragraph that says the sparse step is not implemented;
    - update the defaults grid, the non-convergence rates and the duration of the benchmark.
  - [x] Task 7.3. Add the change to the Unreleased section of `docs/modules/ROOT/pages/whats-new.adoc`.
