# Measure and tune the fit of ErrorOptimizationCameraCalibrator (time, defaults, convergence)

## Task summary

#47 / #54 made `ErrorOptimizationCameraCalibrator` run its Levenberg-Marquardt fit, but four points from the review
were left open: how long a calibration takes and whether the defaults (1000 iterations, tolerance 1e-12) are right,
how often the fit does not converge from a poor initial estimate, a fitting progress that barely moves and then jumps
to 1, and a fallback that compares the mean distance while the solver minimizes the sum of squared distances. Measure
the first two, fix the last two, and document the results.

Source: GitHub issue #55
Base branch: develop
Evidence: text; target: pr

Decided by the user:

- **Many views: measure and justify.** The solver (`LevenbergMarquardtSolver.mrqcof` in `irurueta-numerical`) fills a
  dense normal matrix over all `M = intrinsic + k + 6·views` parameters, with no zero-skipping, and solves it with
  Gauss-Jordan on every iteration. The cost per iteration is O(N·M²) + O(M³), with N the number of markers. 500 views
  gives M ≈ 3000, so one iteration takes minutes. The `testCalibrate*` cases keep 20–30 views. The reduction is
  justified with the benchmark numbers in the docs and in a test comment. A sparse (Schur-complement, bundle-adjustment
  style) solver is a follow-up issue, not part of this plan.
- **Test retries are kept and documented.** The robust estimators cannot be seeded from this repository:
  `ConfidenceRobustEstimator.prepareSubsetSelector` always calls `SubsetSelector.create` →
  `new FastRandomSubsetSelector` → `new UniformRandomizer()` → `new Random()`, with no setter. The retry loops of
  `testFitIsRunAndImprovesReprojectionError` and `testFitIgnoresOutliers` stay, with a comment citing the measured
  non-convergence rate. A seedable subset selector in `irurueta-numerical` is a follow-up issue.

Choices made, open to change during review:

- **The fallback compares the sum of squared distances over the fitted (non-ignored) markers.** The solver minimizes
  that, apart from its constant `1/degreesOfFreedom` factor. The value returned by `estimateRadialDistortion` and
  reported by `getFittedReprojectionError()` stays the **mean distance**, so the public meaning of the re-projection
  error does not change.
- **Progress follows convergence, not only the iteration count.** The solver stops when
  `|Δχ²| < max(tol, tol·χ²)` holds `ndone = 4` times. The evaluator already sees every pass, so it can compute χ² and
  the relative decrease `r = |Δχ²| / max(1, χ²)`, which is the quantity compared with `tol`. Progress is the larger of
  the iteration fraction and a logarithmic convergence fraction, kept monotonic. Rationale: a fit that converges after
  a few dozen passes then shows steady advance instead of a jump.
- **The benchmark is a JUnit test that runs only on request.** It is a new `ErrorOptimizationCameraCalibratorBenchmarkTest`
  with `@EnabledIfSystemProperty(named = "benchmark", matches = "true")`, so `mvn test` stays fast and anyone can
  reproduce the numbers with `mvn test -Dtest=ErrorOptimizationCameraCalibratorBenchmarkTest -Dbenchmark=true`. The
  numbers are recorded in the docs page, not asserted.
- **Rule for the defaults:** pick the largest tolerance and the smallest maximum number of iterations whose median
  focal length, principal point and k1 errors stay within 1% (relative) of those obtained with 1e-12 / 1000, and whose
  non-convergence rate is not higher. If nothing beats the current values, the defaults are confirmed and the
  measurements say why.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The time of a calibration with the defaults is measured for 20, 100 and 500 views, and the defaults of `DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS` and `DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE` are confirmed or changed based on it." | performance: `ErrorOptimizationCameraCalibratorBenchmarkTest` run with `-Dbenchmark=true`, results table in the docs | Task 3, Task 4 | text |
| 2 | "The `testCalibrate*` cases of `ErrorOptimizationCameraCalibratorTest` use their original number of views again (100-500), or the reduction is justified with the measurements." | review of the test comment and the docs table + unit tests `testCalibrate*` | Task 5.1, Task 7.2 | text |
| 3 | "The non-convergence rate is measured and documented in the Javadoc of `isFitConverged()` and in the camera calibration docs page." | performance: benchmark non-convergence trials; review of Javadoc and docs | Task 3.3, Task 6.1, Task 7.2 | text |
| 4 | "`testFitIsRunAndImprovesReprojectionError` and `testFitIgnoresOutliers` pass without a retry loop, or the retry is documented with the measured rate." | unit tests + review of the comment | Task 5.2 | text |
| 5 | "Fitting progress advances visibly during a fit that converges well before the maximum number of iterations." | unit test `testFittingProgressAdvancesBeforeConvergence` | Task 2 | text |
| 6 | "The fallback compares the same metric the solver minimizes, or the Javadoc of `isFitConverged()` states the difference." | unit test `testFallbackComparesSumOfSquaredDistances` + Javadoc | Task 1, Task 6.1 | text |
| 7 | "`CHANGELOG.md` records any change of defaults or behaviour." | review of `CHANGELOG.md` | Task 7.1 | none |

## Current code state

- Stack: Java library, Maven (no wrapper), single module, JUnit 5, JaCoCo, Checkstyle (`checkstyle.xml`), PMD/CPD,
  SpotBugs (`spotbugs-exclude.xml`). Dependencies: `irurueta-numerical` 1.8.0-SNAPSHOT, `irurueta-geometry`
  1.7.0-SNAPSHOT and `irurueta-statistics` 1.4.2. Local sources are in `~/repositories/common/irurueta-numerical` and
  `~/repositories/common/irurueta-geometry`. The surefire plugin has no tag or group filters.
- `src/main/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibrator.java`:
  - `DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS = 1000` (:73), `DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE = 1e-12` (:79).
  - Fields `fittingProgress`, `fitConverged`, `fitPasses`, `initialReprojectionError`, `fittedReprojectionError` and
    `ignoredPoints` (:160–199). Package-private getters `getInitialReprojectionError()` and
    `getFittedReprojectionError()` (:305, :314).
  - `isFitConverged()` (:296): its Javadoc says the fallback keeps the state "whichever has the lower average
    re-projection error".
  - `notifyProgress()` (:408): `(radialDistortionProgress + intrinsicProgress + fittingProgress) / 3`. It notifies
    only when the increase exceeds `progressDelta`.
  - `estimateRadialDistortion` (:439):
    1. computes `ignoredPoints` (`findIgnoredPoints`) and `initialReprojectionError`;
    2. sets `fitPasses = 0` and calls `fit(...)`;
    3. if `ignoreOutliers(...)` finds outliers (> 3 · 1.4826 · median error), it builds a new evaluator and calls
       `fit(...)` **again**, without resetting `fitPasses`;
    4. sets `fittingProgress = 1` and returns `computeReprojectionError` (the mean distance).
  - `fit(...)` (:560): copies `startParams`, computes `startError = computeReprojectionError(...)` (mean distance), runs
    `fitter.fit()` (a `FittingException` means not converged), calls `dataFromParams(fitter.getA())`, and restores
    `startParams` when `!(error <= startError)` (:595). **Ticket point 4.**
  - The evaluator `evaluate(i, …)` (:889): when `i == 0` it increments `fitPasses` and sets
    `fittingProgress = min(1, fitPasses / (maxIters + 1))` (:896). **Ticket point 3.** Ignored points return `y` and a
    zero Jacobian. Unevaluable points return `y + 1e6` during a fit.
  - `computeReprojectionError` (:1220) is the mean distance. `computePointErrors` (:1250) gives the per-marker
    distances (NaN or ignored handling to be checked when reused).
- `LevenbergMarquardtSolver` (irurueta-numerical, `src/main/java/com/irurueta/numerical/fitting/`):
  - `mrqcof` (:469) accumulates `alpha` densely over all parameters (O(N·M²)), and χ² is
    `Σ dy²·sig2i / degreesOfFreedom`;
  - `fit` stops when `|chisq − ochisq| < max(tol, tol·chisq)` holds `ndone = 4` times (:389), and throws
    `FittingException("too many iterations")` after `itmax` (:412). Its own default `tol` is 1e-3;
  - the Gauss-Jordan solve is O(M³) per iteration.
- Tests (`src/test/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibratorTest.java`, 3670 lines):
  - `MIN_NUM_SAMPLES = 20`, `MAX_NUM_SAMPLES = 30` (:63), `TIMES = 10`, and `FIT_MAX_ITERS = 100` (:69), used by
    `testCalibrateCirclesPatternDistortion` (:1552) and `testCalibrateMixedPatternDistortionAndOutliers` (:2639).
  - Retry loops: `testFitIsRunAndImprovesReprojectionError` (:3186) and `testFitIgnoresOutliers` (:3361), 3 attempts
    each.
  - `testFittingProgressIsNotified` (:3395) uses 50 iterations and asserts progress > 2/3.
  - The `Simulation` helper (:3462) has a seeded `Random`, a circles pattern, f = 800, pp = (320, 240),
    k = (−0.2, 0.05). It is reusable by the benchmark (copy it or move it to a package-private test helper class).
- Docs: `docs/modules/ROOT/pages/calibration/camera-calibration.adoc` lines 44–64 describe the fit, the defaults, the
  fallback and `isFitConverged()`. `CHANGELOG.md` `[Unreleased]` has the #47 entries under Added/Fixed.
- Precedent: `.archive/implementation_plan_47.md` (same class and tests; it left "defaults stay, revisit if runtime is
  a problem" open).

## Implementation steps

### Group 1 — Fallback metric and progress

Parallelizable: no — Task 1 and Task 2 both edit `fit(...)`/`estimateRadialDistortion` of
`ErrorOptimizationCameraCalibrator.java` and add tests to the same test file.

- [x] Task 1. Compare the metric the solver minimizes in the fallback _(java)_ — done; tests in ErrorOptimizationCameraCalibratorTest (45 pass, full suite 1181 pass), class line coverage 90%, no Checkstyle/PMD/SpotBugs issues. Added a pre-fit outlier pass (see note).
  - [x] Task 1.1. In `ErrorOptimizationCameraCalibrator`, add
    `private double computeSquaredReprojectionError(final List<Point2D> idealFallbackPatternMarkers)`: the sum of
    squared distances between sampled and distorted projected markers, skipping the markers where `ignoredPoints[i]`
    is true and the non-finite ones. That is the residual the solver sees, except for its constant `1/dof` factor.
    Reuse `computePointErrors` (square each finite, non-ignored entry) rather than duplicating the projection code.
  - [x] Task 1.2. In `fit(...)`, compute `startCost` and the fitted cost with `computeSquaredReprojectionError`, and
    restore `startParams` when `!(cost <= startCost)`. Keep `initialReprojectionError`, `fittedReprojectionError` and
    the return value of `estimateRadialDistortion` as mean distances.
  - [x] Task 1.3. Update the Javadoc of `fit(...)`, of the class (:49–53) and of `isFitConverged()`: the fallback keeps
    "the initial or the best fitted parameters, whichever has the lower sum of squared re-projection distances over
    the fitted markers (the quantity the solver minimizes)". Add that the reported re-projection error is the mean
    distance, so it can in rare cases be slightly higher after the fit.
  - [x] Task 1.4. Test `testFallbackComparesSumOfSquaredDistances` in `ErrorOptimizationCameraCalibratorTest`. Using
    `createCalibratorWithViews()` (exact data) plus a perturbation, build a case where a converged fit lowers the sum
    of squares and the result is kept (`isFitConverged()` true). If a mean-distance-higher / sum-of-squares-lower case
    can be built deterministically (for example one marker with a large residual traded against many small ones),
    assert that it is kept. Otherwise assert, through a package-private hook, that `fit` keeps the state whose sum of
    squares is lower.
- [x] Task 2. Make fitting progress follow convergence _(java)_ — done; tests in ErrorOptimizationCameraCalibratorTest (45 pass, full suite 1181 pass), class line coverage 90%, no Checkstyle/PMD/SpotBugs issues. Added a pre-fit outlier pass (see note).
  - [x] Task 2.1. Add fields `fitChiSq` (χ² of the pass being accumulated), `fitBestChiSq`, `fitFirstDecrease` and
    `fitConvergenceProgress`. Add a constant `FIRST_FIT_PROGRESS_WEIGHT = 0.7f`, the share of the fitting stage given
    to the first fit when the outlier re-fit runs.
  - [x] Task 2.2. In the evaluator's `evaluate`, accumulate `dx² + dy²` of the evaluated (non-ignored) point into
    `fitChiSq`. When `i == 0`, close the previous pass:
    1. if `fitChiSq < fitBestChiSq`, compute the relative decrease `r = (fitBestChiSq − fitChiSq) / max(1, fitChiSq)`
       and set `fitBestChiSq = fitChiSq`;
    2. remember the first `r` as `fitFirstDecrease`;
    3. update `fitConvergenceProgress = max(fitConvergenceProgress, clamp(log(fitFirstDecrease / r) /
       log(fitFirstDecrease / tol), 0, 1))`, with `tol` the levenberg-marquardt tolerance;
    4. reset `fitChiSq` and increment `fitPasses`.

    The progress of a fit is `max(fitPasses / (maxIters + 1), fitConvergenceProgress)`, capped at 0.99 until the fit
    ends.
  - [x] Task 2.3. In `estimateRadialDistortion` and `fit(...)`, reset the per-fit state (`fitPasses`, `fitChiSq`,
    `fitBestChiSq = +∞`, `fitFirstDecrease`, `fitConvergenceProgress`) at the start of **each** fit. Map the fit progress
    into `fittingProgress`:
    - the first fit covers `[0, FIRST_FIT_PROGRESS_WEIGHT]` when outliers are then found, otherwise its final value
      becomes 1. Since this is only known after the first fit, map the first fit to `[0, FIRST_FIT_PROGRESS_WEIGHT]`
      and, when no re-fit is needed, set 1.
    - the re-fit covers `[FIRST_FIT_PROGRESS_WEIGHT, 1]`.

    Keep `fittingProgress` monotonic and call `notifyProgress()` as today.
  - [x] Task 2.4. Test `testFittingProgressAdvancesBeforeConvergence`:
    1. use the `Simulation` (12 views, 0.5 px, no outliers) with **default** iterations and a listener that records
       progress values after `onIntrinsicParametersEstimationEnds`;
    2. retry up to 3 times until `isFitConverged()` (same reason as the existing tests);
    3. assert at least 5 distinct progress values strictly between 2/3 and 1;
    4. assert the last value notified before the final 1.0 is ≥ 2/3 + 0.5 · (1/3), so the closing jump is at most half
       of the fitting stage.

    Keep `testFittingProgressIsNotified` passing. Adjust its comments if the mapping changes them.
  - [x] Task 2.5. Run `ErrorOptimizationCameraCalibratorTest` (`iru-java-test`) and the coverage of the class
    (`iru-java-coverage`, ≥ 80% lines) through the `iru-gate-runner` agent, plus `iru-java-code-quality` against a
    baseline captured before Task 1.

### Group 2 — Measure and set the defaults

Parallelizable: yes (single task; depends on Group 1, because it measures the final behaviour)

- [x] Task 3. Add `ErrorOptimizationCameraCalibratorBenchmarkTest` _(java)_ — done; new `CalibrationSimulation` (moved from the test, plus outlier option) and `ErrorOptimizationCameraCalibratorBenchmarkTest` (runs only with `-Dbenchmark=true`; skipped in `mvn test`), package-private `getFitPasses()`, `getFitTimeNanos()`, `getFitFailureMessage()`, `getNumFitParameters()` in `ErrorOptimizationCameraCalibrator`. Full suite 1184 tests, 0 failures (3 skipped benchmarks); class line coverage 89.3%, branch 80.5%; Checkstyle/PMD/SpotBugs 0 issues (test sources not analyzed by those tools).
  - [x] Task 3.1. Create `src/test/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibratorBenchmarkTest.java`
    with the repository's license header, annotated
    `@EnabledIfSystemProperty(named = "benchmark", matches = "true")`. Move the `Simulation` helper of
    `ErrorOptimizationCameraCalibratorTest` into a package-private test class `CalibrationSimulation` (same package)
    and use it from both tests, with views, noise, seed and outlier options. Expose the solver's pass count to the
    benchmark through a package-private getter `getFitPasses()`.
  - [x] Task 3.2. **Time and convergence vs. views:**
    - for 20, 100 and 500 views (circles pattern, 0.5 px noise, defaults), log the total calibration time, the fit
      time, the passes, the time per pass, `isFitConverged()`, the initial and fitted errors, and the focal length,
      principal point and k1 errors;
    - for 500 views, cap the fit at a few iterations (`setLevenbergMarquardtMaxIters(3)`) and extrapolate the full time
      from the time per pass, logging that it is extrapolated;
    - also log the parameter count M and the marker count N, to show the O(N·M²) + O(M³) growth.
  - [x] Task 3.3. **Non-convergence rate:** run 100 calibrations (12 views and 20 views, 0.5 px, seeds 0–99) with the
    defaults. Log:
    - the count where `isFitConverged()` is false;
    - for those, the initial focal length error, the initial mean error, and whether the fit hit the iteration limit
      or stopped on a singular matrix (distinguish through the `FittingException` message, exposed for the benchmark
      through a package-private field or getter);
    - whether retrying the same data converges.
  - [x] Task 3.4. **Defaults grid:** for 20 views, tolerances {1e-12, 1e-9, 1e-6, 1e-4} × max iterations {1000, 200,
    100}, 30 seeds each. Log the median time, passes, non-convergence count and median parameter errors.
  - [x] Task 3.5. Write all results as Markdown tables to `target/benchmark/error-optimization-calibrator.md`, as well as
    to the log, so they can be pasted into the docs.
- [x] Task 4. Run the benchmark and apply the defaults _(java)_ — done. **Defaults confirmed, not changed** (1000 iterations, 1e-12): no other grid combination met the 1% rule. Markdown: `target/benchmark/error-optimization-calibrator.md`. Key numbers (0.5 px noise): time per pass 29 ms (20 views, M=125, N=880, 448 passes, 13.1 s), 2.49 s (100 views, M=605, N=4400, 70 passes, 175 s), 439 s (500 views, M=3005, N=22000, measured over 8 passes in two fits; extrapolated full fit ~ 439 s x 70 passes = ~8.5 h). Non-convergence with defaults: 5/100 (12 views: 5 iteration limit) and 4/100 (20 views: 3 iteration limit, 1 singular matrix), all failures from poor initial estimates (initial focal error in the thousands of px) and all converged on retry of the same data. Grid (20 views, 30 seeds): 1e-12/1000 non-converged 1, median 146 passes, 4.3 s, errors f 1.01%, pp 6.7 px, k1 2.9%; 1e-4/1000 had 0 non-converged but errors outside the 1% margin (f 1.64%); max iterations 200/100 gave 6-24 non-converged and f errors up to 11%. Medians are noisy because robust estimators cannot be seeded.
  - [x] Task 4.1. Run `mvn test -Dtest=ErrorOptimizationCameraCalibratorBenchmarkTest -Dbenchmark=true` through the
    `iru-gate-runner` agent (or a background shell if it exceeds the agent's time) and keep the generated Markdown.
  - [x] Task 4.2. Apply the default rule from the Task summary. Update `DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS` and/or
    `DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE` (and their Javadoc, stating what they were tuned for) if the rule picks new
    values. Otherwise leave them and record that they were confirmed. Note the chosen values and the key numbers in
    the progress note of this task, for Tasks 5–7.
  - [x] Task 4.3. If the defaults changed, run `ErrorOptimizationCameraCalibratorTest` again through `iru-gate-runner`.
    `testGetSetLevenbergMarquardt*` and `testConstructor` read the constants, so they should still pass.

### Group 3 — Tests and Javadoc from the measurements

Parallelizable: yes — Task 5 edits only `ErrorOptimizationCameraCalibratorTest.java`, Task 6 only the Javadoc of
`ErrorOptimizationCameraCalibrator.java` (depends on Group 2's numbers)

- [x] Task 5. Justify the views and the retries in `ErrorOptimizationCameraCalibratorTest` _(java)_ — done; comments cite measured times and the 5% non-convergence rate; FIT_MAX_ITERS kept (median 146 passes, ~4 s per 20-view fit); full suite 1184 tests, 0 failures (3 skipped benchmarks); class line coverage 89.3%
  - [x] Task 5.1. Above `MIN_NUM_SAMPLES` / `MAX_NUM_SAMPLES`, replace the comment with the justification: the measured
    time per pass at 20/100/500 views, the O(N·M²) + O(M³) cost of the dense solver, and a pointer to the docs section.
    If the new defaults make `FIT_MAX_ITERS` unnecessary (a `testCalibrate*` run with the defaults stays under ~1 minute
    in total), remove it and its two uses. Otherwise keep it, with a comment citing the measurement.
  - [x] Task 5.2. Replace the retry comments of `testFitIsRunAndImprovesReprojectionError`,
    `testFitIgnoresOutliers` and the new `testFittingProgressAdvancesBeforeConvergence`: "the initial estimate comes
    from robust estimators that cannot be seeded; with the defaults, X% of calibrations of this simulation do not
    converge (benchmark, docs), so up to 3 attempts make a spurious failure about (X%)³ likely". Fill in X from
    Task 3.3. Keep the loops.
  - [x] Task 5.3. Run `ErrorOptimizationCameraCalibratorTest` and the full suite (`iru-java-test`) through
    `iru-gate-runner`.
- [x] Task 6. Document the measured rate in the Javadoc _(java)_ — done; isFitConverged() Javadoc states 5%/4% rate, cause, sum-of-squares fallback and retry advice; Javadoc build passes, Checkstyle/PMD/SpotBugs 0 issues
  - [x] Task 6.1. In the Javadoc of `isFitConverged()`:
    - state the measured non-convergence rate (for example "about X% with 12 views and 0.5 px noise, using the
      defaults") and its main cause (a poor initial estimate from the randomized robust estimators, or the iteration
      limit);
    - state that the fallback compares the sum of squared distances (Task 1.3);
    - state that the caller may calibrate again when it returns false.
  - [x] Task 6.2. Run `iru-java-javadoc` on `ErrorOptimizationCameraCalibrator` and `iru-java-code-quality` against the
    Group 1 baseline, through `iru-gate-runner`.

### Group 4 — Changelog and documentation

Parallelizable: yes (single task; depends on Group 3)

- [x] Task 7. Document the change — done; CHANGELOG [Unreleased] (Added: benchmark; Changed: sum-of-squares fallback, progress, pre-fit ignoreOutliers pass, defaults confirmed by measurement), camera-calibration.adoc 'Performance and convergence' section and updated defaults/fallback text, whats-new.adoc Unreleased entry; Antora build passes
  - [x] Task 7.1. `CHANGELOG.md` `[Unreleased]`:
    - under **Changed**: the new defaults (old → new values) or "defaults confirmed by measurement"; the fallback now
      compares the sum of squared distances (#55); fitting progress now follows convergence and resets for the outlier
      re-fit (#55).
    - under **Added**: the opt-in benchmark `ErrorOptimizationCameraCalibratorBenchmarkTest` (`-Dbenchmark=true`).
  - [x] Task 7.2. Update `docs/modules/ROOT/pages/calibration/camera-calibration.adoc` by running `/iru-update-docs`.
    Add a "Performance and convergence" subsection with:
    - the views/time table (20, 100, 500; 500 extrapolated) and the dense-solver cost, which explains why tests and
      typical use stay at tens of views;
    - the chosen defaults and the grid that justified them;
    - the non-convergence rate and its conditions, and that `isFitConverged()` false means the initial or best-so-far
      parameters were kept (sum of squares);
    - how to reproduce the numbers (`mvn test -Dtest=ErrorOptimizationCameraCalibratorBenchmarkTest -Dbenchmark=true`).

    Also update the defaults sentence at lines 46–47, and `whats-new.adoc`.
  - [x] Task 7.3. Note the two follow-ups for `iru-code`'s follow-up ticket step: a sparse (Schur-complement) LM step
    so 100–500 views are practical, and a seedable subset selector in `irurueta-numerical` so the retry loops can go.

  Follow-ups recorded for `iru-code`'s follow-up ticket step (no tickets filed):
  - Sparse (Schur-complement) Levenberg-Marquardt step so 100-500 views are practical (500 views: ~439 s per pass, dense solver).
  - Seedable subset selector in `irurueta-numerical` (`ConfidenceRobustEstimator` always uses `new Random()`), so the retry loops in `testFitIsRunAndImprovesReprojectionError` and `testFitIgnoresOutliers` can go.
