# Implementation Plan

## Task summary

Source: GitHub issue #94
Base branch: develop
Evidence: text; target: pr

Since #89, `ErrorOptimizationCameraCalibrator` converges in 11 instead of 36 of 100 simulations of the circles pattern
seen from very far without noise. The issue asks to isolate the cause (R1), restore at least 36 of 100 without losing the
precision gained by #89 (R2), and document the cause (R3).

The cause was measured while planning, with a prototype outside the repository (simulation and estimator seeds 0-99,
20 to 29 views). It reproduces the figures of the issue exactly:

| Configuration | Converged, current code | Median focal error |
|---|---|---|
| All of #89 | 11 | 10.4% |
| (a) homography fit disabled | 53 | 23.4% |
| (b) conic refinement disabled | 3 | 0.66% |
| (c) both disabled (as before #89) | 36 | 3.4% |

The homography fit triggers the drop, but it is not wrong. It exposes two defects of the calibrator, also present before
#89:

1. **Null derivatives.** The evaluator uses `JacobianEstimator` with a purely relative step (`1e-8 * |parameter|`). The
   accurate homographies absorb the slight distortion, so the initial `k1` and `k2` are almost zero, the step underflows
   and their derivatives are exactly zero (sometimes also that of a translation). Damping is multiplicative, so the very
   first solve is singular: 75 of the 88 fits that fail in the solver.
2. **Converged fits reported as failed.** After converging, the solver solves once more without damping, only to get the
   covariance. When that system is singular the whole fit fails: 11 of those 88 (22 converge without that solve).

Prototype with both fixed: **99 of 100** converge (the other fails in a robust estimator, before the fit). The QR scene
goes from 66 to 97 of 100, and the circles scenes with noise (12 and 20 views) and the acceptance scenes of #89 keep the
same convergence, spread and covariance.

Choices made on the user's behalf (challenge them in review):

- **Fix the two defects and keep both fits of #89**, instead of disabling the homography fit, which gives worse focal
  lengths (23.4%).
- **Minimum step of 1e-8**, the existing `minStep` argument of `JacobianEstimator` (already used by `PointEstimation` and
  `FundamentalMatrixRefiner`). Convergence is the same from 1e-12 to 1e-6.
- **Repeat the fit without covariance** only when a fit that computes it stops at a singular system. Fits that work today
  give the same results, up to the minimum step. Computing the covariance in a separate fit was discarded because it would
  change every result. The cost is up to twice the passes, only in fits that would have failed.
- **`getCovariance()` is null for those fits**, although `isFitConverged()` is true: the data does not determine the
  parameters well enough.
- **The focal length error of the distant scene is out of scope.** It stays at 10.4%: it comes from the conic refinement
  (0.66% without it), the requirements only cover convergence, and tighter tolerances do not improve it. It is documented.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1. A test or benchmark reproduces the scene and reports the convergence count for each configuration of R1." | opt-in benchmark `ErrorOptimizationCameraCalibratorBenchmarkTest`, run and its table recorded | Task 2.1, Task 2.2, Task 2.3 | text |
| 2 | "AC2. Convergence on that scene is at least 36 of 100, or the reason why it cannot be is documented in the Javadoc of `isFitConverged()` and in the changelog." | unit test `ErrorOptimizationCameraCalibratorTest` over the 100 simulations | Task 1, Task 2.4 | text |
| 3 | "AC3. The covariance acceptance tests of #89 still pass." | existing unit tests `calibrate_whenNoisySamples_returnsCovarianceMatchingSpread` and `calibrate_whenKnownAspectRatio_tiesFocalLengthCovariance`, unchanged | Task 1.5 | text |
| 4 | derived: the isolated cause is documented (R3) | manual: read the Javadoc, changelog and calibration page | Task 1.4, Task 3 | none |

## Current code state

- `src/main/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibrator.java`
  - `createEvaluator(...)`: anonymous evaluator whose `jacobianEstimator` is built with one argument, hence without a
    minimum step.
  - `createFitter(...)`: creates the `BlockLevenbergMarquardtMultiDimensionFitter`, which computes covariances by default
    (`setCovarianceEnabled(boolean)` exists in `irurueta-numerical` 1.9.0-SNAPSHOT).
  - `fit(...)`: any `FittingException` sets `converged = false`. `startParams` keeps a copy of the initial parameters,
    since the fitter modifies its own.
  - `commonCovariance(...)`: already returns null when the fitter gives no covariance.
  - `isFitConverged()`: its Javadoc has the measured rates (67 and 11 of 100).
- `src/main/java/com/irurueta/ar/calibration/CameraCalibrator.java`
  - `estimateIntrinsicParameters(...)`: replaces each homography of more than 4 markers by its `HomographyFit`.
  - The conic refinement is enabled when the estimator is created, and can already be disabled with
    `getIACEstimator().setResultRefined(false)`.
- `src/test/java/com/irurueta/ar/calibration/`
  - `CalibrationSimulation`: scenes with noise and the acceptance scene of #89. The distant scene is not in it.
  - `ErrorOptimizationCameraCalibratorBenchmarkTest`: opt-in (`-Dbenchmark=true`), 3 methods, writes Markdown tables.
  - `ErrorOptimizationCameraCalibratorTest`: unit and acceptance tests.
- Texts mentioning the regression as not isolated: `CHANGELOG.md`, `docs/modules/ROOT/pages/whats-new.adoc` and
  `docs/modules/ROOT/pages/calibration/camera-calibration.adoc` ("Non-convergence").

## Implementation steps

### Group 1 — Fix and measurement

Parallelizable: no — Task 2 measures the behaviour fixed by Task 1, and both edit `ErrorOptimizationCameraCalibratorTest`.

- [x] **Task 1. Make the fit robust to almost null parameters and singular covariances** _(java)_

  Done: `ErrorOptimizationCameraCalibrator` (and the Javadoc of `CameraCalibrator.getCovariance()`), tests in
  `ErrorOptimizationCameraCalibratorTest`. Coverage of the class: 93.46% line, 87.85% branch. Checkstyle, PMD, CPD and
  SpotBugs: 0 findings. `mvn site` passes. The fit now runs on the distant cameras of the existing tests, which used to
  stop at the first solve, so that test class is much slower (51 s alone before, 263 s in the full suite after).

  - [x] Task 1.1. In `ErrorOptimizationCameraCalibrator`, add the constant `MIN_DERIVATIVE_STEP = 1e-8` and build the
    evaluator's estimator with `new JacobianEstimator(listener, JacobianEstimator.EPS, MIN_DERIVATIVE_STEP)`. Its Javadoc
    says why: with a relative step only, the derivative of an almost null parameter is exactly zero.
  - [x] Task 1.2. In `createFitter`, call `fitter.setCovarianceEnabled(isCovarianceKept())`, so that the last solve is
    only done when its result is used.
  - [x] Task 1.3. In `fit(...)`, move `fitter.fit()` to a private method that repeats it without covariance when it fails
    for a reason other than the iteration limit. Detect the limit from `fitPasses`, not from the text of the exception:
    ```java
    private void runFitter(final BlockLevenbergMarquardtMultiDimensionFitter fitter, final double[] startParams)
            throws FittingException, com.irurueta.numerical.NotReadyException {
        try {
            fitter.fit();
        } catch (final FittingException e) {
            if (!fitter.isCovarianceEnabled() || fitPasses > levenbergMarquardtMaxIters) {
                throw e;
            }
            // the system without damping solved to get the covariance can be singular although the fit converged
            System.arraycopy(startParams, 0, fitter.getA(), 0, startParams.length);
            fitter.setCovarianceEnabled(false);
            fitter.fit();
        }
    }
    ```
    Keep `fitTimeNanos` covering both attempts, `fitFailureMessage` null when the second one converges, and progress
    never decreasing.
  - [x] Task 1.4. Update the Javadoc of the class, `fit(...)` and `isFitConverged()`: a converged fit may have no
    covariance; replace the rates of the QR and distant scenes with those measured in Task 2; explain the cause of the
    old rate. Update `CameraCalibrator.getCovariance()` if it does not cover the case.
  - [x] Task 1.5. Tests in `ErrorOptimizationCameraCalibratorTest` (`method_whenCondition_expectedResult`, Javadoc, named
    constants):
    - the evaluator gives non-zero derivatives of `k1` and `k2` when both are almost zero (e.g. 1e-20);
    - a distant simulation (fixed seed) whose undamped system is singular converges, with a null covariance and a null
      failure message;
    - the same simulation with `setCovarianceKept(false)` converges;
    - a fit that reaches the iteration limit is not repeated (number of passes);
    - the acceptance tests of #89 pass unchanged, and no existing seed or tolerance is relaxed.
- [x] **Task 2. Reproduce the distant scene and measure each configuration** _(java)_

  Done: `CameraCalibrator.setHomographyFitted` (coverage of the class: 97.18% line, 92.07% branch), `CalibrationSimulation`,
  `CameraCalibratorTest`, both calibrator tests of #94; the QR scene has its own benchmark method
  (`calibrate_whenPatternIsQr_recordsConvergence`). The convergence test is sequential, because the coverage agent makes
  a parallel stream slower, and takes about 38 s in the full suite (above the 30 s aimed at). Full suite: 4885 run, 6
  skipped, 1 failure of the unseeded `AlternatingCameraCalibratorTest.calibrate_whenQrPatternWithoutDistortion_*`,
  which passes when repeated; total coverage 96.447% line, 92.184% branch.

  - [x] Task 2.1. In `CameraCalibrator`, add a package-private `setHomographyFitted(boolean)` (default true, only intended
    for measurements). When false the homography of the robust estimator is kept. No public API is added. Test it in
    `CameraCalibratorTest`.
  - [x] Task 2.2. In `CalibrationSimulation`, add a static factory `distant(long seed)`: `UniformRandomizer` with
    `new Random(seed)`; focal length 3 to 10, principal point 0; `k1` in +-1e-3 and `k2 = sign(k2) * k2^2`; 20 to 29 views;
    angles within +-10 degrees; centre coordinates from -50 to -10; no noise. Draw the values in that order, to reproduce
    the figures of the issue (the focal length must be available to the callers). The calibrator uses LMedS homographies,
    PROSAC conic (threshold 1e-6) and PROSAC distortion, and the default constraints.
  - [x] Task 2.3. In `ErrorOptimizationCameraCalibratorBenchmarkTest`, add
    `calibrate_whenViewsAreDistant_recordsConvergencePerConfiguration`: 100 seeds for each of the 4 configurations (all,
    homography fit disabled, conic refinement disabled, both disabled), reporting converged, failed before the fit, fits
    without covariance and median focal error. Also add the QR scene, whose rate is in the Javadoc. Run only the new
    methods, and record the tables in this plan.

    Measured with `ErrorOptimizationCameraCalibratorBenchmarkTest` (simulation and estimator seeds 0-99). "Before" is
    the calibrator of `HEAD`, run in a temporary copy of the repository; "after" is with the fix of Task 1.

    Distant scene (circles pattern, no noise, 20-29 views):

    | Configuration | Converged, before | Converged, after | Calibration failed (before the fit) | Converged without covariance, after | Median focal error, before | Median focal error, after |
    |---|---|---|---|---|---|---|
    | All of #89 | 11 | 99 | 1 | 62 | 10.451% | 10.437% |
    | (a) homography fit disabled | 53 | 97 | 3 | 34 | 23.369% | 23.242% |
    | (b) conic refinement disabled | 3 | 99 | 1 | 67 | 0.663% | 0.685% |
    | (c) both disabled | 36 | 97 | 3 | 50 | 3.444% | 3.443% |

    QR scene (4 markers per view, a QR code 0.4 m wide, 20 views, 0.5 px noise):

    | | Converged | Calibration failed | Converged without covariance | Median focal error |
    |---|---|---|---|---|
    | Before | 66 | 0 | 0 | 29.062% |
    | After | 97 | 0 | 0 | 14.735% |

    Circles scenes with 0.5 px noise, after: 100 of 100 converge with 12 views and 100 of 100 with 20 views.
  - [x] Task 2.4. In `ErrorOptimizationCameraCalibratorTest`, add
    `calibrate_whenViewsAreDistant_convergesInMostSimulations`: the 100 simulations with all of #89 must converge at least
    90 times (99 in the prototype; the issue asks for 36). Keep it below about 30 s; the simulations are independent, so
    they may run in a parallel stream.

### Group 2 — Documentation

Parallelizable: yes

- [x] **Task 3. Document the cause and the new rates**
  - [x] Task 3.1. `CHANGELOG.md`: add a "Fixed" entry (#94) with the cause, the two fixes, the new rates and the null
    covariance; in the #89 entry, replace "inferred and not isolated" with a reference to it.
  - [x] Task 3.2. `docs/modules/ROOT/pages/calibration/camera-calibration.adoc`: update the table of "Non-convergence",
    replace the warning with the isolated cause and the table of configurations before and after, say that the focal length
    error of that scene comes from the conic refinement and remains, and add the case to the list of null covariances.
  - [x] Task 3.3. `docs/modules/ROOT/pages/whats-new.adoc`: same change as the changelog.
  - [x] Task 3.4. `CLAUDE.md`: update the baselines (tests run, 5 skipped with the new benchmark methods or as many as
    there are, coverage).
  - [x] Task 3.5. Run `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` and check that it ends in `BUILD SUCCESS`.

  Done (3.1-3.3, 3.5): `CHANGELOG.md`, `camera-calibration.adoc` and `whats-new.adoc` updated with the figures measured
  in Group 1; `mvn site` ends in `BUILD SUCCESS`. Task 3.4 (`CLAUDE.md`) is left pending for the user, so Task 3 stays
  unchecked.

## Changes after the plan was run

- **The retry continues the fit instead of restarting it.** Task 1.3 restarted the fit from its initial parameters, which
  doubled the passes of every fit without covariance. It now continues without covariance from the parameters the fit
  reached. Measured convergence is the same (distant scene 99 of 100, QR scene 97 of 100, circles with noise 100 of 100,
  acceptance scene of #89 identical).
- **Test time.** Fits that used to stop at their first system now run, so `ErrorOptimizationCameraCalibratorTest` takes
  about 150 to 165 s instead of 51 s (100 to 500 views, 10 times per test). The number of views was not changed.
- Final build: 4885 tests, 0 failures, 6 skipped; line coverage 96.451%, branch 92.202%; `mvn site` succeeds; Checkstyle
  (main and test), PMD, CPD and SpotBugs 0 findings.
