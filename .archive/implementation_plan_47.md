# Make ErrorOptimizationCameraCalibrator run its Levenberg-Marquardt fit

## Task summary

`ErrorOptimizationCameraCalibrator.estimateRadialDistortion` builds a `LevenbergMarquardtMultiVariateFitter` and reads
`getA()` without ever calling `fit()`. The calibrator therefore returns its initial estimate of the camera poses,
intrinsic parameters and radial distortion. Calling `fit()` alone is not enough: the cost function is ill-posed
(singular matrices, no convergence). Make the fit well-posed, run it, define what happens when it does not converge,
report its progress, and prove with a test that it lowers the re-projection error.

Source: GitHub issue #47
Base branch: develop
Evidence: text; target: pr

Decided by the user:

- **When the fit does not converge** (`FittingException` such as "too many iterations", or a singular matrix), the
  calibrator does not fail. It keeps whichever of the initial and best-fitted parameters gives the lower average
  re-projection error, finishes the calibration, and reports the outcome through a new `isFitConverged()` getter and
  the Javadoc. The solver only accepts steps that lower chi², so the best-fitted parameters are never worse in the
  least-squares sense. Comparing re-projection errors is an extra guard, because that metric is the mean distance,
  not the sum of squares.

Choices made, open to change during review:

- **Rotation as a 3-component rotation vector** (axis × angle) instead of angle plus a 3-component axis. Four values
  for 3 degrees of freedom make the normal matrix rank-deficient, which is the likely cause of the reported
  `SingularMatrixException`. `Quaternion.toRotationVector` and `Quaternion.setFromRotationVector` of
  `irurueta-geometry` do the conversion.
- **The distortion model follows the fitted intrinsic parameters.** `RadialDistortion.distort` normalizes points with
  its own intrinsic matrix (`kInv`). Today the fit changes `intrinsic` but not the distortion's copy, so the model is
  inconsistent. Each evaluation now calls `distortion.setIntrinsic(intrinsic)`.
- **Each evaluation only updates what the point depends on**: the intrinsic parameters, the distortion and the camera
  of the point's own view. The Jacobian is computed only for those columns, and the rest are zero. Values stay
  consistent and the cost per iteration drops from O(parameters × points × views) to O(points × (intrinsic +
  distortion + 6)).
- **Defaults stay**: 1000 iterations and a tolerance of 1e-12. Changing public constants is not needed, because
  non-convergence is no longer fatal. Tests that need speed set their own limits. If the runtime of the existing tests
  becomes a problem, revisit this during review.
- **No change to `CameraCalibratorListener`**: progress uses the existing `onCalibrateProgressChange` through
  `fittingProgress`, which nothing updates today. Adding listener methods would break implementors.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The calibrator runs the fit and returns the fitted parameters." | unit test `ErrorOptimizationCameraCalibratorTest#testFitIsRunAndImprovesReprojectionError` | Task 2, Task 2.1, Task 2.6 | text |
| 2 | "A test with known camera parameters and distortion, and small noise, shows a lower re-projection error than the initial estimate. It fails if the fit is not run." | unit tests `testFitIsRunAndImprovesReprojectionError`, `testFitConvergesFromPerturbedGroundTruth` | Task 2.6, Task 2.7 | text |
| 3 | "The behaviour when the fit does not converge is defined, documented and tested." | unit test `testFitNotConvergedKeepsBestEstimate` + Javadoc | Task 2.2, Task 2.3, Task 2.8 | text |
| 4 | "Fitting progress is notified to the listener." | unit test `testFittingProgressIsNotified` | Task 2.4, Task 2.9 | text |
| 5 | "Existing calibration tests still pass, and Checkstyle, PMD, CPD and SpotBugs report no new findings." | `iru-java-test` (full suite) + `iru-java-code-quality` against a baseline | Task 2.10, Task 2.11 | text |
| 6 | "`CHANGELOG.md` states that calibration results change." | review of `CHANGELOG.md` | Task 3.1 | none |

## Current code state

- Stack: Java library, Maven (no wrapper), single module, JUnit 5, JaCoCo, Checkstyle (`checkstyle.xml`), PMD/CPD,
  SpotBugs (`spotbugs-exclude.xml`). Dependencies: `irurueta-numerical` 1.8.0-SNAPSHOT and `irurueta-geometry`
  1.7.0-SNAPSHOT. Local sources are in `~/repositories/common/irurueta-numerical` and
  `~/repositories/common/irurueta-geometry`.
- `src/main/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibrator.java` (extends
  `RadialDistortionCameraCalibrator`):
  - `calibrate()` estimates the intrinsic parameters, then calls `estimateRadialDistortion` when
    `estimateRadialDistortion` is set.
  - `estimateRadialDistortion(List<Point2D>)` (~:344):
    - builds `indexToView`, the view of each point, as fixed by #46.
    - estimates an initial distortion with `distortionEstimator`, because `estimateInitialRadialDistortion` is a
      `final` field that is always `true`. The `else` branch, which computes poses and uses
      `new RadialDistortion(0, 0)` with an identity intrinsic matrix, is unreachable today.
    - builds `x` (ideal markers), `y` (sampled markers), `createEvaluator`, the fitter, `setItmax`, `setTol`, then
      `fitter.getA()` → `dataFromParams` → `computeReprojectionError`. **`fit()` is never called** (~:421).
  - `createEvaluator` (~:449): its `createInitialParametersArray()` returns the `initParams` array itself. The fitter
    uses that array as its working `a` and mutates it during the fit, so the initial parameters must be copied
    before fitting. The Jacobian comes from `JacobianEstimator` over **all** parameters. An `EvaluationException`
    makes the point be ignored (result = y, Jacobian = 0).
  - `evaluateFunction` (~:543) calls `dataFromParams(params)`, which rewrites the intrinsic parameters, the k-params
    and **every** view's camera, for each point and each Jacobian column.
  - `paramsFromData` / `dataFromParams` (~:678 / ~:763) use the layout [intrinsic (1–5, depending on
    `isZeroSkewness`, `isFocalDistanceAspectRatioKnown` and `isPrincipalPointAtOrigin`), k-params, then per view
    with a homography: angle, axisX, axisY, axisZ, centerX, centerY, centerZ]. `ROTATION_PARAMETERS = 4` and
    `PARAMETERS_PER_HOMOGRAPHY = 7`. The distortion's intrinsic is never updated.
  - `notifyProgress()` (~:313) already averages `fittingProgress` in, but nothing ever sets it.
  - `computeReprojectionError` (~:877) is the mean distance between sampled and distorted projected markers.
- `LevenbergMarquardtSolver` (irurueta-numerical):
  - accepts `atry` into `a` only when chi² decreases.
  - throws `FittingException("too many iterations")` after `itmax`. On that exception, and on a
    `SingularMatrixException` from Gauss-Jordan, `a` still holds the best accepted parameters.
  - `mrqcof` evaluates rejected `atry` values too, so after the fit the calibrator state must be set again from the
    chosen parameters.
- `RadialDistortion` (irurueta-geometry):
  - `getKParams()` returns the internal array, so updating it in place works.
  - `setIntrinsic(PinholeCameraIntrinsicParameters)` rebuilds `kInv`.
  - `distort` throws `DistortionException` for non-finite input.
- `CameraCalibratorSample`: `getRotation()`, `getCameraCenter()` and `getCamera()` return internal references, and
  `setRotation` exists.
- Tests: `src/test/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibratorTest.java` (3125 lines) has the
  `testCalibrate*` cases (circles, QR, mixed, with/without distortion and outliers, real data),
  `testGatherPointsAssignsEachPointToItsSample` and `testEstimateRadialDistortionWhenSomeMarkersAreTransformedToInfinity`.
  All of them pass without the fit, so none detects it.
- Docs: `docs/modules/ROOT/pages/calibration/camera-calibration.adoc` says the calibrator "jointly refines" by
  minimizing re-projection error. `CHANGELOG.md` `[Unreleased] / Fixed` has the #46 entry, which says "the fitting
  step that uses this assignment is not being executed yet".
- Precedent: `.archive/implementation_plan_41.md` (same calibrators, same Task summary conventions).

## Implementation steps

### Group 1 — Make the cost function well-posed and consistent

Parallelizable: yes (single task)

- [x] Task 1. Re-parametrize and isolate the evaluation of the fitted function in `ErrorOptimizationCameraCalibrator` _(java)_
  - [x] Task 1.1. Use 3 rotation parameters per view. Set `ROTATION_PARAMETERS = 3`, so `PARAMETERS_PER_HOMOGRAPHY`
    becomes 6, and update the comments in `numParameters`.
    - In `paramsFromData`, convert each view's rotation to a `Quaternion`
      (`sample.getRotation().toQuaternion()` or `new Quaternion(rotation)`) and write `toRotationVector(double[3])`.
    - In `dataFromParams`, read the 3 values and build the rotation with
      `Quaternion.setFromRotationVector(double[])`, reusing a `Quaternion` stored in the sample when it already is
      one, otherwise calling `sample.setRotation(new Quaternion())`.
    - Handle the zero vector (identity rotation) without NaN.
  - [x] Task 1.2. Keep the distortion consistent with the intrinsic parameters:
    - after updating `intrinsic` in `dataFromParams`, call `distortion.setIntrinsic(intrinsic)`, wrapping
      `RadialDistortionException` in `EvaluationException`.
    - in the `else` branch of `estimateRadialDistortion`, create the zero distortion and set its intrinsic too.
  - [x] Task 1.3. Split `dataFromParams(params)` into:
    - `commonDataFromParams(params)`: the intrinsic parameters plus the distortion. Returns the offset of the first
      view parameter.
    - `viewDataFromParams(params, viewPos, sample)`: rotation, center and camera of one view.

    Keep a full `dataFromParams(params)` that applies both to every view, for the final update after the fit. Add a
    `viewParamPos[]` array, built alongside `indexToView`, with the offset of each view's 6 parameters, so that
    `evaluateFunction(i, …)` only updates the common data and `samples.get(indexToView[i])`.
  - [x] Task 1.4. Compute the Jacobian only over the columns a point depends on:
    - In `createEvaluator.evaluate`, call `jacobian.initialize(0.0)`, then estimate the partial derivatives of the
      common parameters and the point's 6 view parameters.
    - Use either a `JacobianEstimator` over a compact sub-vector, through a listener that copies the sub-vector into
      a scratch copy of `params`, or a small forward-difference loop with the same step policy as
      `JacobianEstimator`.
    - Keep the current behaviour for `EvaluationException`: the point is ignored.
  - [x] Task 1.5. Update the tests that depend on the parameter layout, if any. For example, check
    `testEstimateRadialDistortionWhenSomeMarkersAreTransformedToInfinity` and the package-private `createEvaluator`
    call in `ErrorOptimizationCameraCalibratorTest`.
  - [x] Task 1.6. Add unit tests in `ErrorOptimizationCameraCalibratorTest`: _(ErrorOptimizationCameraCalibrator 91.1% line / 86.2% branch coverage; full suite 1173 tests pass; no new Checkstyle/PMD/CPD/SpotBugs issues)_
    - `testParamsRoundTrip`: `paramsFromData` → `dataFromParams` reproduces the rotations, centers, intrinsic
      parameters and k-params, including an identity rotation. Reach the private methods through
      `createEvaluator(...).createInitialParametersArray()` and a package-private hook if needed.
    - `testJacobianMatchesFullFiniteDifferences`: for a few points, the compact Jacobian equals a full numerical
      Jacobian over all parameters, with zeros in the other views' columns.
  - [x] Task 1.7. Run the calibration tests (`iru-java-test`, selector `ErrorOptimizationCameraCalibratorTest`)
    through the `iru-gate-runner` agent.

### Group 2 — Run the fit, handle non-convergence, report progress

Parallelizable: yes (single task; depends on Group 1)

- [x] Task 2. Run the Levenberg-Marquardt fit in `estimateRadialDistortion` _(java)_ _(ErrorOptimizationCameraCalibrator 88.8% line / 80.5% branch coverage; full suite 1177 tests pass; 0 Checkstyle/PMD/SpotBugs issues; the existing testCalibrate* tests now use 20-30 views and 20 fit iterations to keep runtime low)_
  - [x] Task 2.1. Fit:
    1. Before fitting, copy the initial parameters (`initParams.clone()`) and compute
       `initialError = computeReprojectionError(...)` from the initial state.
    2. Call `fitter.fit()`.
    3. Call `dataFromParams(fitter.getA())` to set every view, and compute `fittedError`.
  - [x] Task 2.2. Non-convergence policy:
    1. Catch `FittingException` and the numerical exceptions the solver lets out, such as `AlgebraException` or
       `SingularMatrixException` wrapped as `FittingException`. Check the actual types in `LevenbergMarquardtSolver.fit`.
    2. Mark `fitConverged = false`, take `fitter.getA()` (the best accepted parameters) and continue.
    3. On every path, keep the parameters with the lower re-projection error (`fittedError <= initialError`, else
       restore the initial copy with `dataFromParams`).
    4. Return the error of the kept state.
    5. `NotReadyException` and the remaining unexpected exceptions still become `CalibrationException`.
  - [x] Task 2.3. Add `private boolean fitConverged` and `public boolean isFitConverged()`. Reset it to `false` at the
    start of `calibrate()`, and set it to `true` only when `fit()` returns normally. Document it in the Javadoc: it
    is meaningful only after `calibrate()` with `estimateRadialDistortion` enabled. Also update the Javadoc of the
    class, of `estimateRadialDistortion` and of the LM getters/setters to describe the fit and the fallback.
    Example:
    ```java
    /**
     * Indicates whether the Levenberg-Marquardt fit of the last calibration converged.
     * When it does not converge, the calibrator keeps the initial or the best fitted parameters,
     * whichever has the lower average re-projection error.
     *
     * @return true if the fit converged, false otherwise or if it was not run.
     */
    public boolean isFitConverged() { return fitConverged; }
    ```
  - [x] Task 2.4. Progress:
    1. In the evaluator, count the evaluations of point index 0 (one per `mrqcof` pass) and set
       `fittingProgress = min(1, passes / (float) (levenbergMarquardtMaxIters + 1))`.
    2. Call `notifyProgress()`.
    3. Set `fittingProgress = 1.0f` and notify after the fit, on every path.
  - [x] Task 2.5. Remove the obsolete comment about the unrun step, if there is one, and make sure `getDistortion()`,
    `getIntrinsic()` and the samples' cameras return the kept parameters.
  - [x] Task 2.6. Test `testFitIsRunAndImprovesReprojectionError`:
    1. Simulate a circles pattern with known intrinsic parameters (realistic values, such as focal length ≈ 800,
       principal point ≈ (320, 240)), radial distortion (k1, k2) and ≥ 6 poses, with small Gaussian noise
       (σ ≈ 0.5 px) and no outliers, using a fixed-seed `Random`.
    2. Calibrate with the default settings and assert:
       - `fittedError < initialError` (expose the initial error through a package-private getter or listener
         capture),
       - `isFitConverged()` is `true`,
       - the estimated focal length, principal point and k1 lie closer to the truth than the initial estimate.

    The test must fail with the old code, which did not call `fit()`. Check that by temporarily reverting
    `fitter.fit()` locally.
  - [x] Task 2.7. Test `testFitConvergesFromPerturbedGroundTruth`: starting from the ground truth plus a small
    perturbation, the fit recovers the parameters within tolerance. This separates "the fit works" from "the initial
    estimate is poor", which the issue leaves open. If it fails, investigate the fit, not the starting point, before
    going on.
  - [x] Task 2.8. Test `testFitNotConvergedKeepsBestEstimate`:
    1. Set `setLevenbergMarquardtMaxIters(1)`, plus a tiny tolerance, so the fit stops early.
    2. Assert that `calibrate()` does not throw, that `isFitConverged()` is `false`, and that the returned
       re-projection error is ≤ the initial error.
    3. Add a case that forces a singular or degenerate fit (for example, very few markers), if one can be built
       reliably.
  - [x] Task 2.9. Test `testFittingProgressIsNotified`: a listener records `onCalibrateProgressChange` values. Assert
    that they are monotonically non-decreasing and that values above the intrinsic and distortion stages are
    reported, which means the fitting stage contributed.
  - [x] Task 2.10. Run the whole calibration test package, then the full suite (`iru-java-test`), through the
    `iru-gate-runner` agent. Fix any regressions in `testCalibrate*` caused by the changed results (tighter accuracy
    is expected). If runtime grows noticeably, check that the compact Jacobian from Task 1.4 is effective before
    adjusting the test limits. Check coverage of the changed class (`iru-java-coverage`).
  - [x] Task 2.11. Run `iru-java-code-quality` (Checkstyle, PMD, CPD, SpotBugs) through the `iru-gate-runner` agent
    against the baseline captured before Group 1, and fix any new findings.

### Group 3 — Changelog and documentation

Parallelizable: yes (single task; depends on Group 2)

- [x] Task 3. Document the change
  - [x] Task 3.1. `CHANGELOG.md` `[Unreleased]`:
    - under **Fixed**: "`ErrorOptimizationCameraCalibrator` now runs its Levenberg-Marquardt fit, so calibration
      results change (#47)." Add one line each for the rotation parametrization and the distortion intrinsic
      consistency.
    - under **Added**: `isFitConverged()` and the non-convergence fallback.
    - amend the #46 entry, which says the fit "is not being executed yet", so that it no longer contradicts this
      release.
  - [x] Task 3.2. Update `docs/modules/ROOT/pages/calibration/camera-calibration.adoc` (the fit, its defaults, the
    non-convergence fallback and `isFitConverged()`) and `whats-new.adoc` by running `/iru-update-docs`.
