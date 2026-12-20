# Use the irurueta-geometry lens distortion model instead of the local Distortion classes

## Task summary

The lens distortion model and its estimators now live in `irurueta-geometry`. Delete the copies in this library and make
the camera calibrators use the geometry classes, so that there is a single implementation shared by all irurueta
libraries.

Source: GitHub issue #41
Base branch: develop
Evidence: text; target: pr

Decided by the user:

- **The local classes are removed now**, with no deprecated copies. This breaks the public API, like #44, so both go in
  the same major version.
- **The calibrators keep the refinement over the inliers** that the robust estimators of `irurueta-geometry` do by
  default. Calibration results may change slightly.

Choices made, open to change during review:

- **`pom.xml` is not changed.** It already uses `irurueta-geometry` 1.7.0-SNAPSHOT, and the published snapshot (build 66,
  2026-12-19) contains all the classes. The version of this library is chosen when releasing.
- **#41 goes before #47.** Issue #41 suggests the opposite, but #47 gives a reason: this change modifies the distortion
  estimate that its fit starts from.
- **No estimation of the new models** (tangential, fisheye...) in the calibrators. The issue makes it an optional,
  separate follow-up.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "No distortion model class is duplicated between irurueta-ar and irurueta-geometry, except deprecated delegates during the transition" | `git ls-files` lists no distortion class other than `RadialDistortionCameraCalibrator`; build compiles | Task 2, Task 5.3 | text |
| 2 | "The remaining calibration tests pass without changing their assertions" | unit tests of `com.irurueta.ar.calibration`; diff of the tests shows only imports | Task 2.7, Task 5.1, Task 5.4 | text |
| 3 | "Check the behaviour of `RadialDistortion` against the current implementation" | numeric comparison of both classes in a scratch program | Task 1 | text |
| 4 | "Compare the public API with `javap -protected` against `develop`" | `javap -protected` diff of the calibrators | Task 5.5 | text |
| 5 | "Update the docs and the CHANGELOG with the moved packages" | review of the diff; Antora build | Task 3, Task 4 | none |
| 6 | derived: Checkstyle, PMD, CPD and SpotBugs stay at zero findings with no new exclusions | reports | Task 5.2 | text |

## Current code state

**Geometry classes.** `com.irurueta.geometry.distortion` and `com.irurueta.geometry.distortion.estimators` contain the 18
public classes to remove here, with the same names. Compared with `javap -protected`, their API adds members and differs
in:

- `DistortionException` extends `GeometryException`, and `RadialDistortionEstimatorException` extends
  `GeometryEstimatorException`. They extended `ARException` and `CalibrationEstimatorException`.
- `RadialDistortion.distort(Point2D, Point2D)` and both `undistort(Point2D, Point2D, ...)` declare `DistortionException`.
  It is thrown when the input or the result is not finite.
- The constructor of the abstract class `Distortion` is `protected`.
- `RadialDistortion` still has the default 20 iterations and `1e-5` tolerance in `undistort`.

**To remove, main (20 files, about 5,200 lines):**

- `src/main/java/com/irurueta/ar/calibration` (5): `Distortion`, `DistortionException`, `DistortionKind`,
  `RadialDistortion`, `RadialDistortionException`.
- `src/main/java/com/irurueta/ar/calibration/estimators` (15): `RadialDistortionEstimator`, its LMSE and weighted
  versions, `RadialDistortionEstimatorListener`, `RadialDistortionEstimatorType`, `RadialDistortionEstimatorException`,
  `RadialDistortionRobustEstimator`, its RANSAC, LMedS, MSAC, PROSAC and PROMedS versions,
  `RadialDistortionRobustEstimatorListener`, and the package-private `RadialDistortionEquations` and
  `RadialDistortionInnerListener`.

**To remove, tests (13 files, about 6,900 lines, 129 tests):** every file of `src/test` with `Distortion` in its name. The
suite has 1,292 tests, so 1,163 remain.

**To keep:** `RadialDistortionCameraCalibrator`, the package-private base class of both calibrators. Also
`RobustEstimatorBase` and `CalibrationEstimatorException`, used by the absolute conic and quadric estimators.

**To adapt:**

- `CameraCalibrator` (field `distortion`, `getDistortion()`) and `CameraCalibratorListener`
  (`onRadialDistortionEstimationEnds`): same package as the local model, so they need a new import.
- `RadialDistortionCameraCalibrator`: imports of the robust estimators and their listener.
- `AlternatingCameraCalibrator`: new import, and the multi-catch
  `GeometryException | NumericalException | DistortionException` no longer compiles.
- `ErrorOptimizationCameraCalibrator`: `evaluateFunction` and `computeReprojectionError` call `distortion.distort`.
  - `computeReprojectionError` is called inside a `try` that already wraps any exception in a `CalibrationException`.
  - `evaluateFunction` is called from `JacobianEstimator` and Levenberg-Marquardt callbacks, which allow
    `EvaluationException`. It is never executed today, because the fit is not run (#47), so no test can reach it.
- `AlternatingCameraCalibratorTest` and `ErrorOptimizationCameraCalibratorTest`: imports.

**Documentation:** `camera-calibration.adoc` and `robust-vs-nonrobust.adoc` name the local classes. `index.adoc` only
mentions radial distortion as a feature. `spotbugs-exclude.xml` has no entry for the removed classes.

## Implementation steps

### Group 1 — Compare both implementations before removing one

Parallelizable: yes

- [x] **Task 1. Compare `RadialDistortion` of both libraries** _(java)_
  - [x] Task 1.1. In a scratch folder outside the repository, write a small program that uses
    `com.irurueta.ar.calibration.RadialDistortion` and `com.irurueta.geometry.distortion.RadialDistortion` with the same
    center, focal lengths, skew and coefficients. Do not commit it.
  - [x] Task 1.2. Compare `distort` and `undistort` (default and explicit iterations and tolerance) over a grid of finite
    points, with one, two and three coefficients, and with and without center and intrinsics. Expect differences no larger than
    `1e-12` for `distort` and `1e-5` for `undistort`.
  - [x] Task 1.3. Compare `setFromPointsAndCenter` and `LMSERadialDistortionEstimator` with default intrinsics and points
    not aligned with the center. Expect the same coefficients up to `1e-9`.
  - [x] Task 1.4. Record the largest differences in this plan. If they are larger than expected, and the fixes listed in
    the comments of #41 do not explain them, stop and report it.
    - Result (scratch program outside the repository, not committed). Grid of 3,969 finite points (21 x 21 per case; 1, 2 and 3 coefficients; no center, center,
      center plus focal lengths 2.0 and 1.5 and skew 0.1):
      - `distort`: largest difference `0.0` (identical results). Expected at most `1e-12`.
      - `undistort` default (20 iterations, `1e-5`): largest difference `0.0`. Expected at most `1e-5`.
      - `undistort` explicit (100 iterations, `1e-12`): largest difference `0.0`. No exception mismatches.
      - `setFromPointsAndCenter` (two points, without and with center not aligned with the points): largest difference
        `1.24e-15`. Expected at most `1e-9`.
      - `LMSERadialDistortionEstimator`, 12 points not aligned with the center, 1, 2 and 3 coefficients, with and without
        `setLMSESolutionAllowed` and center, data without noise: largest difference `3.35e-14`. Expected at most `1e-9`.
      - Same estimator with noise of `1e-3` in the distorted points: coefficients differ a lot (largest `0.12` with 1
        coefficient, `0.16` with 2, `8.4` with 3). The geometry result stays close to the true values (`-0.05`, `0.01`,
        `-0.002`) and the local one does not. Cause found by comparing sources: the local `RadialDistortionEquations`
        divides every row of the system by its norm (this changes the weight of each point, so the least squares
        solution), while geometry `RadialDistortionEstimator.solve` scales columns only, as documented in its Javadoc.
        With exact data both solve to the same coefficients. The comments of #41 were read afterwards: they list the weighted
        estimator fix and the aligned points fix, not the row normalization. The comparisons of the plan (exact data) are
        all within tolerance.

### Group 2 — Switch to the geometry classes

Parallelizable: yes

- [x] **Task 2. Replace the local distortion classes** _(java)_ — a single task, because the code only compiles again once
  all its steps are done
  - [x] Task 2.1. Delete the 20 main files with `git rm`, and the 13 test files. Check the list against the counts above.
  - [x] Task 2.2. `CameraCalibrator` and `CameraCalibratorListener`: import
    `com.irurueta.geometry.distortion.RadialDistortion`.
  - [x] Task 2.3. `RadialDistortionCameraCalibrator`: import the robust estimators and their listener from
    `com.irurueta.geometry.distortion.estimators`. Keep the default refinement, and state it in the Javadoc of
    `distortionEstimator`.
  - [x] Task 2.4. `AlternatingCameraCalibrator`: import `RadialDistortion` and reduce the multi-catch:
    ```java
    } catch (final GeometryException | NumericalException e) {
    ```
  - [x] Task 2.5. `ErrorOptimizationCameraCalibrator`: import `RadialDistortion` and `DistortionException`.
    - `computeReprojectionError` declares `throws DistortionException`.
    - `evaluateFunction` declares `throws EvaluationException` and wraps the distortion error. The `evaluate` method of the
      anonymous `MultiVariateFunctionEvaluatorListener` declares it too.
      ```java
      try {
          distortion.distort(undistortedPoint, distortedPoint);
      } catch (final DistortionException e) {
          throw new EvaluationException(e);
      }
      ```
    - Update the Javadoc of both methods. Do not run the fit: that is #47.
  - [x] Task 2.6. `AlternatingCameraCalibratorTest` and `ErrorOptimizationCameraCalibratorTest`: change only the imports.
    Keep `com.irurueta.ar.calibration.estimators.*` only if it is still used.
  - [x] Task 2.7. Compile main and test code, and run the tests of `com.irurueta.ar.calibration` and its subpackages.
    Delegate the run to `iru-gate-runner`. If another file needs a change, or a test fails, stop and report it. Do not
    change assertions, tolerances or the number of iterations.

### Group 3 — Documentation and changelog

Parallelizable: yes

- [x] **Task 3. Update the changelog**
  - [x] Task 3.1. In `CHANGELOG.md`, under `[Unreleased]` / `### Removed`, name the removed classes and the packages that
    replace them, so that users know which imports to change (#41).
  - [x] Task 3.2. Under `### Changed`, describe what changes for users of the calibrators (#41):
    - `getDistortion()`, `onRadialDistortionEstimationEnds` and the protected fields use the geometry types.
    - The estimated distortion is refined over the inliers by default, so calibration results may change.
    - `DistortionException` and `RadialDistortionEstimatorException` no longer extend `ARException`, and `distort` and
      `undistort` declare `DistortionException`.
    - Intrinsic parameters that cannot be inverted now make the robust estimation fail instead of being ignored.
  - [x] Task 3.3. Check the unreleased entries of #35 that mention `distortionEstimator` and
    `distortionEstimatorListener`. Correct them only if they are no longer true.
- [x] **Task 4. Update the documentation**
  - [x] Task 4.1. `docs/modules/ROOT/pages/calibration/camera-calibration.adoc`: name
    `com.irurueta.geometry.distortion.RadialDistortion` and
    `com.irurueta.geometry.distortion.estimators.RadialDistortionEstimator`, say that they come from `irurueta-geometry`,
    and mention the refinement over the inliers.
  - [x] Task 4.2. In the "Key classes" table of that page, point `RadialDistortion` to `irurueta-geometry`. Use the
    `develop` branch in the source link, because the class is not in its `master` branch yet:
    - `https://github.com/albertoirurueta/irurueta-geometry/blob/develop/src/main/java/com/irurueta/geometry/distortion/RadialDistortion.java`
    - `https://albertoirurueta.github.io/irurueta-geometry/mvn-site/apidocs/com/irurueta/geometry/distortion/RadialDistortion.html`
  - [x] Task 4.3. `docs/modules/ROOT/pages/estimation/robust-vs-nonrobust.adoc`: say in the "Radial distortion" row that
    these estimators belong to `irurueta-geometry`, and correct any text saying that all of them are in this library.
  - [x] Task 4.4. Leave `index.adoc` and `whats-new.adoc` as they are, unless they name a removed class.
  - [x] Task 4.5. Run `/iru-update-docs` and build the Antora site to check the links.

### Group 4 — Final validation

Parallelizable: no — it validates the result of all the previous groups

- [x] **Task 5. Validate the whole change**
  - [x] Task 5.1. Run `mvn clean install -P '!extras'` through `iru-gate-runner`. Expect 1,163 tests and no failures. Some
    tests use random data: if one fails, check whether it also fails on `develop` and report it, instead of only running
    it again.
  - [x] Task 5.2. Run `mvn checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs` after compiling. Expect zero findings
    and no new suppression or exclusion.
  - [x] Task 5.3. Check that the first command lists only `RadialDistortionCameraCalibrator.java`, and that the second one
    prints nothing:
    ```bash
    git ls-files 'src/*Distortion*'
    ```
    ```bash
    git grep -nE 'com\.irurueta\.ar\.calibration\.(estimators\.)?[A-Za-z]*Distortion' -- src docs/modules README.md
    ```
  - [x] Task 5.4. Check that the diff of `src/test` against `develop` only has deleted files and import changes.
  - [x] Task 5.5. Compare the public API of `CameraCalibrator`, `CameraCalibratorListener`, `AlternatingCameraCalibrator`
    and `ErrorOptimizationCameraCalibrator` with `javap -protected` against `develop`. Expect only the changes of type
    described in the changelog.
  - [x] Task 5.6. Check the line coverage of the five adapted classes. `evaluateFunction` stays uncovered until #47, and
    that is accepted.
  - [x] Task 5.7. Run `/iru-check-security`.

### Added after the validation — Ignore markers at infinity

- [x] **Task 6. Fix a regression found when repeating the tests** _(java)_
  - [x] Task 6.1. Cause: `RadialDistortion.distort` of `irurueta-geometry` throws `DistortionException` for points that are
    not finite, and the local class returned `NaN`. An inaccurate homography sends a few markers to infinity (about 1 in
    60,000), and one of them made the whole calibration fail. About 80% of the calibrations of
    `AlternatingCameraCalibratorTest.testCalibrateMixedPatternDistortionAndOutliers` failed, and none on `develop`. That
    test failed 10 of 100 times, because it only needs one valid calibration out of 10.
  - [x] Task 6.2. Fix, approved by the user: `AlternatingCameraCalibrator` and `ErrorOptimizationCameraCalibrator` skip
    those markers when computing the error, using `RadialDistortionCameraCalibrator.distortIfPossible`. This replaces
    the `throws DistortionException` of `computeReprojectionError` in Task 2.5.
  - [x] Task 6.3. New test `testEstimateRadialDistortionWhenSomeMarkersAreTransformedToInfinity` in both calibrator tests.
    It always fails without the fix. These are the only changes of the tests besides imports.
  - [x] Task 6.4. Validation: 1,165 tests pass, zero findings of Checkstyle, PMD, CPD and SpotBugs, and no failures when
    repeating the affected tests (100 times each for the alternating calibrator, 200 for the error optimization one).
