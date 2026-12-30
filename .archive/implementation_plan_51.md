# Implementation Plan

## Task summary

Source: GitHub issue #51
Base branch: develop
Evidence: text; target: pr

`AlternatingCameraCalibrator` and `ErrorOptimizationCameraCalibrator` give their results in pieces: intrinsic parameters, a
`RadialDistortion` in pixels and, for each sample, a `PinholeCamera` without distortion. The issue asks them to also give
`DistortedPinholeCamera` instances (from `irurueta-geometry`): one of the calibrated device and one per view. It also asks
that the view results of `AlternatingCameraCalibrator` match its final parameters when the polishing does not converge or is
not run.

Choices made on the user's behalf (challenge them in review):

- **The new cameras are built once, just before `onCalibrateEnd`, and cleared when `calibrate()` starts.** This gives the
  null values of R6 and R7 without checking state in the getters. They are cleared before `onCalibrateStart`, while the
  existing `reset()` stays after it, so what existing getters return inside that callback does not change.
- **The best conic is kept, not recomputed.** The robust loop keeps the best intrinsic parameters and distortion but not the
  conic they come from. Keeping it too gives exactly the final intrinsic parameters, without inverting them back.
- **"Selected with the same rule as today" (R9) means running today's selection again** on the markers undistorted with the
  final distortion, starting from the inliers of the last robust iteration. `getHomographyInliers()` then returns the set
  really used, which is what AC10 compares with. The alternative is freezing the inliers of the last robust iteration, as
  the polishing does, but those were selected with the distortion of an earlier iteration.
- **Tests common to both calibrators go in `CameraCalibratorTest`**, parameterised by `CameraCalibratorMethod`, instead of
  being duplicated in both calibrator tests.

Open clarifications: none

## Acceptance criteria coverage

Criteria are abridged with "[...]"; the full text is in the issue.

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). For both calibrators, the camera of the device projects a point as its intrinsic parameters and `getDistortion()` do [...]" | unit test `CameraCalibratorTest` | Task 1.3, Task 1.4, Task 1.6 | text |
| 2 | "AC2 (R2). For both calibrators, the camera of each view projects the pattern markers as the existing results do [...]" | unit test `CameraCalibratorTest` | Task 1.1, Task 1.4, Task 1.6 | text |
| 3 | "AC3 (R3). For both calibrators, the distortion of the camera is normalised [...]" | unit test `CameraCalibratorTest` | Task 1.4, Task 1.6 | text |
| 4 | "AC4 (R4). For both calibrators, with distortion disabled the cameras have zero distortion [...]" | unit test `CameraCalibratorTest` | Task 1.4, Task 1.5, Task 1.6 | text |
| 5 | "AC5 (R5). For both calibrators, a pose that cannot be computed leaves a null view [...]" | unit test `CameraCalibratorTest` | Task 1.5, Task 1.6 | text |
| 6 | "AC6 (R6). For both calibrators, no camera is given when there is no result [...]" | unit tests `CameraCalibratorTest`, `CameraCalibratorSampleTest` | Task 1.2, Task 1.3, Task 1.6 | text |
| 7 | "AC7 (R6). For both calibrators, calls rejected before starting do not change the results [...]" | unit test `CameraCalibratorTest` | Task 1.5, Task 1.6 | text |
| 8 | "AC8 (R7). For both calibrators, results are published at the end [...]" | unit test `CameraCalibratorTest` | Task 1.5, Task 1.6 | text |
| 9 | "AC9 (R8). For both calibrators, instances are independent [...]" | unit test `CameraCalibratorTest` | Task 1.1, Task 1.3, Task 1.4, Task 1.6 | text |
| 10 | "AC10 (R9). Results match the final parameters when polishing does not converge [...]" | unit test `AlternatingCameraCalibratorTest` | Task 2.1, Task 2.2, Task 2.3, Task 2.5 | text |
| 11 | "AC11 (R9). Results match the final parameters when polishing is not run [...]" | unit test `AlternatingCameraCalibratorTest` | Task 2.3, Task 2.5 | text |
| 12 | "AC12 (R9). A view that fails in the final step is left null [...]" | unit test `AlternatingCameraCalibratorTest` | Task 2.3, Task 2.5 | text |
| 13 | "AC13 (R10). Existing behaviour is preserved [...]" | existing unit tests of `com.irurueta.ar.calibration`; diff of their assertions | Task 1.7, Task 2.6 | text |
| 14 | "AC-DOC. Functional documentation: Antora module ROOT [...]" | `/iru-update-docs`, `npm run build`, `npm run validate:mermaid` | Task 4 | none |

## Current code state

All classes are in `src/main/java/com/irurueta/ar/calibration/`.

- **`CameraCalibrator`** (abstract): protected fields `intrinsic`, `iac`, `distortion`, `samples`, `locked`. `reset()` clears
  the results of the instance and of its samples. `estimateIntrinsicParameters(...)` fits the homography of each view:
  `HomographyFit.fit` with the robust inliers, then `HOMOGRAPHY_SELECTIONS` (2) times `selectMarkers` followed by a fit of
  `HOMOGRAPHY_FIT_ITERATIONS` (10). Patterns of 4 markers keep the exact homography. `getHomographyFits()` and
  `getHomographyInliers()` are package-private and have one element per sample.
- **`RadialDistortionCameraCalibrator`** (package-private base of both calibrators): holds `distortionEstimator`.
  `gatherPoints(...)` computes the pose of every sample with a homography, so poses only exist when distortion is estimated.
- **`AlternatingCameraCalibrator`**: `calibrate()` keeps `bestIntrinsic` and `bestDistortion`, but the conic, homographies and
  poses stay from the last iteration. `polish(...)` returns early without redundancy, and calls `apply(...)` only when it
  converges. `apply(...)` sets the conic and computes every pose again. `Polishing.undistort(...)` uses
  `UNDISTORT_ITERATIONS` (200) and `UNDISTORT_TOLERANCE` (1e-14).
- **`ErrorOptimizationCameraCalibrator`**: `dataFromParams(...)` updates intrinsic parameters, distortion and the camera of
  every view, so its poses already match its final parameters.
- **`CameraCalibratorSample`**: `getRotation()`, `getCameraCenter()`, `getCamera()`. `computeCameraPose(...)` clears them, then
  throws `CalibrationException` when it fails.
- **`irurueta-geometry` 1.7.0-SNAPSHOT** (published build 85, 2026-12-28): `DistortedPinholeCamera` (`copy()` is a deep copy)
  needs a distortion in normalised coordinates. `RadialDistortion.distort` with the calibrated intrinsic parameters is
  equivalent to the same coefficients with the default ones applied in normalised coordinates.
- **Tests** in `src/test/java/com/irurueta/ar/calibration/`: `CalibrationSimulation` builds the scenes.
  `createAcceptanceSimulation` and `createAcceptanceCalibrator` of `AlternatingCameraCalibratorTest` give the scene with 0.5 px
  of noise. The only assertions expecting no pose without distortion are in `AlternatingCameraCalibratorTest` (lines 1504-1518
  and 1740-1754) and `ErrorOptimizationCameraCalibratorTest` (lines 2218-2232 and 2440-2454).

## Implementation steps

### Group 1 — Calibrators

Parallelizable: no — Task 2 needs the publication of the cameras added by Task 1, and both edit `CameraCalibrator` and
`AlternatingCameraCalibrator`.

- [x] **Task 1. Give `DistortedPinholeCamera` results in both calibrators** _(java)_ — tests in `CameraCalibratorTest` (AC1-AC9, both methods) and `CameraCalibratorSampleTest`; line/branch coverage: `CameraCalibrator` 97.26%/92.26%, `CameraCalibratorSample` 95.74%/92.86%, `RadialDistortionCameraCalibrator` 97.08%/96.55%, `ErrorOptimizationCameraCalibrator` 93.68%/88.32%; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. `CameraCalibratorSample`: add the private field `distortedCamera` (null by default), the public
    `getDistortedCamera()` and a package-private `setDistortedCamera(DistortedPinholeCamera)`. The getter returns a deep copy
    or null:
    ```java
    public DistortedPinholeCamera getDistortedCamera() {
        return distortedCamera != null ? distortedCamera.copy() : null;
    }
    ```
    Its Javadoc says when it is null and that each call returns a new independent instance.
  - [x] Task 1.2. `CameraCalibratorSampleTest`: test that the getter is null by default, and that it returns an equivalent
    but different instance after setting it. Existing tests stay unchanged.
  - [x] Task 1.3. `CameraCalibrator`: add the private field `estimatedDistortedCamera`, the public
    `getEstimatedDistortedCamera()` (deep copy or null, same Javadoc content) and two package-private methods:
    `setEstimatedDistortedCamera(...)` and `clearDistortedCameras()`, which sets to null the camera of the instance and of all
    its samples.
  - [x] Task 1.4. `RadialDistortionCameraCalibrator`: add the package-private `publishDistortedCameras()`:
    - Coefficients: a clone of `distortion.getKParams()`, or `new double[distortionEstimator.getNumKParams()]` when
      `distortion` is null.
    - Distortion: `new RadialDistortion(coefficients)`, without calling `setIntrinsic`, so that it stays normalised. Use one
      instance, with its own array, per camera.
    - Device: a `PinholeCamera` with a copy of `intrinsic`, an identity `MatrixRotation3D` and center (0, 0, 0).
    - Views: a copy of `sample.getCamera()`, or null when the sample has no camera.
  - [x] Task 1.5. `calibrate()` of both calibrators:
    - Call `clearDistortedCameras()` right after `locked = true`, before `onCalibrateStart`.
    - When distortion is not estimated, compute the pose of every sample with a homography. If `computeCameraPose` throws
      `CalibrationException`, set rotation, center and camera to null explicitly (an override may throw before clearing them)
      and go on. Put this in one shared method of `RadialDistortionCameraCalibrator` that computes the pose of a sample and
      tells whether it succeeded, because Task 2 reuses it.
    - Call `publishDistortedCameras()` right before `onCalibrateEnd`, with or without a listener. A calibration that throws
      never reaches it.
    - Keep each addition to a single call: both `calibrate()` methods are already similar and CPD must stay at 0 findings.
    - Update the Javadoc of `getCamera()`, `getRotation()` and `getCameraCenter()`: poses are now also available without
      distortion.
  - [x] Task 1.6. `CameraCalibratorTest`: tests of AC1 to AC9, parameterised with `@EnumSource(CameraCalibratorMethod.class)`,
    using `CalibrationSimulation` and a fixed seed. Names follow `methodBeingTested_whenCondition_expectedResult`, e.g.
    `getEstimatedDistortedCamera_whenDistortionEstimated_projectsAsExistingResults`.
    - AC3 also with `getDistortionEstimator().setNumKParams(3)`. No existing calibrator test uses 3 coefficients. If a
      calibrator fails with 3, stop and report it instead of dropping the case.
    - AC5: a sample subclass whose `computeCameraPose` throws.
    - AC6: a new calibrator and new samples; a sample with all its markers on y = 0; and subclasses of both calibrators whose
      `estimateRadialDistortion` calls the original method and then throws.
    - AC7: `setPattern(null)` for `NotReadyException`, and a nested `calibrate()` in `onCalibrateStart` for `LockedException`.
    - AC8: second of two calibrations, with a Mockito mock of `CameraCalibratorListener` (`doAnswer`) recording the getters of
      the calibrator and of all samples in the seven callbacks.
    - AC9: also change the focal length, rotation and center inside the returned linear camera.
  - [x] Task 1.7. In the four test blocks listed in "Current code state", replace the assertions of null poses with non-null
    ones, and `assertEquals(0, estimatedCams)` with `assertTrue(estimatedCams > 0)`. Correct the comment above each of the
    four. Change no other assertion.
- [x] **Task 2. Match the view results of `AlternatingCameraCalibrator` to its final parameters without polishing** _(java)_ — AC10-AC12 tests in `AlternatingCameraCalibratorTest`; line/branch coverage: `AlternatingCameraCalibrator` 96.56%/90.30%; no new Checkstyle/PMD/CPD/SpotBugs issues. Full suite: 4916 run, 0 failures, 6 skipped.
  - [x] Task 2.1. `CameraCalibrator`: extract from `estimateIntrinsicParameters` the first fit and the
    `HOMOGRAPHY_SELECTIONS` loop into a package-private method that takes the initial homography, ideal markers, markers and
    initial inliers, and returns the fit and its inliers (a package-private record). Pure refactoring: results must be
    identical, bit by bit, for the same seed.
  - [x] Task 2.2. `AlternatingCameraCalibrator.calibrate()`: keep `bestIac` along with `bestIntrinsic` and `bestDistortion`, and
    restore it with them. The polishing must keep starting at the same state, so polished results do not change.
  - [x] Task 2.3. `AlternatingCameraCalibrator`: when distortion is estimated and `polishingConverged` is false after
    `polish(...)` (not run, stopped by an exception or not converged), for each sample with a homography:
    1. Undistort its sampled markers with the final distortion, `UNDISTORT_ITERATIONS` and `UNDISTORT_TOLERANCE`. A marker that
       cannot be undistorted is kept as sampled, as `undistortIfPossible` does, and not used by the fit. Set them with
       `setUndistortedMarkers`.
    2. With more than 4 markers, fit with the method of Task 2.1, starting from the current homography and inliers. With 4
       markers, use `sample.estimateHomography(...)`, which gives the exact homography.
    3. Update the elements of the sample in `homographyFits` and `homographyInliers`.
    4. Compute the pose with the shared method of Task 1.5 and the final intrinsic parameters.
    5. If the homography or the pose cannot be computed, set homography, rotation, center and camera to null and go on.

    `getCovariance()` stays null in this case, and `apply(...)` does not change.
  - [x] Task 2.4. Correct the Javadoc of the class, `polish(...)`, `isPolishingConverged()` and
    `setMaxPolishingIterations(...)` where they say that the result of the robust iterations is kept: it is for the intrinsic
    parameters and the distortion, and view results are computed again to match them.
  - [x] Task 2.5. `AlternatingCameraCalibratorTest`: tests of AC10, AC11 and AC12.
    - AC10: `createAcceptanceSimulation` with `setMaxPolishingIterations(1)`. The refit of the test uses
      `HomographyFit.fit(sample.getHomography(), idealMarkers, undistorted, getHomographyInliers().get(i), 10)`, with markers
      undistorted with `getDistortion().undistort(point, result, 200, 1e-14)`.
    - AC11: same checks with the setup of `calibrate_whenFourMarkersAndDistortionEstimated_doesNotPolish`. Share the checks in
      a private helper.
    - AC12: `setMaxIterations(1)`, `setMaxPolishingIterations(1)` and a sample subclass whose `computeCameraPose` throws from its
      second call on.
  - [x] Task 2.6. Run the existing tests of `com.irurueta.ar.calibration` through the `iru-gate-runner` agent (skill
    `iru-java-test`). Look in particular at `calibrate_whenDistortionEstimated_polishingConvergesAndLowersReprojectionError`,
    which compares the polished result with one that now has matching view results. If it fails, report the figures: do not
    relax its assertion.

### Group 2 — Validation of the Javadoc and changelog

Parallelizable: yes

- [x] **Task 3. Changelog and site build** — _(java)_ — `CHANGELOG.md` updated, `mvn site` ends in `BUILD SUCCESS`; no Java source or test changed, so no coverage or quality validation applies.
  - [x] Task 3.1. `CHANGELOG.md`, "Unreleased": an "Added" entry with both getters (#51), and a "Changed" entry with the two
    changes to existing results: view poses are also estimated with distortion estimation disabled, and the view results and
    conic of `AlternatingCameraCalibrator` match its final parameters without polishing convergence.
  - [x] Task 3.2. Run `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` and check that it ends in `BUILD SUCCESS`.

### Group 3 — Functional documentation

Parallelizable: yes

- [x] **Task 4. Update the Antora documentation (AC-DOC)** — `camera-calibration.adoc` and `whats-new.adoc` updated; `npm run build` with an empty log, `npm run validate:mermaid` passed (7 diagrams); no Java source or test changed, so no coverage or quality validation applies.
  - [x] Task 4.1. Run `/iru-update-docs target: antora pages: docs/modules/ROOT/pages/calibration/camera-calibration.adoc
    docs/modules/ROOT/pages/whats-new.adoc content: api, equations, uml-class`:
    - `camera-calibration.adoc`: a new section with both getters, when they are null, an example projecting and undistorting
      a point, the projection equations with normalised radial distortion (MathJax), and a Mermaid class diagram of the
      calibrators, the sample and `DistortedPinholeCamera`. Add `DistortedPinholeCamera` and `CameraCalibratorSample` to "Key
      classes", and the new getter to "Example". Correct the section "Polishing phase of `AlternatingCameraCalibrator`", which
      says that the result of the robust iterations is kept.
    - `whats-new.adoc`: the new getters and the two changes to existing results.
  - [x] Task 4.2. In `docs/`, run `npm run build` (no warnings or errors in its log) and `npm run validate:mermaid`, after
    `npm i --no-save mermaid@11 jsdom@31 puppeteer@25`. Check that `package.json` and `package-lock.json` do not change.
