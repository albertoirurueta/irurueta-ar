# Implementation Plan

## Task summary

Source: GitHub issue #90
Base branch: develop
Evidence: text; target: pr

Issue #90 "Error ellipsoids and standard deviations of reconstructed points and cameras" (part 3 of #38) asks that the
covariances that #88 gives to every `ReconstructedPoint3D` and `EstimatedCamera` can be read directly: an `Accuracy3D`
(error ellipsoid at a confidence) of a point and of a camera centre, optionally with the relative error of the scale
(R11), and the standard deviations of the rotation increments and of the intrinsic parameters of a camera (R12).

Choices made on the user's behalf (challenge them in review):

- **API.** `ReconstructedPoint3D.getAccuracy(confidence)` and `getAccuracy(confidence, relativeScaleError)`;
  `EstimatedCamera.getCenterAccuracy(confidence)` and `getCenterAccuracy(confidence, relativeScaleError)`,
  `getRotationStandardDeviations()` and `getIntrinsicParametersStandardDeviations()`. Nothing is stored: each call
  computes a new result, so the serialized form and `ReconstructionCodec` do not change.
- **Standard deviations are arrays** in the order of `BundleAdjusterResult`: 3 rotation increments, and horizontal focal
  length, vertical focal length, horizontal principal point, vertical principal point and skewness. An intrinsic
  parameter that the estimation fixed has 0, as its covariance has zeros. A 6 x 6 covariance gives null.
- **Scale error.** A relative error `e` of the scale moves everything along the line to the origin of the reconstruction,
  so it adds `e^2 X X'` to the covariance, where `X` are the inhomogeneous coordinates. The shorter overloads use 0. A
  negative, NaN or infinite error throws `IllegalArgumentException`, as the standard deviation of the baseline does.
- **Arguments are checked first**, so an invalid confidence or error throws also when there is no covariance. A
  confidence of 1 is valid and gives an infinite ellipsoid, as `Accuracy3D` documents.
- **Null result** when there is no covariance, when it has elements that are not finite, or when a non-zero scale error
  is given and the coordinates of the point or centre are missing or not finite. With an error of 0 the
  coordinates are not needed.
- **A covariance of an unexpected size** (not 3 x 3 for a point; neither 6 x 6 nor 11 x 11 for a camera) is an error of
  whoever set it: `IllegalStateException`, rather than a misleading null or number.
- **Degenerate covariances are accepted.** The pose block of the reference camera is zero and the centre of the second
  camera has no uncertainty along the baseline. `Accuracy3D` was checked with rank 0, 1 and 2 matrices: it gives semi-axes
  of length 0 and a valid rotation. `Accuracy3D` gives the semi-axes from largest to smallest.
- **The camera is not modified.** The centre is `getCameraCenter()` when available, otherwise it is computed on a copy of
  the camera, because `computeCameraCenterSVD()` normalizes the matrix in place.
- **Reuse.** `Accuracy3D` of `irurueta-geometry` does all the confidence maths. The published snapshot (2026-12-28) has the
  same `Accuracy`, `Accuracy3D` and `PinholeCamera` as the local one. No dependency is added.
- **Rotation axes.** The issue says that `BundleAdjusterResult` describes the axes of the rotation increments, but it only
  names them. `AdjustedView` computes `exp(d) R`, so they are the x, y and z axes of the camera frame. That Javadoc is
  completed.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC10 (R11). A point whose covariance is diag(1e-4, 4e-4, 9e-4) gives, at a confidence of 0.95, an ellipsoid with semi-axes 0.02795, 0.0559 and 0.08385 (2.795 standard deviations), within 1e-4. A point or camera without covariance returns null. A confidence of 0 or less, above 1, or NaN throws `IllegalArgumentException`" | unit tests `ReconstructedPoint3DTest` and `EstimatedCameraTest` | Task 1, Task 2, Task 3 | text |
| 2 | "AC6 (R11). With a relative scale error of 0.01, as `KnownBaselineSparseReconstructor` reports for a baseline of 2 with a standard deviation of 0.02, the accuracy of a point at distance d from the origin has its variance along that direction increased by (0.01 d)^2, within a relative 1e-9" | unit test `ReconstructedPoint3DTest` | Task 1, Task 2 | text |
| 3 | "AC11 (R12). A camera whose covariance has 1e-6, 4e-6 and 9e-6 in its rotation diagonal gives rotation standard deviations of 1e-3, 2e-3 and 3e-3 rad. A 6 x 6 covariance gives no standard deviation for the intrinsic parameters (null)" | unit test `EstimatedCameraTest` | Task 1, Task 3 | text |
| 4 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `sfm/uncertainty.adoc` (update), `whats-new.adoc` (update); content: equations (confidence of an ellipsoid; effect of the relative scale error), figures (error ellipsoid at two confidences), api (one example); formats: MathJax for equations, SVG for figures. Verification: cli — in `docs/`, `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0" | `/iru-update-docs`, then the Antora command exits with 0 | Task 4 | none |

## Current code state

Main sources are under `src/main/java/com/irurueta/ar/sfm/`, tests under `src/test/java/com/irurueta/ar/sfm/`.

- `ReconstructedPoint3D` and `EstimatedCamera`: serializable beans with `getCovariance()` / `setCovariance(Matrix)`, which
  do not check the size. Null when there is no covariance.
- Covariance of a point: 3 x 3, inhomogeneous coordinates. Covariance of a camera (`BundleAdjusterResult`): rows 0-2
  rotation increments, 3-5 centre and, only when estimated, 6-10 `fx, fy, px, py, s`. `EuclideanReconstruction` has the
  private constants `CENTRE_START` and `CENTRE_END` for the centre.
- `KnownBaselineSparseReconstructor.getRelativeScaleError()` returns the relative error of the scale, which no covariance
  includes. Its Javadoc and `KnownBaselineSparseReconstructorConfiguration.setBaselineStandardDeviation` are the places to
  point to the new methods.
- `AdjustedView.updateRotation()`: the rotation is `exp(increment) * R`.
- `com.irurueta.geometry.Accuracy3D(Matrix, double)`: keeps a reference to the matrix; throws
  `IllegalArgumentException` for a wrong size or confidence, and `NonSymmetricPositiveDefiniteMatrixException` (checked)
  when the decomposition fails, as with NaN.
- `PinholeCamera.getCameraCenter()` throws `NotAvailableException` (checked) unless `isCameraCenterAvailable()`;
  `new PinholeCamera(camera)` is a deep copy; `computeCameraCenterSVD()` throws `CameraException`.
- Tests: `ReconstructedPoint3DTest`, `EstimatedCameraTest`, `BundleAdjusterResultTest`,
  `KnownBaselineSparseReconstructorTest`.
- Docs: `docs/modules/ROOT/pages/sfm/uncertainty.adoc` (sections "Scale" and "Example" say to add the relative error by
  hand and read variances from the matrix), `whats-new.adoc`, `CHANGELOG.md`, images in
  `docs/modules/ROOT/images/sfm/` (hand-written SVG, 700 px wide, white background).

Conventions: see `CLAUDE.md` (Javadoc on private members checked by `mvn site`, `final var`, member order, test names,
named constants in tests, no AssertJ).

## Implementation steps

### Group 1 — Parallelizable: yes

- [x] **Task 1. Add `CovarianceAccuracy`** _(java)_ — tests in CovarianceAccuracyTest (33), full suite 4696 run, 0 failures, 4 skipped. `CovarianceAccuracy`
  93.9% line (the unreachable-in-tests decomposition catch), 100% branch; `BundleAdjusterResult` (Javadoc only) 100% line.
  No new Checkstyle (main and test), PMD, CPD or SpotBugs issues; `mvn site` succeeds.
  Note for Tasks 2-4: with confidence 1 and a rank-deficient covariance, `Accuracy3D` gives NaN (0 x infinity) for the
  zero semi-axes, and for all of them with a zero covariance.
  - [x] Task 1.1. Create the package-private final class `CovarianceAccuracy.java` with static methods only:
    ```java
    static void checkRelativeScaleError(double relativeScaleError) // IllegalArgumentException if negative or not finite
    static Accuracy3D accuracy(Matrix covariance, double confidence, double relativeScaleError, Point3D position)
    static double[] standardDeviations(Matrix covariance, int start, int count)
    ```
    - `accuracy`: `covariance` is a 3 x 3 matrix or null, and `position` can be null. Check both numbers first (let
      `new Accuracy3D(confidence)` check the confidence). Return null as described in the Task summary. Work on a copy of
      the matrix, so that the result shares nothing with the bean, and add `e^2 X X'` to it only when `e > 0`. Turn
      `NonSymmetricPositiveDefiniteMatrixException` into null.
    - `standardDeviations`: square roots of `count` diagonal elements from `start`. A negative variance (rounding) gives 0.
      Null if any of them is not finite.
  - [x] Task 1.2. In the Javadoc of `BundleAdjusterResult`, say that the rotation increments are the rotation vector `d`, in
    radians, of `exp(d) R`, where `R` is the rotation of the camera: rotations around the x, y and z axes of the camera
    frame. Check it against `AdjustedView` before writing it.
  - [x] Task 1.3. Add `CovarianceAccuracyTest`: a correlated covariance, zero, rank 1 and rank 2 covariances (finite
    ellipsoid, semi-axes of 0), confidence 1 (infinite), invalid confidences and errors with a null covariance, null and
    NaN covariance, null position and position at infinity with an error of 0 and of 0.01, input matrix unchanged and not
    shared, negative variance.

### Group 2 — Parallelizable: yes

- [x] **Task 2. Accuracy of a reconstructed point** _(java)_ — tests in
  `ReconstructedPoint3DTest` (100% line and branch), full suite 4739 run, 0 failures, 4 skipped. No new Checkstyle (main and
  test), PMD, CPD or SpotBugs issues; `mvn site` succeeds.
  - [x] Task 2.1. In `ReconstructedPoint3D.java` add, after `setCovariance`, `getAccuracy(double confidence)` and
    `getAccuracy(double confidence, double relativeScaleError)`, which delegate to `CovarianceAccuracy`. A covariance that
    is not 3 x 3 throws `IllegalStateException`. The Javadoc says what the ellipsoid contains, that the error comes from
    `KnownBaselineSparseReconstructor.getRelativeScaleError()`, when the result is null, and what is thrown.
  - [x] Task 2.2. In `ReconstructedPoint3DTest` add:
    - `getAccuracy_whenDiagonalCovariance_returnsExpectedSemiAxes` (AC10; compare the sorted semi-axes of
      `toEllipsoid()`), `getAccuracy_whenNoCovariance_returnsNull`,
      `getAccuracy_whenInvalidConfidence_throwsIllegalArgumentException` (0, -0.1, 1.1, NaN);
    - `getAccuracy_whenRelativeScaleError_increasesVarianceAlongDirectionToOrigin` (AC6): the error 0.01 is taken from a
      `KnownBaselineSparseReconstructor` configured with a baseline of 2 and a standard deviation of 0.02; the increase of
      `u' C u` equals `(0.01 d)^2`, within a relative 1e-9, and variances perpendicular to `u` do not change. Choose
      values for which the subtraction of variances does not lose the precision that is checked;
    - invalid scale errors, no point with a scale error, a covariance of a wrong size, and the covariance of the bean
      unchanged after the call.
- [x] **Task 3. Accuracy and standard deviations of a camera** _(java)_ — implemented in `EstimatedCamera` and
  `KnownBaselineSparseReconstructor` (Javadoc), tests in `EstimatedCameraTest`. `EstimatedCamera` 95.2% line (the
  unreachable-in-tests centre computation catch), 100% branch; `KnownBaselineSparseReconstructor` 100%. No new Checkstyle
  (main and test), PMD, CPD or SpotBugs issues; `mvn site` succeeds.
  - [x] Task 3.1. In `EstimatedCamera.java` add, after `setCovariance`:
    ```java
    public Accuracy3D getCenterAccuracy(final double confidence)
    public Accuracy3D getCenterAccuracy(final double confidence, final double relativeScaleError)
    public double[] getRotationStandardDeviations()            // 3 values in radians, or null
    public double[] getIntrinsicParametersStandardDeviations() // fx, fy, px, py, skewness, or null
    ```
    The centre block is rows and columns 3 to 5. Without a covariance all of them return null. A size other than 6 x 6 or
    11 x 11 throws `IllegalStateException`. The centre is obtained without modifying the camera; null if it cannot be
    computed. The Javadoc links the axes described in `BundleAdjusterResult`, and says that 0 means a parameter that was
    fixed.
  - [x] Task 3.2. In `EstimatedCameraTest` add tests of AC10 (semi-axes from the centre block of a 6 x 6 and an 11 x 11
    covariance whose other blocks differ, null without covariance, invalid confidences), AC11
    (`getRotationStandardDeviations_whenCovariance_returnsSquareRoots`,
    `getIntrinsicParametersStandardDeviations_whenPoseCovariance_returnsNull`), the 11 x 11 intrinsic parameters with a
    fixed skewness, the zero pose block of the reference camera, the scale error with a decomposed and with a not
    decomposed camera (same result, camera matrix unchanged), no camera, and a wrong size.
  - [x] Task 3.3. In the Javadoc of `KnownBaselineSparseReconstructor.getRelativeScaleError()` link the methods that take
    the error.

### Group 3 — Parallelizable: no — Task 5 verifies the final state, documentation and release notes included

- [x] **Task 4. Update documentation and release notes** — `sfm/uncertainty.adoc` (new section, updated "Scale" and
  "Example"), new figure `images/sfm/error-ellipsoid-confidences.svg`, `whats-new.adoc`, `CHANGELOG.md`; the Antora command
  exits with 0.
  - [x] Task 4.1. Run `/iru-update-docs`. Target: Antora module ROOT (`docs/modules/ROOT/pages/`). In
    `sfm/uncertainty.adoc` add a section "Error ellipsoids and standard deviations":
    - equations (MathJax): the ellipsoid at confidence `c` has semi-axes `sqrt(F^-1(c; 3) lambda_i)`, with `F` the
      chi-square distribution of 3 degrees of freedom and `lambda_i` the eigenvalues of the covariance (factor 2.795 at
      0.95; and note that it is not the 1.96 of one coordinate); and the scale error `Sigma + e^2 X X'`, with `X` relative
      to the origin of the reconstruction;
    - figure: new SVG `docs/modules/ROOT/images/sfm/error-ellipsoid-confidences.svg` with the ellipsoid of one covariance
      at two confidences (0.5 and 0.95: factors 1.538 and 2.795, drawn to scale between them), in the style of
      `point-error-ellipsoid.svg`;
    - when the methods return null, zeros of the reference camera and fixed parameters, and the axes of the rotation;
    - one example with the new methods. Replace the manual square roots and the comment about adding the scale error in the
      existing example, and point the section "Scale" to the new one.
  - [x] Task 4.2. Add entries to `whats-new.adoc` and `CHANGELOG.md` (`Unreleased`, Added), citing #90.
  - [x] Task 4.3. In `docs/`, `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0.
- [x] **Task 5. Verify the whole build and update the baselines**
  - [x] Task 5.1. Run both CI commands of `CLAUDE.md`; both end in `BUILD SUCCESS`.
  - [x] Task 5.2. Run Checkstyle (main and test), PMD, CPD and SpotBugs: 0 findings.
  Both CI commands succeed; Checkstyle (main and test), PMD, CPD and SpotBugs have 0 findings. 4739 run, 0 failures,
  4 skipped; coverage line 96.028% (14359/14953), branch 92.020% (4889/5313), the lowest of 4 successful full runs. Two
  earlier runs had one failure each in randomised tests not touched here
  (`EightPointsFundamentalMatrixEstimatorTest`, `SparseReconstructorTest`).
  Task 5.3 is left unticked: `CLAUDE.md` was not edited, because a delegated run cannot authorize changing it. The
  proposed change is in a patch for the user to review and apply.
  - [x] Task 5.3. Update the test count and coverage baselines in `CLAUDE.md`. Coverage must not get worse beyond the
    variation between runs described there. Add `Accuracy3D` to the classes listed for `irurueta-geometry`.
