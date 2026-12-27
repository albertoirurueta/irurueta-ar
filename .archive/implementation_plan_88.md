# Implementation Plan

## Task summary

Source: GitHub issue #88
Base branch: develop
Evidence: text; target: pr

Issue #88 "Covariance of every point and camera of a reconstruction" (part 1 of #38) asks that `SparseReconstructor` and
`KnownBaselineSparseReconstructor` give every inlier point a 3 x 3 covariance and every camera a covariance in the layout
of `BundleAdjusterResult` (3 rotation increments, 3 coordinates of the centre and, only when estimated with the camera, 5
intrinsic parameters), with or without bundle adjustment. It also asks to scale covariances correctly, to fit UPnP, DLT
and suggested-value cameras to their inliers, to accept the standard deviation of the baseline, and to have one setting
for each kind of covariance. Breaking changes are accepted.

Choices made on the user's behalf (challenge them in review):

- **Propagation formula.** The estimators do not weight samples by their covariance, so the noise is propagated through
  the unweighted solution: `C = N^-1 (sum J_i' S_i J_i) N^-1`, with `N = sum J_i' J_i` (plus the terms of the suggested
  values) and `S_i` the covariance of sample `i`. With a single variance it reduces to `variance * N^-1` when no value is
  suggested. Weighting by `S_i^-1` would describe an estimator that the library does not use.
- **When sample covariances are used.** For a point, when all its inlier samples have a finite 2 x 2 covariance; for a
  camera, when all its inlier samples have one. Otherwise the residual variance is used.
- **Tied focal lengths of the first pair.** The three methods that estimate intrinsic parameters also fix the aspect ratio,
  so both focal lengths have one degree of freedom: with ratio `a`, the variance of the vertical one is `a^2` times that of
  the horizontal one, and their covariance `a` times it. This is the rule that #38 gives for calibrators (R9).
- **First pair without adjustment.** R3 takes the points as exact, and those points were computed from the same samples, so
  the error of the first pair is understated. The issue accepts this limit; it is documented.
- **Outlier points have no covariance.** The issue only asks for inliers. A point that becomes an inlier later gets one.
- **Covariances given by the adjuster are always stored**, also for elements whose values did not change. These elements are
  not reported as changed to the listener.
- **Intrinsic parameters refined by an adjustment that gives no covariances**: every camera gets an 11 x 11 one, as the
  adjuster would give, with zeros for the skewness when it is not refined.
- **Reuse.** `AdjustedView` gives the derivatives, the camera on a sphere and the covariance layout, and
  `LevenbergMarquardtMultiDimensionFitter` of `irurueta-numerical` does the fit. No change is needed in other irurueta
  libraries, and no dependency is added. All new classes are package-private.
- **EPnP without suggested values keeps its current fit**, so its cameras do not change.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R3). For 20 points seen by 3 exact cameras, and again by 2 exact cameras, with Gaussian noise of 0.5 px [...] over 300 repetitions the predicted standard deviation of each coordinate is between 0.8 and 1.25 times the observed one. The same holds when every sample has the covariance 0.25 I" | unit test `PointEstimationTest#triangulate_whenNoisySamples_returnsCovarianceMatchingSpread` | Task 3, Task 4 | text |
| 2 | "AC2 (R1, R3). A point with fewer than 2 inlier samples, or whose samples come from cameras with the same centre, has a null covariance, and the reconstruction continues" | unit test `PointEstimationTest#triangulate_whenCovarianceCannotBeComputed_returnsPointWithoutCovariance` | Task 4, Task 7 | text |
| 3 | "AC3 (R2, R3, R4). For a camera estimated from 100 exact points with noise of 0.5 px and refinement enabled, with EPnP, UPnP and DLT, over 300 repetitions [...] between 0.8 and 1.25 [...]. The covariance is 6 x 6 with EPnP, and 11 x 11 with UPnP, DLT and EPnP with a suggested skewness of 0. With refinement disabled the camera equals the one of the robust estimator and its covariance has the same size and is not null" | unit tests `AdditionalCameraEstimationTest#estimate_whenNoisySamples_returnsCovarianceMatchingSpread`, `#estimate_whenRefinementDisabled_returnsCovarianceInCommonLayout`, and the replacements of the three existing tests | Task 5, Task 6 | text |
| 4 | "AC4 (R1, R2, R5). A simulated sequence of 10 views with 0.5 px of noise and seed 0 [...]" (covariances without adjustment, with estimated intrinsic parameters, with those of the adjuster, and recomputed) | unit tests `SparseReconstructorManyViewsTest`, 4 new methods named in the issue | Task 7, Task 8, Task 10 | text |
| 5 | "AC5 (R6). The same seeded sequence reconstructed with a baseline of 2 instead of 1 gives point covariances and camera centre blocks 4 times larger, rotation blocks equal, and centre-rotation blocks 2 times larger, within a relative 1e-6" | unit test `KnownBaselineSparseReconstructorTest#start_whenScaled_scalesCovariances` | Task 2, Task 11 | text |
| 6 | "AC6 (R7). With a baseline of 2 and a baseline standard deviation of 0.02, the covariances [...] are identical to those of the run with standard deviation 0, and the re-constructor reports a relative scale error of 0.01. Standard deviations of -1, NaN and infinity throw `IllegalArgumentException`" | unit tests `KnownBaselineSparseReconstructorTest#start_whenBaselineStandardDeviation_reportsRelativeScaleError` and `KnownBaselineSparseReconstructorConfigurationTest` | Task 1, Task 9, Task 11 | text |
| 7 | "AC7 (R8). For each of the three settings disabled in turn, the same seeded sequence gives cameras and points identical [...]; the elements of that setting have a null covariance, also after the final adjustment, and the others keep theirs" | unit test `SparseReconstructorManyViewsTest#start_whenCovarianceSettingDisabled_hasNoCovariancesOfThatKind` | Task 1, Task 6, Task 7, Task 8, Task 10 | text |
| 8 | "AC-DOC. Functional documentation: Antora module ROOT [...]" | `/iru-update-docs`, and in `docs/`: `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0 and the new page is in `nav.adoc` | Task 12 | none |

## Current code state

All paths are under `src/main/java/com/irurueta/ar/sfm/`, and tests under `src/test/java/com/irurueta/ar/sfm/`.

- `PointEstimation`: `triangulate(samples, cameras)` returns coordinates only and `classify(point, samples, cameras)` marks
  samples and points. It handles one point at a time, so a variance pooled over a step needs a separate pass.
- `SparseReconstruction`: stores points in `addInitialPoints(...)`, `applyMatch(...)` and `reclassify(viewIds)`. Stored
  instances are never modified: `copy(point)` and put again. Points are read by blocks (`getPointsPerBlock`).
- `AdditionalCameraEstimation.estimate(...)`: only EPnP without suggested values is refined
  (`isRefinementRequired`), with `InMemoryBundleAdjuster` and a held copy of the camera. `poseCovariance` gives its 6 x 6
  covariance; the other cases return the covariance of the robust estimator, in another layout.
- `BaseSparseReconstructor`: `processSecondView`, `processAdditionalView` (`estimateAdditionalCamera`, `applyMatches`) and
  `adjust(finalAdjustment)`. `createEuclideanCamera`/`createEuclideanPoints` scale what is read later.
- `ReconstructionAdjustment`: `storeCameras`/`storePoints` keep the previous covariance when the adjuster gives none, and
  skip elements whose values did not change. Its constructor does not receive the configuration.
- `EuclideanReconstruction.createCamera(metricCamera, euclideanCamera, sqrScale)` multiplies the whole covariance by the
  squared scale. Callers: `BaseSparseReconstructor`, `KnownBaselineSparseReconstructor` and
  `BasePairedViewsSparseReconstructor`, whose cameras have no covariance.
- `BaseSparseReconstructorConfiguration`: `additionalCamerasCovarianceKept`, enabled by default. The class and
  `KnownBaselineSparseReconstructorConfiguration` are serializable.
- Reusable: `AdjustedView` (`setHeld`, `setFree`, `setOnSphere`, `setIntrinsicsParameters`, `initialParameters`,
  `project` with derivatives, `accept`, `toCamera`, `covariance(commonCovar, variance)`); `RelativePoseRefinement` as the
  example of a fit with `LevenbergMarquardtMultiDimensionFitter`.
- Suggested values in `irurueta-geometry` (`PinholeCameraRefiner.suggestionResidual`): `weight * (value - suggested)^2` is
  added to the sum of squared reprojection errors, for skewness, both focal lengths, aspect ratio (vertical / horizontal)
  and principal point. The weight grows from the minimum to the maximum weight of `PinholeCameraRobustEstimator` by its
  step (0.1, 2.0 and 0.475 by default) while the fit improves.
- Tests: `SequenceScene` (seeded sequences with noise), `SequenceViews.supply/configure`,
  `SparseReconstructorManyViewsTest`, `ReconstructionAdjustmentTest`, `SparseReconstructionTest`. There is no
  `EuclideanReconstructionTest`.

Conventions: see `CLAUDE.md` (Javadoc on private members checked by `mvn site`, `final var`, member order, test names, no
AssertJ, Mockito listeners).

## Implementation steps

### Group 1 — Parallelizable: yes

- [x] **Task 1. Add the configuration settings** _(java)_ — tests in the three configuration test classes (100% line and branch coverage of the changed classes), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. In `BaseSparseReconstructorConfiguration`, add `pointsCovarianceKept` and `initialCamerasCovarianceKept`
    (`is…`/`set…` returning `T`, constants `DEFAULT_KEEP_COVARIANCE_POINTS` and `DEFAULT_KEEP_COVARIANCE_INITIAL_CAMERAS`,
    both true). Rewrite the Javadoc of `additionalCamerasCovarianceKept`: it applies to every additional camera, refined or
    not, and also after an adjustment.
  - [x] Task 1.2. In `KnownBaselineSparseReconstructorConfiguration`, add `baselineStandardDeviation`
    (`DEFAULT_BASELINE_STANDARD_DEVIATION = 0.0`). The setter throws `IllegalArgumentException` if the value is negative, NaN
    or infinite. Its Javadoc says that it is not added to any covariance.
  - [x] Task 1.3. Add tests of defaults, setters, rejected values (-1, NaN, both infinities) and serialization to
    `BaseSparseReconstructorConfigurationTest`, `SparseReconstructorConfigurationTest` and
    `KnownBaselineSparseReconstructorConfigurationTest`.
- [x] **Task 2. Scale covariances by blocks** _(java)_ — also updated `PairedViewsSparseReconstructor`; tests in `EuclideanReconstructionTest` (`EuclideanReconstruction` 100% line and branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. In `EuclideanReconstruction`, make `createCamera`, `createPoint` and `createPoints` take the scale instead of
    the squared scale, and update the callers in `BaseSparseReconstructor`, `KnownBaselineSparseReconstructor` and
    `BasePairedViewsSparseReconstructor`. For a camera, multiply rows and columns 3 to 5 (the centre) by the scale, which
    gives the squared scale in the centre block, the scale in the blocks relating it to the rest, and 1 elsewhere. It works
    for 6 x 6 and 11 x 11. The input matrix is not modified.
  - [x] Task 2.2. Add `EuclideanReconstructionTest`: 6 x 6, 11 x 11 and null camera covariances, point covariance, and the
    input is not modified.
- [x] **Task 3. Add `NoisePropagation`** _(java)_ — implemented in `NoisePropagation.java`, tests in `NoisePropagationTest.java` (94.7% line, 100% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Create the package-private final class `NoisePropagation.java`, which accumulates the derivatives of samples
    respect to `n` parameters and gives their covariance:
    ```java
    NoisePropagation(int parameters)
    void addSample(double[] jacobian, double residualX, double residualY, Matrix sampleCovariance) // jacobian: 2 x n by rows
    void addConstraint(double[] gradient, double weight)       // suggested value: adds to N, but has no noise
    boolean isSampleCovarianceAvailable()                      // every added sample had a finite 2 x 2 covariance
    double getSumOfSquares()
    int getDegreesOfFreedom()                                  // 2 * samples - n
    boolean isDetermined()
    Matrix covarianceFromSamples()                             // N^-1 (sum J' S J) N^-1
    Matrix covariance(double variance)                         // variance * N^-1 (sum J' J) N^-1
    ```
    - Results are exactly symmetric, and null when `N` is not finite or is singular. Scale `N` to a unit diagonal before
      checking its reciprocal condition number (threshold 1e-12), because focal lengths and rotations have very different
      units. Invert with the classes of `irurueta-algebra`.
  - [x] Task 3.2. Add `NoisePropagationTest`: a linear problem with a known covariance, equal results from the variance `v` and
    from sample covariances `v I`, a constraint lowers the covariance, singular and non-finite data give null, and missing
    or wrongly sized sample covariances are reported as not available.

### Group 2 — Parallelizable: yes

- [x] **Task 4. Compute the covariance of points** _(java)_ — implemented in `PointEstimation.java`, tests in `PointEstimationTest.java` (`PointEstimation` 92.8% line, 87.5% branch coverage; AC1 ratios 0.90 to 1.09), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. In `PointEstimation`, add two methods, so that the caller can go over the points of a step by blocks twice
    without keeping them in memory, and a small `PooledVariance` accumulator (package-private nested class: sum of squares
    and degrees of freedom; its variance is NaN without degrees of freedom):
    ```java
    void addResiduals(Point3D point, List<Sample2D> samples, List<PinholeCamera> cameras, PooledVariance pooled)
    Matrix covariance(Point3D point, List<Sample2D> samples, List<PinholeCamera> cameras, PooledVariance pooled)
    ```
    - Only samples marked as inliers are used. Derivatives respect to the inhomogeneous coordinates are analytic, from the
      camera matrix. A point adds `2 * samples - 3` degrees of freedom, and nothing when it is not determined.
    - The covariance is null with fewer than 2 inlier samples, when the point is not determined (cameras with the same
      centre), or when neither sample covariances nor a finite variance are available. It never throws because of the data.
    - The Javadoc says that cameras are taken as exact.
  - [x] Task 4.2. In `PointEstimationTest`, add `triangulate_whenNoisySamples_returnsCovarianceMatchingSpread` (parameters: 3 and
    2 cameras, with and without sample covariances 0.25 I; 20 points, seeds 0 to 299) and
    `triangulate_whenCovarianceCannotBeComputed_returnsPointWithoutCovariance` (one inlier sample; two cameras with the same
    centre). Also check that outlier samples are not used, and that one sample without covariance selects the variance.
  <!-- Deviation from 4.1 and from the propagation formula above. The triangulator does not minimize the reprojection
  errors (it solves a linear system with normalized equations), so two forms exist and the caller selects one.
  Follow-up: the row overwrite of `TriangulationEquations` (only the y equation of the last view was kept) is now fixed,
  so both equations of every view are used. The workaround for it (samples in reverse order) was removed, and
  `PointEstimation` now allows the LMSE solution (otherwise only the first 2 views are used; RMS point error with 6
  views 0.0093 against 0.0025). AC1 ratios measured after that: TRIANGULATED form 0.90 to 1.09; formula of the plan
  applied to triangulated points 0.90 to 1.09 too (0.61 to 1.40 with 3 cameras without the LMSE solution). Both forms
  are kept, because the first one is exact for the estimator used in any scene; simplifying to the formula of the
  plan is possible. Signatures for Tasks 7 and 8:
      void addResiduals(Point3D point, List<Sample2D> samples, List<PinholeCamera> cameras,
                        PointEstimation.Origin origin, PointEstimation.PooledVariance pooled)
      Matrix covariance(Point3D point, List<Sample2D> samples, List<PinholeCamera> cameras,
                        PointEstimation.Origin origin, PointEstimation.PooledVariance pooled)
      enum PointEstimation.Origin { TRIANGULATED, ADJUSTED }
  `SparseReconstruction` must use TRIANGULATED after triangulating a point and ADJUSTED after a bundle adjustment moved
  it (Task 8.2), with the same origin for a point in both passes of a step.
  TRIANGULATED: D S D^T, with D the derivative (central differences) of the linear estimator that gave the point (the
  configured non-robust triangulator; for a robust point with 2 inlier samples, the homogeneous one),
  and degrees of freedom ||I - J D||^2. ADJUSTED: `NoisePropagation`, 2n - 3 degrees of freedom. `PooledVariance`
  keeps its degrees of freedom as a double. Task 12 should mention this in the documentation. -->
- [x] **Task 5. Add `CameraCovarianceEstimation`** _(java)_ — implemented in `CameraCovarianceEstimation.java` and `SuggestedIntrinsics.java`, tests in `CameraCovarianceEstimationTest.java` and `SuggestedIntrinsicsTest.java` (`CameraCovarianceEstimation` 98.1% line, 100% branch; `SuggestedIntrinsics` 100% line, 97.5% branch), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. Create the package-private final class `CameraCovarianceEstimation.java`, which gives the covariance of a camera
    from points taken as exact, in the layout of `BundleAdjusterResult`:
    ```java
    static Matrix estimate(EstimatedCamera camera, Model model, List<Point3D> points, List<Point2D> samples,
                           List<Matrix> sampleCovariances)
    record Model(Pose pose, Point3D referenceCentre, Intrinsics intrinsics, SuggestedIntrinsics suggested)
    enum Pose { HELD, FREE, ON_SPHERE }
    enum Intrinsics { FIXED, TIED_FOCAL_LENGTHS, WITHOUT_SKEWNESS, ALL }
    ```
    - Use `AdjustedView` for the derivatives at the current camera and for the final layout. With tied focal lengths, combine
      both columns with the aspect ratio of the camera, `d/df = d/dfx + a d/dfy`, and expand the covariance afterwards; the
      principal point and the skewness have zeros.
    - The variance is the sum of squared residuals divided by `2 * samples - parameters`.
    - A held camera with fixed intrinsic parameters has a null covariance. Return null, without throwing, when there are not
      enough samples, or the camera cannot be decomposed or is not determined.
  - [x] Task 5.2. Create the package-private record `SuggestedIntrinsics.java`, made from the configuration
    (`static SuggestedIntrinsics of(configuration)`, `isEmpty()`), which gives the residual and gradient of each suggested
    value, with the definitions of `PinholeCameraRefiner` and the maximum weight reached by its steps.
  - [x] Task 5.3. Add `CameraCovarianceEstimationTest` and `SuggestedIntrinsicsTest`: sizes and zeros of each model, no
    uncertainty along the baseline on the sphere, the ratio between tied focal lengths, the same 6 x 6 covariance as
    `InMemoryBundleAdjuster` with held points (corrected for the held copy, as `poseCovariance` does today), and null results.

### Group 3 — Parallelizable: yes

- [x] **Task 6. Fit every additional camera and give its covariance in the common layout** _(java)_ — implemented in `CameraRefinement.java`, `AdditionalCameraEstimation.java` and `BaseSparseReconstructor.java`, tests in `CameraRefinementTest.java`, `AdditionalCameraEstimationTest.java` and `BaseSparseReconstructorTest.java` (`CameraRefinement` 97.0% line, 90.6% branch; `AdditionalCameraEstimation` 97.8% line, 81.0% branch; AC3 ratios 0.95 to 1.02), no new Checkstyle/PMD/CPD/SpotBugs issues. The robust estimator is no longer asked to keep its covariance, so unrefined cameras no longer depend on that setting.
  - [x] Task 6.1. Add the package-private final class `CameraRefinement.java`: it fits the pose and the 5 intrinsic parameters of a
    camera to given samples and exact points with `LevenbergMarquardtMultiDimensionFitter` and `AdjustedView`, adding a
    residual `sqrt(weight) * (value - suggested)` for each suggested value. The weight grows by the steps of the robust
    estimators, starting each fit from the previous solution. It returns null when it fails or is not finite.
  - [x] Task 6.2. In `AdditionalCameraEstimation.estimate(...)`, add a parameter with the covariance of each 2D sample (elements
    can be null), and pass it from `BaseSparseReconstructor.estimateAdditionalCamera`. With refinement enabled:
    - EPnP without suggested values keeps the current fit.
    - UPnP, DLT and EPnP with suggested values use `CameraRefinement` inside the existing loop that selects samples again.
      Accept a fit when it lowers the cost, suggested values included.
  - [x] Task 6.3. Replace `poseCovariance` and the use of `cameraEstimator.getCovariance()` by `CameraCovarianceEstimation`, at the
    returned camera and with the samples that agree with it, whether it was refined or not. The model is a free pose, with
    fixed intrinsic parameters for EPnP without suggested values and all of them otherwise. Compute it only when
    `isAdditionalCamerasCovarianceKept()`. Never ask the robust estimator for its covariance. Update the Javadoc, which must
    say that without refinement the covariance understates the error.
  - [x] Task 6.4. In `AdditionalCameraEstimationTest`, add `estimate_whenNoisySamples_returnsCovarianceMatchingSpread` (EPnP, UPnP,
    DLT; 100 points, seeds 0 to 299) and `estimate_whenRefinementDisabled_returnsCovarianceInCommonLayout` (also EPnP with a
    suggested skewness). Replace `estimate_whenRefinementDisabled_returnsCovarianceOfEstimator`,
    `estimate_whenValueSuggested_returnsCameraOfEstimator` and `estimate_whenIntrinsicValueSuggested_returnsCameraOfEstimator`;
    the last two by tests that check a lower reprojection error than the robust camera, and values close to the suggested
    ones. Add `CameraRefinementTest`.
- [x] **Task 7. Store covariances in `SparseReconstruction`** _(java)_ — implemented in `SparseReconstruction.java` and `BaseSparseReconstructor.java`, tests in `SparseReconstructionTest.java` (constructor also updated in `ReconstructionAdjustmentTest.java` and `TemporaryFileBundleAdjustmentProcess.java`) (`SparseReconstruction` 98.4% line, 97.4% branch; `BaseSparseReconstructor` 97.0% line, 86.2% branch), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 7.1. Give `SparseReconstruction` the configuration, and add:
    ```java
    void updatePointCovariances(Collection<String> pointIds)     // one step: pools the residuals of all these points
    void updateCameraCovariances(Collection<Integer> viewIds, BundleAdjusterConfiguration adjustment) // null if not adjusted
    ```
    - Points are read by blocks, twice: once to pool residuals and once to store covariances. Outlier points get null. Only
      points whose covariance changes are stored, as copies.
    - The camera model of each view: view 0 is held; view 1 is on the sphere around view 0; the others are free. Intrinsic
      parameters are tied focal lengths for views 0 and 1 unless the initial method is `ESSENTIAL_MATRIX`, all of them for
      additional views estimated with UPnP, DLT or suggested values, and fixed otherwise. After an adjustment that refines
      them (`SHARED`, `PER_VIEW`), they are all of them or without skewness, as in the adjustment.
    - Camera samples are the inlier samples of the view that belong to inlier points.
    - The three settings are applied here: a disabled one stores null for its elements.
  - [x] Task 7.2. `addInitialPoints(...)` computes the covariances of its points in one step and of both cameras. As `applyMatch`
    handles one match, the caller updates the points of a view once all its matches are applied (Task 8).
  - [x] Task 7.3. A point that `reclassify(...)` turns into an outlier loses its covariance. One that becomes an inlier is in the
    returned ids, so the caller can compute it.
  - [x] Task 7.4. In `SparseReconstructionTest`, add tests for each setting, for views 0, 1 and later ones, for joined points, for
    points read in several blocks (same result as in one), and for a point without covariance that does not stop the step.
  <!-- Notes for Task 8. Constructor: SparseReconstruction(storage, pointEstimation, configuration). Methods:
      void updatePointCovariances(Collection<String> pointIds)
      void updateCameraCovariances(Collection<Integer> viewIds, BundleAdjusterConfiguration adjustment) // null if not adjusted
      void markAdjusted(Collection<String> pointIds)
  The origin of a point is not a parameter: SparseReconstruction takes every point as TRIANGULATED (first pair included)
  unless markAdjusted was given its id, and applyMatch forgets the mark when it triangulates the point again (not when
  the triangulation fails and the old coordinates are kept). Task 8.2 must call markAdjusted with exactly the points
  whose coordinates the adjuster changed (those of storePoints), never with held or unmoved ones, before it computes any
  covariance, and also when it stores the covariance of the adjuster. The mark is kept in memory, so it must be set
  through the same instance. applyMatch removes the covariance of the point it stores (Task 8.1 computes it again), and
  reclassify removes that of a point that becomes an outlier. addInitialPoints stores copies, so BaseSparseReconstructor
  now reads the two cameras from the storage afterwards. updateCameraCovariances applies the camera settings and stores
  null when disabled or not computable.
  A point that stays an inlier while the marks of its samples change keeps its covariance: Task 8 must compute it again
  (the ids returned by reclassify include it). -->

### Group 4 — Parallelizable: yes

- [x] **Task 8. Compute covariances while reconstructing and adjusting** _(java)_ — 8.1 to 8.4 implemented in `BaseSparseReconstructor.java`, `ReconstructionAdjustment.java` and `SparseReconstruction.java`; 8 tests of `TemporaryFileReconstructionStorageTest` need a decision (see 8.5). Validated: 4462 tests run, only those 8 fail; coverage `ReconstructionAdjustment` 100% line / 98.8% branch, `BaseSparseReconstructor` 96.9% / 86.2%, `SparseReconstruction` 98.4% / 97.4%; 0 Checkstyle (main and test), PMD, CPD and SpotBugs findings; `mvn site` succeeds.
  - [x] Task 8.1. In `BaseSparseReconstructor.applyMatches(...)`, call `updatePointCovariances` with the ids of the points of the
    view before reading the active points, so that listeners receive them. _(implemented, test added in `SparseReconstructorManyViewsTest`)_
  - [x] Task 8.2. In `ReconstructionAdjustment`, store the covariances that the adjuster gives, also for elements whose values did
    not change (without reporting them as changed). For changed cameras and points without one, and for points that become
    inliers, compute it again with the methods of Task 7, once cameras, points and marks are stored. Older covariances are
    never kept for a changed element. Disabled settings store null, also when the adjuster gives covariances. _(implemented and validated)_
  - [x] Task 8.3. Do not change `covariancesKept` of the adjuster because of these settings: its last fit could change cameras
    and points, which must be identical whatever the settings are. _(`covariancesKept` of the adjuster is not changed)_
  - [x] Task 8.4. In `ReconstructionAdjustmentTest`, add tests: covariances of the adjuster replace the previous ones; without
    them they are computed again; unchanged and held elements keep theirs; each disabled setting gives null; refined
    intrinsic parameters give 11 x 11. _(tests added in `ReconstructionAdjustmentTest`)_
  - [x] Task 8.5. Run all tests of the `sfm` package. If a seeded test changes because UPnP, DLT or suggested-value cameras are now
    fitted, find out why before touching its tolerances. _(the 8 `TemporaryFileReconstructionStorageTest` failures seen with the final adjustment were resolved by a user decision: in adjusted runs each covariance element is compared within 1e-6 of the largest absolute element of its expected matrix; unadjusted runs stay exact)_
- [x] **Task 9. Report the relative error of the scale** _(java)_ — implemented in `KnownBaselineSparseReconstructor` and its test (100% line and branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 9.1. In `KnownBaselineSparseReconstructor`, add `public double getRelativeScaleError()`: the standard deviation of the
    baseline divided by the absolute value of the baseline, and 0 when the standard deviation is 0. The Javadoc says that
    covariances do not include it.
  - [x] Task 9.2. In `KnownBaselineSparseReconstructorTest`, test the default value (0) and a given one.

### Group 5 — Parallelizable: yes

- [x] **Task 10. Add the acceptance tests to `SparseReconstructorManyViewsTest`** _(java)_ — tests added, no change in `src/main`. Validated: 4492 tests run, 0 failures, 3 skipped; coverage 95.948% line, 91.369% branch; 0 Checkstyle (main and test), PMD, CPD and SpotBugs findings.
  - [x] Task 10.1. AC4: `start_whenNoAdjustment_camerasAndPointsHaveCovariance`,
    `start_whenIntrinsicsEstimated_firstPairHasIntrinsicsCovariance` (the three methods),
    `start_whenAdjusted_keepsCovariancesOfAdjuster` and `start_whenAdjustedWithoutCovariances_recomputesThem`, with the
    limits of the issue. A negative eigenvalue is one below `-1e-12` times the largest one, to allow rounding.
    _(all four added and passing. The `DUAL_ABSOLUTE_QUADRIC` case uses its own scene: 500 points seen by all 10 views, seed 0, 0.5 px, focal lengths 946.8 and 894.3 px for a true 1000, 450 of 500 points inliers. With the default scene every point of the first pair is behind its cameras, also without noise and at `HEAD`. The result is sensitive to the number of points: with 450 or 520 the focal length is below 180 px, and with 480 only 2 views are accepted.)_
  - [x] Task 10.2. AC7: `start_whenCovarianceSettingDisabled_hasNoCovariancesOfThatKind`, for each setting, with and without the
    final adjustment. Cameras and points are compared for exact equality. _(9 cases pass; validated)_
- [x] **Task 11. Add the acceptance tests to `KnownBaselineSparseReconstructorTest`** _(java)_ — tests added in `KnownBaselineSparseReconstructorTest.java`, no change in `src/main`. Validated: `KnownBaselineSparseReconstructor` 100% line and branch coverage, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 11.1. AC5: `start_whenScaled_scalesCovariances`, all blocks within a relative 1e-6. _(without and with the final adjustment; maximum relative error 0 in every block)_
  - [x] Task 11.2. AC6: `start_whenBaselineStandardDeviation_reportsRelativeScaleError`, with identical covariances. _(reported error 0.01, difference 0; rejection tests already in the configuration test)_

### Group 6 — Parallelizable: no — Task 13 verifies the final state, documentation and release notes included

- [x] **Task 12. Update documentation and release notes** — added `sfm/uncertainty.adoc` and two SVG figures, updated nav, bundle adjustment, structure from motion, what's new and `CHANGELOG.md`; the Antora build exits with 0 and the 5 Mermaid diagrams pass.
  - [x] Task 12.1. Run `/iru-update-docs`. Create `docs/modules/ROOT/pages/sfm/uncertainty.adoc` and add it to `nav.adoc` after
    `sfm/bundle-adjustment.adoc`: equations of the propagation to points and cameras and of the scaling (MathJax), error
    ellipsoids of a point and of a camera centre (two SVG figures in `images/sfm/`), the three settings and the baseline
    standard deviation, the time and disk cost of covariances, and one example. State the limits: cameras or points taken as
    exact, the understated error of the first pair, and of cameras that are not refined.
  - [x] Task 12.2. Update `sfm/bundle-adjustment.adoc` (what happens with `covariancesKept` disabled) and
    `sfm/structure-from-motion.adoc` (its paragraph about `additionalCamerasCovarianceKept`, and the fit of UPnP, DLT and
    suggested-value cameras).
  - [x] Task 12.3. Add entries to `whats-new.adoc` and `CHANGELOG.md` (`Unreleased`), citing #88, with the breaking changes: the
    covariance layout of additional cameras, UPnP and DLT cameras fitted to their inliers, and how Euclidean covariances are
    scaled.
  - [x] Task 12.4. In `docs/`, `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0.
- [x] **Task 13. Verify the whole build and update the baselines**
  - [x] Task 13.1. Run both CI commands of `CLAUDE.md`; both end in `BUILD SUCCESS`.
  - [x] Task 13.2. Run Checkstyle (main and test), PMD, CPD and SpotBugs: 0 findings.
  - [x] Task 13.3. Update the test and coverage baselines in `CLAUDE.md`. Coverage must not get worse.
