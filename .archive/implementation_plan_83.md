# Implementation Plan

## Task summary

Source: GitHub issue #83
Base branch: develop
Evidence: text; target: pr

Issue #83 "The first pair of cameras is far less accurate than its fundamental matrix" reports that, with 0.5 px of
noise, the fundamental matrix of the first pair fits the samples to about 0.45 px, but the two cameras derived from it
reproject the points with an error of 8 to 17 px. This blocks marking the samples of the first pair by reprojection error
(R5 of #74) and makes outlier marks unreliable without the local adjustment.

Cause (R1), measured with a prototype on the sequences of the ticket, seeds 0 to 19:

- The essential matrix obtained from a fundamental matrix with 7 degrees of freedom has different singular values (ratio
  0.90 to 0.98). `EssentialMatrix.computePossibleRotationAndTranslations()` replaces them by equal ones, and nothing fits
  the pose to the samples afterwards. Neither the corrector nor the choice among the 4 decompositions is the cause: the
  error is the same with any corrector, and it is already present in the epipolar geometry of the decomposed pose.
- AC3 needs two more fixes. The cameras of later views are not refined at all, because the refiner of
  `irurueta-geometry` returns the initial camera when no value is suggested. The robust triangulators return the
  solution of a minimal subset (2 samples), which is not fitted to the inlier samples.

Prototype results (sequences of 20 that meet the criterion):

| Criterion | Today | With this plan |
|---|---|---|
| AC1, median error of the first pair below 1 px | 1 (PROSAC) | 20 |
| AC2, all 10 views accepted with the first pair marked by reprojection error | - | 20 |
| AC3, 200 points (40 in the first pair) | 0 | 11 |
| AC3, 1000 points (200 in the first pair) | 0 | 19 |

Decisions of the user:

- **AC3 is tested with 1000 points and at least 16 of 20 sequences**, the rule of the existing test. With 40 points in the
  first pair, even the best pose is 2 to 4 degrees off, which is a limit of the data. The limit is documented.
- **`FundamentalMatrixRefiner` is fixed here too.** Its refinement has no effect today, which explains the second note of
  the ticket.

Choices made on the user's behalf (challenge them in review):

- **Pose refinement is package-private in `com.irurueta.ar.sfm`** (`RelativePoseRefinement`), so there is no new public
  API. The public static methods of `EssentialMatrixInitialCamerasEstimator` keep their signatures and use it.
- **Later cameras are refined with the existing `InMemoryBundleAdjuster`**, holding all points, instead of a new solver.
  The prototype gave the same result as a dedicated solver. The adjuster given by the caller is not used for this.
- **R4**: nothing is changed in `irurueta-geometry` or `irurueta-numerical`. The camera refiner of geometry does nothing
  without suggested values by design.
- **`RightEpipoleRefiner` is not changed.** It also fits to its own starting residuals, but it was not part of the
  decision. It is reported in the pull request.
- **DIAC initial method**: its first pair stays at 1.5 to 7 px with a focal length of 1000 px, because its estimated
  intrinsic parameters are wrong. Both DAQ methods are already accurate (0.1 to 1.1 px). This answers the first note of
  the ticket. It is documented, not fixed.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R2). On the sequences above, seeds 0 to 19, the median reprojection error of the points of the first pair is below 1 px for at least 18 seeds" | unit test `SparseReconstructorManyViewsTest#start_whenNoise_estimatesAccurateFirstPair` | Task 1, Task 5, Task 7.1 | text |
| 2 | "AC2 (R3). With 10 views, 0.5 px of noise, a threshold of 3 px and no adjustment, all 10 views are accepted and the samples of the first pair are marked by reprojection error" | unit tests `SparseReconstructorManyViewsTest#start_whenNoAdjustment_marksFirstPair` and `SparseReconstructionTest#addInitialPoints_whenDisplacedSample_marksItAsOutlier` | Task 6, Task 7.2 | text |
| 3 | "AC3 (R3). The outlier criterion of AC5 of #74 holds without the local adjustment" | unit test `SparseReconstructorManyViewsTest#start_whenOutliersAndNoAdjustment_marksThem` (1000 points, at least 16 of 20 seeds) | Task 3, Task 4, Task 7.3 | text |
| 4 | derived: refining a fundamental matrix lowers its epipolar error on noisy samples and keeps rank 2 | unit test `FundamentalMatrixRefinerTest#refine_whenNoise_reducesError` | Task 2 | text |
| 5 | derived: the documentation no longer describes the first pair as an exception, and states the limits found | `/iru-update-docs`, Antora build | Task 8 | none |

## Current code state

All paths are under `src/main/java/com/irurueta/ar/`.

- `sfm/EssentialMatrixInitialCamerasEstimator.java`: the static `generateInitialMetricCamerasFromEssentialMatrix(...)` (last
  overload) builds an `EssentialMatrix`, decomposes it, corrects the points with the *original* fundamental matrix, and
  keeps the decomposition with most points in front of both cameras. `DualImageOfAbsoluteConicInitialCamerasEstimator`
  calls it too, as do the two-view and paired-view reconstructors through `InitialCamerasEstimation.estimateEssential`.
- `sfm/SparseReconstruction.java`, `addInitialPoints(...)`: stores the first pair and keeps the validity marks of the
  estimator. `PointEstimation.classify(point, samples, cameras)` marks any other point.
- `sfm/PointEstimation.java`, `triangulate(...)`: returns the result of the robust triangulator as it is.
- `sfm/AdditionalCameraEstimation.java`, `estimate(...)`: returns the camera of the robust estimator (EPnP, UPnP or DLT).
- `epipolar/refiners/FundamentalMatrixRefiner.java`, `refine(FundamentalMatrix)`: two defects. The target of the fit is
  `y = residuals` instead of 0, and the 9 elements of the matrix are free, so nearly every trial matrix has rank 3, is
  rejected by `FundamentalMatrix.setInternalMatrix`, and evaluates to a constant.
- Reusable: `sfm/RotationIncrement.leftJacobian(double[], Matrix)`, `sfm/InMemoryBundleAdjuster` with
  `BundleAdjusterConfiguration.setHeldPoints/setHeldViewIds`, and `LevenbergMarquardtMultiDimensionFitter` of
  `irurueta-numerical`. The adjuster requires at least 2 views (`BundleAdjustmentProblem.MIN_VIEWS`).
- Tests: `SequenceScene` (seeded sequences, `points(int)` sets the number of points), `SequenceViews`,
  `SparseReconstructorManyViewsTest` (`marksOutliers(seed)`), `SparseReconstructionTest`, `PointEstimationTest`,
  `AdditionalCameraEstimationTest`, `FundamentalMatrixRefinerTest`.

Conventions: see `CLAUDE.md` (Javadoc on private members, `final var`, member order, test names, no AssertJ).

## Implementation steps

### Group 1 — Parallelizable: yes

- [x] **Task 1. Add `RelativePoseRefinement`** _(java)_ — tests in `RelativePoseRefinementTest` (line 95% 132/139, branch 88% 63/72; nested evaluator 97%/100%); no new Checkstyle/PMD/CPD/SpotBugs findings.
  - [x] Task 1.1. Create the package-private final class `sfm/RelativePoseRefinement.java`. It refines the rotation and the
    direction of the translation between two calibrated views, minimizing the signed Sampson distance in pixels:
    ```java
    static Result refine(FundamentalMatrix fundamentalMatrix, PinholeCameraIntrinsicParameters leftIntrinsic,
                         PinholeCameraIntrinsicParameters rightIntrinsic, Rotation3D rotation, Point2D translation,
                         List<Point2D> leftPoints, List<Point2D> rightPoints)
    record Result(Rotation3D rotation, Point2D translation, FundamentalMatrix fundamentalMatrix) { }
    ```
    - 5 parameters: rotation vector `w` with `R = exp(w) R0`, and 2 coordinates in the plane tangent to the unit
      translation. The Sampson distance does not depend on the length of the translation, so it is not normalized while
      fitting. Analytic derivatives, using `RotationIncrement.leftJacobian`.
    - Fit with `LevenbergMarquardtMultiDimensionFitter`, target 0, tolerance 1e-10 (the default stops too early in the flat
      valley of this problem). When the maximum number of iterations is exceeded, use the parameters reached.
  - [x] Task 1.2. Robustness to outliers, without a new parameter: use the samples whose distance is at most
    `3 * 1.4826 * median` (with a small floor for exact data), first with the given fundamental matrix, then select again
    with the refined pose and repeat until the selection does not change (10 rounds at most).
  - [x] Task 1.3. Several starts: besides the given pose, start from 16 translation directions spread evenly on a half
    sphere (Fibonacci spiral) with the refined rotation. Keep the solution with the lowest truncated cost (squared
    distance, at most 9 px² for each sample). To bound the time with many points, extra starts use at most 200 evenly
    spaced samples, and the best one is then refined with all of them.
  - [x] Task 1.4. Return the given pose when the refined one does not lower the truncated cost, when there are fewer than 5
    usable samples, or when the fit fails or is not finite. Never throw because of the data.
  - [x] Task 1.5. Add `RelativePoseRefinementTest`: exact samples keep the pose; noisy samples (0.5 px, `SequenceScene`)
    lower the distance below that of the initial pose; displaced samples do not change the result noticeably; a start with
    a wrong translation direction reaches the right one; derivatives match numeric ones; few or degenerate samples return
    the given pose.
- [x] **Task 2. Make `FundamentalMatrixRefiner` refine** _(java)_ — tests in `FundamentalMatrixRefinerTest` (line 94%, branch 93%, nested classes 94-100%); robust estimator tests pass; no new findings.
  - [x] Task 2.1. In `refine(FundamentalMatrix)`, fit 7 parameters that keep rank 2 by construction:
    `F = U0 exp(a) diag(cos t, sin t, 0) (V0 exp(b))^T`, from the singular value decomposition of the initial matrix, with
    all targets 0. Use the signed mean epipolar distance
    `e / 2 * (1 / |l_left| + 1 / |l_right|)`, whose absolute value is the current residual and which has no kink at 0.
  - [x] Task 2.2. Keep the contract: listener calls, locking, `RefinerException`, the returned `errorDecreased`, and a 9x9
    covariance in the element order used today, propagated as `J C J^T` from the covariance of the 7 parameters. Do not
    change `RefinementSupport.fillInliers`, which `RightEpipoleRefiner` uses.
  - [x] Task 2.3. In `FundamentalMatrixRefinerTest`, add `refine_whenNoise_reducesError` (fixed seeds, error lower than that of
    the initial matrix, rank 2) and `refine_whenCovarianceKept_returnsNineByNineCovariance`.
  - [x] Task 2.4. Run the tests of the robust fundamental matrix estimators, which use the refiner.
- [x] **Task 3. Fit triangulated points to their inlier samples** _(java)_ — tests in `PointEstimationTest` (line 94%, branch 85%); no new findings. `start_whenAdjusted_reducesDrift` failed with this task alone and passes with Tasks 1-4 together.
  - [x] Task 3.1. In `PointEstimation.triangulate(...)`, after the robust method, triangulate again with the non-robust
    triangulator and the samples within `getPointTriangulatorThreshold()`. Repeat up to 3 times while the number of inliers
    does not decrease. Keep the robust result with fewer than 3 inliers, or when the new point is not finite or cannot be
    triangulated.
  - [x] Task 3.2. In `PointEstimationTest`, add tests: noisy samples give a lower error than the robust point alone, a displaced
    sample is not used, and with 2 samples the robust result is kept.
- [x] **Task 4. Refine the pose of the cameras of later views** _(java)_ — tests in `AdditionalCameraEstimationTest` (line 99%, branch 86%); no new findings.
  - [x] Task 4.1. In `AdditionalCameraEstimation.estimate(...)`, refine the camera only when EPnP is used with intrinsic
    parameters, `areAdditionalCamerasRefined()` is true and no value is suggested. Use `InMemoryBundleAdjuster` with fixed
    intrinsic parameters and every point held. As the adjuster needs 2 views, add a held copy of the camera with the same
    samples: it is constant, so it does not affect the result. Explain this in a comment.
  - [x] Task 4.2. Use the samples whose reprojection error is at most
    `max(getAdditionalCamerasThreshold(), 2.5 * median)`. Select again and repeat until the selection does not change (5
    rounds at most, at least 6 samples). Keep the camera of the estimator when the adjustment fails or does not improve.
  - [x] Task 4.3. Keep the covariance of the estimator, as `ReconstructionAdjustment` does when the adjuster gives none.
  - [x] Task 4.4. In `AdditionalCameraEstimationTest`, add tests: noisy samples give a lower reprojection error than with
    `setAdditionalCamerasRefined(false)`, intrinsic parameters do not change, displaced samples are ignored, and nothing
    changes when refinement is disabled.

### Group 2 — Parallelizable: yes

- [x] **Task 5. Use the refined pose for the initial cameras** _(java)_ — tests in `EssentialMatrixInitialCamerasEstimatorTest` (line 94%, branch 94%), `RelativePoseRefinementTest` (line 96%, branch 93%) and `AdditionalCameraEstimationTest` (line 97%, branch 86%); no Checkstyle/PMD/CPD/SpotBugs findings; site build passes. Deviations: `RelativePoseRefinement` keeps the given pose unless the refined one is better by more than rounding error (coplanar points fit two poses); `AdditionalCameraEstimation` starts the refinement from the DLT pose when the EPnP camera has most points behind it (seed 4 of `start_whenAdjusted_reducesDrift` stopped at 8 of 20 views because of it). Full suite: 4296 run, 0 failures, 3 skipped.
  - [x] Task 5.1. In the last overload of `generateInitialMetricCamerasFromEssentialMatrix(...)`, call
    `RelativePoseRefinement.refine(...)` after decomposing the essential matrix. Build an `EssentialMatrix` from the result,
    decompose it again to get the 4 candidates, and create the corrector with the fundamental matrix of the refined pose, so
    that corrected points agree with the cameras. The `FundamentalMatrix` given by the caller is not modified. Update the
    Javadoc of the class and of the 4 overloads.
  - [x] Task 5.2. In `EssentialMatrixInitialCamerasEstimatorTest`, add a test with 0.5 px of noise for each corrector type and
    for none: the median reprojection error is below 1 px.
  - [x] Task 5.3. Run the tests of the initial cameras estimators and of the two-view, paired-view and planar
    reconstructors. If a randomised test changes its behaviour, find out why before touching its tolerances.

### Group 3 — Parallelizable: no — Task 7 tests the marks added by Task 6

- [x] **Task 6. Mark the samples of the first pair by reprojection error** _(java)_
  - [x] Task 6.1. In `SparseReconstruction.addInitialPoints(...)`, call `pointEstimation.classify(...)` with the two cameras
    before storing each point, for every initial method. A point that the estimator gave as not valid stays an outlier.
    Replace the paragraph of the Javadoc that explains why marks were kept.
  - [x] Task 6.2. In `SparseReconstructionTest`, replace `addInitialPoints_whenDisplacedSample_keepsEstimatorMarks` by
    `addInitialPoints_whenDisplacedSample_marksItAsOutlier`, and check that points not valid for the estimator stay outliers.
  - [x] Task 6.3. Run `BaseSparseReconstructorTest`, `SparseReconstructorTest`, `KnownBaselineSparseReconstructorTest` and
    `SeededReconstructionTest`.
- [x] **Task 7. Add the acceptance tests to `SparseReconstructorManyViewsTest`** _(java)_
  - [x] Task 7.1. AC1: `start_whenNoise_estimatesAccurateFirstPair`, seeds 0 to 19, 10 views, 200 points, RANSAC for the
    fundamental matrix as in the ticket. At least 18 seeds have a median reprojection error of the first pair below 1 px,
    measured when `onMetricCameraEstimated` is called for view 1.
  - [x] Task 7.2. AC2: `start_whenNoAdjustment_marksFirstPair`, no adjustment and threshold 3 px. All 10 views are accepted,
    and right after the second view, the mark of each sample agrees with its reprojection error. Include displaced samples,
    so that both marks happen.
  - [x] Task 7.3. AC3: `start_whenOutliersAndNoAdjustment_marksThem`, seeds 0 to 19, 1000 points, the other settings of
    `start_whenOutliers_marksThem` and no adjustment. At least 16 sequences meet the criterion. Parametrise
    `marksOutliers(...)` instead of copying it. State in the Javadoc why 1000 points are used.
  - [x] Task 7.4. Update the Javadoc of `start_whenOutliers_marksThem`, which says that the local adjustment is needed because
    of the initial pair. Keep its assertions.

### Group 4 — Parallelizable: yes

- [x] **Task 8. Update documentation and release notes** — `/iru-update-docs` run; 4 pages and the drift figure updated, CHANGELOG and What's New cite #83; Antora build exits 0 and the 5 Mermaid diagrams pass.
  - [x] Task 8.1. Run `/iru-update-docs`. In `docs/modules/ROOT/pages/sfm/structure-from-motion.adoc`, section "Outlier marks",
    remove the exception of the first pair and replace the `IMPORTANT` note with figures measured with the final code: marks
    without adjustment for 200 and 1000 points, and the advice to enable the local adjustment with few points. Explain the
    refinement of the first pair, of later cameras and of points, and the limit of the DIAC method.
  - [x] Task 8.2. In `epipolar/essential-matrix.adoc`, explain why an essential matrix obtained from a noisy fundamental matrix
    needs the pose to be refined, with the equation of the Sampson distance. In `epipolar/fundamental-matrix.adoc`, describe
    the rank 2 refinement if the page covers it.
  - [x] Task 8.3. Add entries to `CHANGELOG.md` (`Unreleased`, `Fixed`) and `docs/modules/ROOT/pages/whats-new.adoc`, citing #83.
  - [x] Task 8.4. Build the site: in `docs/`, `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0.
- [x] **Task 9. Verify the whole build and update the baselines** — both CI commands: BUILD SUCCESS; 4300 tests, 0 failures, 3 skipped; coverage line 95.829%, branch 90.897% (lowest of three runs); Checkstyle main and test, PMD, CPD, SpotBugs: 0 findings.
  - [x] Task 9.1. Run both CI commands of `CLAUDE.md`; both end in `BUILD SUCCESS`. The site build also checks the Javadoc of
    private members.
  - [x] Task 9.2. Run Checkstyle (main and test), PMD, CPD and SpotBugs: 0 findings.
  - [x] Task 9.3. Update the test and coverage baselines in `CLAUDE.md`. Coverage must not get worse.
