# Implementation Plan

## Task summary

Source: GitHub issue #91
Base branch: develop
Evidence: text; target: pr

Issue #91 "Distances between reconstructed points with their standard deviation" (part 4 of #38) asks for the distance
between two reconstructed points and the length of a path through several of them, with their standard deviation (R13), the
setting that says how the correlation between points is treated (R16), and the joint covariance of a set of points, given
by the bundle adjusters (R14) and by `SparseReconstructor` and `KnownBaselineSparseReconstructor` (R15).

Choices made on the user's behalf (challenge them in review):

- **Reuse.** `com.irurueta.geometry.DistanceUncertainty3D` (irurueta-geometry#170) does all the distance maths. The
  published snapshot (1.7.0-20261228.160834-85) has the same sources as the local one, so CI compiles. No dependency is
  added and `irurueta-numerical` does not change.
- **Request to the adjusters: a configuration option**, `BundleAdjusterConfiguration.setJointCovariancePointIds(List)`,
  empty by default, next to `heldPoints` and `covariancesKept`. It works for any adjuster, because `doAdjust` reads the
  configuration. The result is `BundleAdjusterResult.getJointCovariance()`, or null.
- **It does not turn on the other covariances.** With `covariancesKept` disabled, `isCovarianceAvailable()` stays false
  and cameras and points have none.
- **Adjustments run by a re-constructor clear the option.** They copy the configuration of the adjuster, whose ids could be
  unknown and make every adjustment fail.
- **Repeated ids are allowed**, in a request to an adjuster and to a re-constructor: two ids can resolve to the same joined
  point, and a closed path visits a point twice. Their blocks are equal. An id that several input points have is ambiguous
  and throws `IllegalArgumentException`.
- **Method of the re-constructors:** `getPointsJointCovariance(List<String> ids)`, in `BaseSparseReconstructor`, in the units
  of `getEuclideanPoints` (squared current scale). There is no second method for metric points: dividing by the squared
  `getCurrentScale()` gives it, which the Javadoc says.
- **Evaluation without moving anything (R15).** A normal fit moves the solution, and `SHARED` intrinsics replace those of
  every view by their average. Instead, the function is linearized at the stored state: residuals of 0, so the step is 0,
  and the derivatives of each view at its own stored values. The residual variance comes from the real residuals at the
  stored state.
- **What takes part (R15):** all views, inlier points and inlier samples, holding what the final adjustment holds (nothing
  given by the caller). `outliersIgnored` is not applied, since stored marks already say which samples are outliers.
- **Errors (R15):** null list or id: `NullPointerException`, as `getMetricPoints`. Empty list or unknown id:
  `IllegalArgumentException`. Running: `LockedException`. A known point that is an outlier or is not determined, or data that
  is not enough for the intrinsics mode: `NotAvailableException`. A failure of the storage is thrown as it is.
- **Exception classes:** `com.irurueta.geometry.NotAvailableException` and
  `com.irurueta.geometry.estimators.LockedException`, the ones that this package already uses.
- **Estimator:** the joint covariance is a plain `Matrix` argument, as the sizes in AC13 and AC14 suggest. Null means that
  there is none. Its size is checked in every mode, also in independent mode, where it is not used. In correlated mode points
  do not need their own covariance.
- **Same point twice in a path, in independent mode:** it is the same error, not two independent ones. Points with the same
  instance or the same non-null id share their covariance blocks.
- **Coincident consecutive points** throw `CoincidentPointsException`, the documented behaviour of irurueta-geometry#170.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC12 (R13, R14, R16). For a simulated scene of 5 views and 30 points with 0.5 px of noise, adjusted with covariances kept, over 300 repetitions the standard deviation predicted in correlated mode for the distance between 2 points, and for the path through 5 points, is between 0.8 and 1.25 times the observed one. Automatic mode gives the same value as correlated mode when a joint covariance of those points is given, and the same value as independent mode otherwise, and the result names the mode used. `TemporaryFileBundleAdjuster` gives the same joint covariance as `InMemoryBundleAdjuster` within a relative 1e-6" | unit tests `ReconstructionDistanceEstimatorTest`, `InMemoryBundleAdjusterTest#adjust_whenJointCovarianceRequested_returnsIt`, `TemporaryFileBundleAdjusterTest#adjust_whenJointCovarianceRequested_returnsSameAsInMemory` | Task 1, Task 2, Task 3, Task 4, Task 6 | text |
| 2 | "AC13 (R15). For a simulated sequence of 10 views with 0.5 px of noise and seed 0, reconstructed without any adjustment by `KnownBaselineSparseReconstructor` with a baseline of 2, the joint covariance of 3 point ids is 9 x 9, symmetric, and 4 times the one requested from the same reconstruction with a baseline of 1, within a relative 1e-6; cameras and points are the same before and after the request. Requested while the reconstruction runs it throws `LockedException`; with an unknown id it throws `IllegalArgumentException`; when it cannot be computed it throws `NotAvailableException`" | unit tests `KnownBaselineSparseReconstructorTest#getPointsJointCovariance_*` | Task 5 | text |
| 3 | "AC14 (R13, R14, R16). These requests fail: correlated mode without a joint covariance of all the points, and a point without covariance, throw `NotAvailableException`; fewer than 2 points, a joint covariance whose size is not 3N x 3N, and a joint covariance requested from an adjuster for an id that is not in its input or is held, throw `IllegalArgumentException`. An adjustment that does not converge, or in which a requested point ends up undetermined, returns its result with a null joint covariance and keeps the solution" | unit tests `ReconstructionDistanceEstimatorTest` and `InMemoryBundleAdjusterTest` | Task 3, Task 4 | text |
| 4 | "AC6 (R13). With a relative scale error of 0.01, as `KnownBaselineSparseReconstructor` reports for a baseline of 2 with a standard deviation of 0.02, the variance of a distance of length L is increased by (0.01 L)^2 in independent and in correlated mode, within a relative 1e-9" | unit test `ReconstructionDistanceEstimatorTest` | Task 3 | text |
| 5 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `sfm/uncertainty.adoc` (update), `sfm/bundle-adjustment.adoc` (update), `whats-new.adoc` (update); content: equations (variance of a distance; joint covariance of points; effect of the relative scale error), figures (independent against correlated distance error), configuration (the three correlation modes), api (one example); formats: MathJax for equations, SVG for figures. Verification: cli — in `docs/`, `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0" | `/iru-update-docs`, then the Antora command exits with 0 | Task 7 | none |

## Current code state

Main sources are under `src/main/java/com/irurueta/ar/sfm/`, tests under `src/test/java/com/irurueta/ar/sfm/`.

- `BundleAdjuster.adjust(input)` calls `doAdjust`. `InMemoryBundleAdjuster` and `TemporaryFileBundleAdjuster` create a
  `BundleAdjustmentProblem` (the second one by blocks) and run a `BundleAdjustment`.
- `BundleAdjustment.computeCovariances()` fits again from the solution with `setCovarianceEnabled(true)`, `setNdone(1)` and
  `setCovarianceAdjusted(false)`, multiplies by `fitter.getReducedChisq()`, and **discards `blockCommonCovar`**, the covariance
  of each block with the common parameters. It only runs when converged and `isCovariancesKept()`.
- `BlockLevenbergMarquardtGroupFitter`: `getCommonCovar()` has zero rows and columns for held parameters. The listener gets, for
  each block, `blockCovar` (3 x 3) and `blockCommonCovar` (3 x number of common parameters), new matrices on each call.
  Neither includes the residual variance. When a selection has no common parameters there is one dummy held parameter.
- `BundleAdjustmentProblem`: identifies points by position. Reads ids only through the source points (`readPoint`), and by
  blocks only one group is kept, so ids must be resolved while the groups are first read. `isPointHeld(point)`.
- `ReprojectionEvaluator`: function and samples of a fit. Its constructor calls `problem.setSharedIntrinsics(...)`, which
  **changes the views** in `SHARED` mode. `evaluate` uses the common parameters of the fitter. `getBlockPoint(block)`.
- `ParticipationSelector.select(excluded)`: chooses what takes part and the references (first view held, next view with
  another centre at a fixed distance). `isPointUsed(point)`.
- `BundleAdjusterResult`: public constructor of 10 arguments for custom adjusters, and a package-private one with `Summary`.
- `BundleAdjusterConfiguration`: chained setters, `copy()` copies every option.
- `ReconstructionAdjustment.adjust(...)` already replaces `heldPoints` in the copied configuration.
- `StorageBundleAdjusterInput(storage, viewIds, pointIds, cancellation)`: `read` throws once `cancellation` returns true, and a
  cancelled re-constructor stays cancelled.
- `BaseSparseReconstructor`: `running` (volatile) and `processing`; `reconstruction.resolvePointId(id)`;
  `reconstruction.getStorage()` (`GuardedReconstructionStorage`); `currentScale`; `createAdjuster(storage)` decides whether the
  storage is limited.
- `CovarianceAccuracy.checkRelativeScaleError(double)` throws `IllegalArgumentException` for a negative or not finite error.
- `DistanceUncertainty3D`: `alongPath(points, covariances)` and `alongPath(points, jointCovariance)`; `getDistance()`,
  `getVariance()`. `IllegalArgumentException` for invalid input, `CoincidentPointsException` (checked).
- Tests: `BaseBundleAdjusterTest` (`adjust_whenRepeatedNoise_covarianceMatchesDispersion` repeats the noise 300 times over 5
  views and 30 points), `BundleAdjustmentScene`, `GroupedBundleAdjusterInputs`, `SequenceScene`, `SequenceViews`, and
  `KnownBaselineSparseReconstructorTest.reconstruct(scene, baseline, standardDeviation, finalAdjustment)`, whose results
  for the same scene only differ in the scale.
- Docs: `sfm/uncertainty.adoc` ("Error ellipsoids and standard deviations", "Limits", "Configuration", "Example"),
  `sfm/bundle-adjustment.adoc` ("Covariance", "In a reconstruction", "Configuration", "Key classes"), `whats-new.adoc`,
  `CHANGELOG.md`, hand-written SVG in `docs/modules/ROOT/images/sfm/` (700 px wide, white background).

Conventions: see `CLAUDE.md` (Javadoc on private members checked by `mvn site`, same-named exceptions in `@throws`, `final
var`, member order, test names, named constants in tests, no AssertJ).

## Implementation steps

### Group 1 — Parallelizable: yes

- [x] **Task 1. Compute the joint covariance of blocks** _(java)_ — tests in `PointsJointCovarianceTest` (96.7% line, 97.4% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create the package-private final class `PointsJointCovariance.java`, with static methods only:
    ```java
    // covariances: 3 x 3 of each requested point; commonCovariances: 3 x C of each one with the common parameters
    static Matrix compute(List<Matrix> covariances, List<Matrix> commonCovariances, Matrix commonCovariance, double variance)
    ```
    - Diagonal blocks are the covariance of each point. The block of points `i` and `j` is `C_ic C_cc^-1 C_jc'`. If both are the
      same point (the same matrix instances), the block is the covariance of the point.
    - The inverse is taken over the free common parameters only, those whose diagonal element is not 0. Without any, blocks of
      different points are 0.
    - Parameters have very different units (radians, pixels), so scale `C_cc` to a unit diagonal before solving with
      `CholeskyDecomposer`, which is reused from `irurueta-algebra`. Do not compute an explicit inverse.
    - Multiply by `variance`. The result is exactly symmetric: compute the upper blocks and mirror them.
    - Return null when the matrix is not positive definite or any element of the result is not finite.
  - [x] Task 1.2. Add `PointsJointCovarianceTest`: compare with the inverse of a small dense normal matrix having common
    parameters and 3 blocks (with and without a held common parameter, and with scales as different as 1e-3 and 1e3); no free
    parameters; repeated point; one point; variance factor; exact symmetry; singular and not finite input give null; input
    matrices unchanged.
- [x] **Task 2. Request option in the configuration of the adjusters** _(java)_ — tests in `BundleAdjusterConfigurationTest` (100% line and branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. In `BundleAdjusterConfiguration.java` add the field `jointCovariancePointIds` (`List<String>`, `List.of()` by
    default), `getJointCovariancePointIds()` and `setJointCovariancePointIds(List<String>)`: copies the list, returns this,
    throws `IllegalArgumentException` if it or an id is null, allows repeated ids, and an empty list requests nothing. Copy it
    in `copy()`. The Javadoc says that `covariancesKept` is not needed, and that re-constructors ignore the option and have
    `getPointsJointCovariance` (plain text until Task 5 adds it).
  - [x] Task 2.2. In `BundleAdjusterConfigurationTest` add: default, set and get (order and repetitions kept), copied list,
    unmodifiable list, null list and null id, `copy()`, serialization.
- [x] **Task 3. Distances and path lengths with their standard deviation** _(java)_ — tests in `ReconstructionDistance*Test` (estimator 97.1% line, 97.7% branch; other classes 100%), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Create the public enum `ReconstructionDistanceCorrelationMode.java`: `INDEPENDENT`, `CORRELATED`, `AUTOMATIC`.
  - [x] Task 3.2. Create the public immutable final class `ReconstructionDistance.java`: `getDistance()`, `getVariance()`,
    `getStandardDeviation()` and `getCorrelationMode()`, which is `INDEPENDENT` or `CORRELATED`, never `AUTOMATIC`.
    Package-private constructor.
  - [x] Task 3.3. Create the public class `ReconstructionDistanceEstimator.java`:
    ```java
    public ReconstructionDistanceEstimator()                        // AUTOMATIC, relative scale error 0
    public ReconstructionDistanceEstimator setCorrelationMode(ReconstructionDistanceCorrelationMode mode)
    public ReconstructionDistanceEstimator setRelativeScaleError(double relativeScaleError)
    public ReconstructionDistance estimateDistance(ReconstructedPoint3D point1, ReconstructedPoint3D point2)
    public ReconstructionDistance estimateDistance(ReconstructedPoint3D point1, ReconstructedPoint3D point2, Matrix jointCovariance)
    public ReconstructionDistance estimatePathLength(List<ReconstructedPoint3D> points)
    public ReconstructionDistance estimatePathLength(List<ReconstructedPoint3D> points, Matrix jointCovariance)
    // all of them: throws NotAvailableException, CoincidentPointsException
    ```
    - Check arguments first (`IllegalArgumentException`): null list, fewer than 2 points, a null point or one without
      coordinates, and, in every mode, a joint covariance that is not 3N x 3N.
    - `CORRELATED` without a joint covariance, and `INDEPENDENT` (also when chosen by `AUTOMATIC`) with a point without
      covariance, throw `NotAvailableException`.
    - Delegate to `DistanceUncertainty3D.alongPath`. In independent mode, when a point is repeated (same instance or same
      non-null id), build the 3N x 3N matrix whose blocks between repetitions are its covariance.
    - Add `(e L)^2` to the variance once, `L` being the whole length. Validate `e` with
      `CovarianceAccuracy.checkRelativeScaleError`. A null mode throws `IllegalArgumentException`.
    - The Javadoc says that points, joint covariance and result share units; that the error comes from
      `KnownBaselineSparseReconstructor.getRelativeScaleError()`; that independent mode ignores the correlation; and what
      happens with coincident points.
  - [x] Task 3.4. Add `ReconstructionDistanceCorrelationModeTest`, `ReconstructionDistanceTest` and
    `ReconstructionDistanceEstimatorTest` without simulations: defaults and setters; distance and path against
    `DistanceUncertainty3D` in both modes; automatic mode equal to correlated with a joint covariance and to independent
    without it, and the mode reported (AC12); AC6 with the error taken from a `KnownBaselineSparseReconstructor` configured with a
    baseline of 2 and a standard deviation of 0.02, for a distance and a path, in both modes; every failure of AC14 that
    belongs to the estimator; points without covariance in correlated mode; closed path in independent mode; coincident
    consecutive points; invalid scale errors and null mode; points unchanged.

### Group 2 — Parallelizable: yes

- [x] **Task 4. Joint covariance in the bundle adjusters** _(java)_ — uses Tasks 1 and 2 — tests in `InMemoryBundleAdjusterTest`, `TemporaryFileBundleAdjusterTest`, `BundleAdjustmentProblemTest`, `BundleAdjusterResultTest` and `ReconstructionAdjustmentTest` (99.6% line, 97.6% branch coverage over the six touched classes), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. In `BundleAdjustmentProblem.java`, while groups are first read, find the position of each requested id, and add
    `int[] getJointCovariancePoints()` (positions in the order requested, empty if nothing is requested). The constructor throws
    `IllegalArgumentException` for an id that is not in the input, that several points have, or whose point is held.
  - [x] Task 4.2. In `BundleAdjusterResult.java` add `getJointCovariance()` (null when not requested or not available), a public
    constructor overload with the joint covariance as last argument, and its place in the package-private constructor. The
    existing public constructor gives null. Describe it in the "Covariances" part of the class Javadoc: 3N x 3N, `x1, y1, z1,
    x2, ...`, order requested, residual variance included.
  - [x] Task 4.3. In `BundleAdjustment.java` run the covariance fit when converged and either `covariancesKept` or a joint covariance
    is requested. Keep `blockCommonCovar` only for the requested blocks, and `blockCovar` only for them unless covariances are
    kept. Compute the result with `PointsJointCovariance` before `blockCovar` is multiplied in place by the variance. Cameras
    and points only get covariances when `covariancesKept`. The joint covariance is null, and the solution is kept, when the
    adjustment does not converge, a requested point is not used by the last selection, or it cannot be computed.
  - [x] Task 4.4. In `ReconstructionAdjustment.adjust` clear the option in the copied configuration, next to `setHeldPoints`.
  - [x] Task 4.5. Update the Javadoc of `InMemoryBundleAdjuster` and `TemporaryFileBundleAdjuster` (memory: the covariances with the
    common parameters of the requested points).
  - [x] Task 4.6. Tests:
    - `InMemoryBundleAdjusterTest#adjust_whenJointCovarianceRequested_returnsIt`: size, symmetry, order requested, diagonal blocks
      equal to the covariances of the points with `covariancesKept`, off-diagonal blocks not zero, and the same matrix with
      `covariancesKept` disabled, where cameras and points have none;
    - in the same class: not requested (null), unknown id, held id and ambiguous id (`IllegalArgumentException`), not converged,
      requested point undetermined, covariance that cannot be computed (see
      `adjust_whenCovarianceCannotBeComputed_keepsSolution`); in the last three the solution is that of the same adjustment
      without the request; `SHARED` intrinsics; all cameras held (off-diagonal blocks 0); repeated id;
    - `TemporaryFileBundleAdjusterTest#adjust_whenJointCovarianceRequested_returnsSameAsInMemory`: several groups, requested points
      in different groups and not in input order, relative 1e-6 of the largest element of each block;
    - `BundleAdjustmentProblemTest`, `BundleAdjusterResultTest` (both constructors) and `ReconstructionAdjustmentTest` (an adjuster
      configured with unknown ids still adjusts, and keeps its option afterwards).

### Group 3 — Parallelizable: yes

- [x] **Task 5. Joint covariance in the re-constructors** _(java)_ — uses Tasks 1, 2 and 4 — tests in `StoredPointsCovarianceTest`, `ReprojectionEvaluatorTest`, `KnownBaselineSparseReconstructorTest` and `SparseReconstructorManyViewsTest` (`StoredPointsCovariance` 94.2% line, 90.0% branch; `ReprojectionEvaluator` 98.6% line), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. In `ReprojectionEvaluator.java` add a way to evaluate the function linearized at the current state of the problem (for
    example a package-private static factory `atCurrentState(problem, selection, listener)`): it does not call
    `setSharedIntrinsics`; every measured and evaluated value is 0; and the derivatives of each sample are those of its view at
    its own current values (`AdjustedView.initialParameters` and `getCommonParameterPositions`), whatever the parameters of the
    fitter are. The behaviour of the existing constructor does not change.
  - [x] Task 5.2. Create the package-private class `StoredPointsCovariance.java`, which computes the joint covariance of stored points in the
    metric stratum: builds a `StorageBundleAdjusterInput` with all views and inlier points and a cancellation that is always
    false, a `BundleAdjustmentProblem` (by blocks when the storage is limited) with a copy of the configuration of the adjuster
    having no held views, no held points, no outliers ignored and the requested ids; selects what takes part excluding
    nothing; fits the evaluator of Task 5.1 with covariances; and calls `PointsJointCovariance` with the variance
    `problem.currentSumOfSquares(usedSamples) / fitter.getChisqDegreesOfFreedom()`. Share the creation of the fitter with
    `BundleAdjustment` instead of copying it. It never writes to the storage nor uses or changes the adjuster itself.
    `NotAvailableException` when a requested point is an outlier or not used, the problem rejects the data (its
    `IllegalArgumentException` is the cause), there is not enough data, the fit fails, or the result is null.
    `ReconstructionStorageException` is not caught.
  - [x] Task 5.3. In `BaseSparseReconstructor.java` add, after `getEuclideanPoints(List)`:
    ```java
    public Matrix getPointsJointCovariance(final List<String> ids) throws LockedException, NotAvailableException
    ```
    Check in this order: null list or id, `running` or `processing`, empty list, unknown id (after `resolvePointId`). Multiply by
    `currentScale^2`. Reuse one private method to know whether the storage is limited, also in `createAdjuster`. The Javadoc says
    the units, how to get metric ones, that it is computed on each request, that it takes the stored state as the optimum of an
    adjustment, and that the baseline error is not included. Link it from `BundleAdjusterConfiguration` and
    `ReconstructionDistanceEstimator`.
  - [x] Task 5.4. `KnownBaselineSparseReconstructorTest` (AC13), with `reconstruct(...)`, 10 views, 0.5 px and seed 0:
    `getPointsJointCovariance_whenFinished_returnsScaledCovariance` (baselines 2 and 1, symmetric, cameras and points unchanged),
    `getPointsJointCovariance_whenRunning_throwsLockedException` (asked from the listener, and between two `processOneView`),
    `getPointsJointCovariance_whenUnknownId_throwsIllegalArgumentException` and
    `getPointsJointCovariance_whenNotComputable_throwsNotAvailableException`.
  - [x] Task 5.5. `SparseReconstructorTest` (or `SparseReconstructorManyViewsTest`, where its helpers fit better): after a final adjustment with
    `covariancesKept`, diagonal blocks match the stored covariances of the points; after a cancelled and after a failed
    reconstruction; id of a joined point; repeated and empty ids; null list; outlier point; `SHARED` mode with views having
    different intrinsic parameters, which are unchanged; limited storage gives the same matrix as an unlimited one; an adjuster
    configured with held views or joint ids of its own.
  - [x] Task 5.6. `StoredPointsCovarianceTest` and new cases in `ReprojectionEvaluatorTest`: null residuals, derivatives equal to those of the
    normal evaluator at the same state, state of the problem unchanged after a fit.
- [x] **Task 6. Simulation of the predicted standard deviations** _(java)_ — uses Tasks 3 and 4 — simulation in `ReconstructionDistanceEstimatorTest`, predicted/observed ratios 1.070 (distance) and 1.076 (path).
  - [x] Task 6.1. In `ReconstructionDistanceEstimatorTest` add the simulation of AC12: 5 views, 30 points, 0.5 px, covariances kept, seeds 0
    to 299 of the noise over the same true geometry and the same scale reference (as
    `BaseBundleAdjusterTest#adjust_whenRepeatedNoise_covarianceMatchesDispersion` does). For the distance between 2 points and
    the path through 5 points, the mean predicted standard deviation in correlated mode is between 0.8 and 1.25 times the
    observed one. The bounds are those of the issue: do not widen them. If they are not met, find the cause.
  - [x] Task 6.2. On one of those adjustments check that automatic mode equals correlated mode with the joint covariance and
    independent mode without it, and the modes reported.

### Group 4 — Parallelizable: no — Task 8 verifies the final state, documentation and release notes included

- [x] **Task 7. Update documentation and release notes** — updated `sfm/uncertainty.adoc`, `sfm/bundle-adjustment.adoc`, `whats-new.adoc`, `CHANGELOG.md`, new `images/sfm/distance-error-correlation.svg`; Java examples compile; Antora exits with 0.
  - [x] Task 7.1. Run `/iru-update-docs`. Target: Antora module ROOT (`docs/modules/ROOT/pages/`).
    - `sfm/uncertainty.adoc`: new section "Distances between points" with the equations (MathJax) of the variance of a distance
      and a path (`g' C g`, with `g` the gradient of the length) and of the scale error (`+ (e L)^2`, once per length); the table
      of the three correlation modes and what the result reports; `getPointsJointCovariance`, its units, when it can be asked
      and what it throws; coincident points; one example. Update "Limits", which says that only an adjustment gives the joint
      uncertainty.
    - Figure: new SVG `docs/modules/ROOT/images/sfm/distance-error-correlation.svg`, the error of a distance between two points
      with independent and with correlated errors, in the style of `error-ellipsoid-confidences.svg`.
    - `sfm/bundle-adjustment.adoc`: joint covariance in "Covariance" (equation `C_ij = C_ic C_cc^-1 C_cj`, free parameters
      only), `jointCovariancePointIds` in "Configuration", when it is null, that re-constructors ignore it, and "Key classes".
  - [x] Task 7.2. Add entries to `whats-new.adoc` and `CHANGELOG.md` (`Unreleased`, Added), citing #91.
  - [x] Task 7.3. In `docs/`, `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0.
- [x] **Task 8. Verify the whole build** — both CI commands BUILD SUCCESS; 4874 tests, 0 failures, 4 skipped; line 96.421% (14710/15256), branch 92.067% (5083/5521); Checkstyle (main, test), PMD, CPD, SpotBugs 0 findings. `CLAUDE.md` not edited: changes proposed to the user.
  - [x] Task 8.1. Run both CI commands of `CLAUDE.md`; both end in `BUILD SUCCESS`.
  - [x] Task 8.2. Run Checkstyle (main and test), PMD, CPD and SpotBugs: 0 findings.
  - [x] Task 8.3. Compare the test count and coverage with the baselines of `CLAUDE.md` (they must not get worse beyond the variation
    described there) and report the new values and the class to add to the `irurueta-geometry` list (`DistanceUncertainty3D`), as
    a proposal: `CLAUDE.md` is only edited with the user's approval.
