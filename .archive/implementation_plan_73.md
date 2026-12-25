# Implementation Plan

## Task summary

Source: GitHub issue #73
Base branch: develop
Evidence: text; target: pr

Issue #73 "Add bundle adjustment of cameras and 3D points" (part 1 of #39) asks for a standalone bundle adjuster in
`com.irurueta.ar.sfm`: it refines all cameras and 3D points together, minimizing the squared distance between the 2D
samples and the projections of the points. It keeps position, orientation and scale, can refine the intrinsic parameters,
leaves outliers and undetermined data out, and reports errors, passes, covariances and progress. The reconstructors (#74)
and the data on disk (#75) are out of scope, but the input interface must already allow reading the points by groups.

Choices made on the user's behalf (challenge them in review):

- **The distance between the two reference centres is kept exactly, not by rescaling.** The centre of the second reference
  camera moves on a sphere around the first one, so it has 2 parameters instead of 3. Nothing is rescaled afterwards.
- **The position and orientation of held cameras are not parameters of the solver.** The fitter counts held parameters when
  it requires more samples than parameters, so leaving them out avoids false rejections. Held points stay as blocks, held
  with `hold`, because every sample needs a block.
- **References completed when the caller holds too little.** If the caller holds something, the default references are not
  used. When no camera is held, the first camera that takes part is held as well. When the held elements do not fix the
  scale (they do with two held cameras with different centres, or a held camera and a held point away from its centre),
  the distance from the first held camera to the next camera with a different centre is kept.
- **Held elements need less data (R7).** A held point needs 1 sample and no parallax. A camera held *by the caller* needs 1
  sample unless its own intrinsics are refined, because its pose is already known. The two default references follow the
  general rule of 6 samples, as R5 says.
- **Points are identified by their position in the input, and samples of the in-memory input by the instance of their
  `ReconstructedPoint3D`.** Ids can be null or repeated today (see #74).
- **Undetermined and held elements have no covariance** in the result. A held camera whose intrinsics are refined has one,
  with zeros in its pose.
- **Covariance of a camera**: 3 rotation increments, 3 centre coordinates and, when refined, horizontal and vertical focal
  length, horizontal and vertical principal point and skewness. It is the inverse of the normal matrix multiplied by the
  residual variance. The fitter's own "adjusted" covariance uses another factor, so it is disabled.
- **Errors are root mean squares per coordinate** (weighted if quality scores are used) over the samples used by the last
  adjustment. These are the magnitudes of AC2 and AC9.
- **Coordinates and parameters are counted without points of fewer than 2 samples** in the check of R11. They never take
  part, and counting them would reject large valid inputs with many points seen once.
- **Skewness refinement is rejected in every mode except shared intrinsics**, not only with separate ones.
- **Defaults**: fixed intrinsics, quality scores ignored, outliers not left out, covariances not computed, 100 iterations,
  tolerance 1e-9 (on the reduced chi square: absolute, in squared pixels, below 1 and relative above it), outlier factor 14, 10 repetitions. The outlier
  factor was 10 and was raised in Task 12.7: in the scenes of AC6, 10 reported 3.9% and 3.4% of the good samples as
  outliers for seeds 1 and 2 (AC6 allows 2%). Over seeds 1 to 20, factor 14 detects 100% of the displaced samples and
  reports at most 1.6% of the others (mean 0.4%); factors 12 to 25 meet AC6, and 30 detects almost none.

Open clarifications: none

## Acceptance criteria coverage

All tests of AC1 to AC12 are in `InMemoryBundleAdjusterTest`.

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2, R3). 5 views and 200 points without noise. The first two cameras are exact, and the other cameras and the points are perturbed: every point is recovered within 1e-6 and the input objects are unchanged" | unit test `#adjust_whenNoNoise_recoversGroundTruth` | Task 6, Task 8, Task 11, Task 12.2 | text |
| 2 | "AC2 (R3). The same scene with 0.5 px of noise per coordinate, seed 1: the root mean square residual per coordinate goes from more than 5 px to between 0.39 and 0.44 px (0.415 px is expected)" | unit test `#adjust_whenNoise_reachesNoiseLevel` | Task 11, Task 12.2 | text |
| 3 | "AC3 (R3). A sample with quality score 0 does not change the result compared with the same input without that sample (tolerance 1e-6)" | unit test `#adjust_whenZeroWeight_ignoresSample` | Task 8, Task 12.2 | text |
| 4 | "AC4 (R4). Without noise and with initial focal lengths 5% too large, shared intrinsics with 5 views and intrinsics per view with 10 views, all pointing in different directions, recover the focal lengths with a relative error under 1e-6; fixed intrinsics do not change them. An initial skewness of 0 is still 0 unless its refinement is requested" | unit test `#adjust_whenIntrinsicsRefined_recoversFocalLength` | Task 6, Task 11, Task 12.3 | text |
| 5 | "AC5 (R5). After AC2, the position and orientation of the first camera are unchanged and the distance between the first two camera centres is the initial one (relative tolerance 1e-9). So are those of a camera held by the caller, and a held point" | unit test `#adjust_whenFinished_keepsReference` | Task 6, Task 9, Task 12.3 | text |
| 6 | "AC6 (R6). In the scene of AC2 with 5% of the samples displaced by 50 px, seeds 1 to 5, at least 95% of the displaced samples and at most 2% of the others are reported as outliers. With the option disabled no outlier is reported" | unit test `#adjust_whenOutliers_leavesThemOut` | Task 10, Task 12.4 | text |
| 7 | "AC7 (R7). A point with 1 sample, a point seen by two cameras with the same centre, a camera with 2 samples, and two cameras that share no point with the rest keep their initial values and are reported, and the adjustment of the rest converges" | unit test `#adjust_whenUnderDetermined_keepsInitialValue` | Task 9, Task 12.4 | text |
| 8 | "AC8 (R8). With a maximum of 1 iteration the result is reported as not converged, and its sum of squared distances is not higher than the initial one" | unit test `#adjust_whenNotConverged_keepsBest` | Task 12.4 | text |
| 9 | "AC9 (R9). When requested, each adjusted point has a 3 x 3 symmetric covariance with a positive diagonal; each adjusted camera has a symmetric one too. When not requested, cameras and points have none, even if the input had one. The initial and final errors and the number of passes are the ones of AC2 (initial over 5 px, final 0.39 to 0.44 px, at least 1 pass)" | unit test `#adjust_whenCovarianceRequested_isAvailable` | Task 4, Task 6, Task 12.5 | text |
| 10 | "AC10 (R10). Progress never decreases and ends at 1.0. Cancelling from the listener ends with `CancelledReconstructionException`" | unit test `#adjust_whenCancelled_stops` | Task 5, Task 11, Task 12.5 | text |
| 11 | "AC11 (R11). One view, no points, a sample that names an unknown view or point, a repeated view id, separate intrinsics with 7 views, separate intrinsics with skewness refined, and as many coordinates as parameters each fail with an exception" | unit test `#adjust_whenInvalidInput_throwsException` (one parameterized case each) | Task 2, Task 8, Task 12.5 | text |
| 12 | "AC12 (R1). 20 views and 2000 points, each seen by 5 views, are adjusted in under 30 s" | performance: unit test `#adjust_whenTwentyViews_finishesInTime` with `@Timeout(30)` | Task 12.6 | text |
| 13 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `sfm/bundle-adjustment.adoc` (new, added to `nav.adoc`), `sfm/structure-from-motion.adoc` (update: link), `whats-new.adoc` (update); content: equations, figures, configuration, api" | `/iru-update-docs`, then in `docs/`: `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0 | Task 14 | none |

## Current code state

**Data types (`src/main/java/com/irurueta/ar/sfm/`)**
- `EstimatedCamera` (id, view id, `PinholeCamera`, quality score, covariance), `ReconstructedPoint3D` (id, point, inlier,
  quality score, covariance, `PointColorData`) and `Sample2D` (id, view id, point, `ReconstructedPoint3D` instance,
  quality score) are mutable beans. They are reused as they are.
- `EuclideanReconstruction.createPoint` shows how results are copied: new beans, sharing the colour instance.
- `CancelledReconstructionException` and `FailedReconstructionException` extend `ReconstructionException`.
- `*Configuration` classes are `Serializable`, with `DEFAULT_*` constants and setters returning the instance.
- Nothing in the package does bundle adjustment.

**Solver (`irurueta-numerical` 1.9.0-SNAPSHOT, published on 2026-12-25 at 13:55 UTC with these classes; no `pom.xml` change)**
- `BlockLevenbergMarquardtGroupFitter(evaluator, reader, numCommon, blockSizes)`; `setTol`, `setItmax`, `setNdone`, `hold`,
  `setCovarianceEnabled`, `setCovarianceAdjusted`, `setBlockCovarianceListener`, `getA`, `getCommonCovar`,
  `getReducedChisq`.
- `BlockLevenbergMarquardtSampleGroup(sampleBlocks, commonParameters, x, y, sig)`: `commonParameters[i]` lists the common
  parameters of sample `i`. The list can be empty and can have a different length in each sample.
- `BlockLevenbergMarquardtGroupReader.of(group, numBlocks)` for a single group.
- It needs at least 1 common parameter and more samples than parameters, held ones included.
- It converges after `ndone` passes where the reduced chi square changes less than `max(tol, tol * chi)`. "Too many
  iterations", a singular system and a failure of the evaluator are all `FittingException`. `getA()` then has the best
  parameters accepted.
- With covariances enabled there is a last solve without damping, which fails if something is not determined.

**Geometry (`irurueta-geometry` 1.7.0-SNAPSHOT)**
- `PinholeCamera.project`, `normalize` and `decompose` modify the camera, so every input camera is copied first with
  `copy()`. `new PinholeCamera(intrinsics, rotation, center)` builds the result.
- `Quaternion.setFromRotationVector` and `MatrixRotation3D` give the rotation of a rotation vector. There is no left
  Jacobian of the exponential map.

**Precedents**
- `ErrorOptimizationCameraCalibrator`: one sample per coordinate, both coordinates taken from one evaluation, large residual
  when a projection is not finite (`UNEVALUABLE_RESIDUAL`), best state kept when the fit fails. Its derivatives are
  numerical, so the analytic ones here are new.
- `.archive/implementation_plan_58.md` and `.archive/implementation_plan_60.md`.

**Docs**: `docs/modules/ROOT/nav.adoc`, `pages/sfm/structure-from-motion.adoc`, `pages/reference.adoc`,
`pages/whats-new.adoc`, figures in `images/sfm/`.

### Mathematics to implement

For a camera with intrinsics `K = (fx, fy, px, py, s)`, base rotation `R0`, rotation increment `d` and centre `C`:

1. `q = exp([d]x) R0 (X - C)`, `a = q1/q3`, `b = q2/q3`, `u = fx a + s b + px`, `v = fy b + py`.
2. `J_q = d(u,v)/dq = [fx/q3, s/q3, -(fx a + s b)/q3 ; 0, fy/q3, -fy b/q3]` (2 x 3).
3. `d(u,v)/dd = -J_q [q]x J_l(d)`, with `J_l` the left Jacobian of SO(3); `d(u,v)/dX = J_q R`; `d(u,v)/dC = -J_q R`.
4. Intrinsics: `du = (a, 0, 1, 0, b)`, `dv = (0, b, 0, 1, 0)` for `(fx, fy, px, py, s)`.
5. Camera on a sphere of radius `r` around the centre `A`: `m = n0 + t1 e1 + t2 e2`, `n = m / |m|`, `C = A + r n`, where
   `n0` is the initial direction and `e1`, `e2` are orthonormal to it. `dC/dt_k = (r / |m|) (I - n n') e_k`.

Common parameters: the shared intrinsics first (4, or 5 with skewness), and then for each view its pose (6 free, 5 on the
sphere, 0 held) followed by its own intrinsics (4) if they are separate. Every adjustment starts again from `d = 0` and
`t = 0` with the last state as its base.

## Implementation steps

Rules for every task: Java 21, Apache header with year 2026, full Javadoc on private members too, member order and
`final` as in `CLAUDE.md`, tests named `method_whenCondition_expectedResult`, JUnit assertions only, 0 findings of
Checkstyle (main and test), PMD, CPD and SpotBugs. Run tests through the `iru-gate-runner` agent with `iru-java-test`.

### Group 1 — Public data types and rotation helper

Parallelizable: yes

- [x] Task 1. Add the configuration _(java)_ — tests in BundleAdjusterConfigurationTest (34) and
  BundleAdjusterIntrinsicsModeTest (2); 100% line and branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create the public enum `BundleAdjusterIntrinsicsMode`: `FIXED`, `SHARED`, `PER_VIEW`
  - [x] Task 1.2. Create the public class `BundleAdjusterConfiguration implements Serializable`, with a `DEFAULT_*`
    constant for each default of the Task summary and setters that return the instance: `maxIterations` (>= 1),
    `convergenceTolerance` (> 0), `qualityScoresUsed`, `intrinsicsMode` (not null), `skewnessRefined`, `initialIntrinsics`
    (null by default, only used by `SHARED`), `outliersIgnored`, `outlierFactor` (> 0), `maxOutlierRepetitions` (>= 1),
    `covariancesKept`, `heldViewIds` and `heldPoints` (positions in the input; sets copied on set, returned unmodifiable,
    empty by default). Values out of range throw `IllegalArgumentException`
  - [x] Task 1.3. Add `BundleAdjusterIntrinsicsModeTest` (`values()`, `valueOf`) and `BundleAdjusterConfigurationTest`
    (defaults, each setter, each rejected value, copies of the sets, serialization with `SerializationHelper`)
- [x] Task 2. Add the input, readable by groups of points _(java)_ — tests in BundleAdjusterPointGroupTest (9) and
  InMemoryBundleAdjusterInputTest (20); 100% line and branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Create the public interface `BundleAdjusterInput`, shaped to fit `BlockLevenbergMarquardtGroupReader`:
    ```java
    List<EstimatedCamera> getCameras();
    int getNumberOfGroups();
    int getNumberOfPoints(int group);
    int getNumberOfSamples(int group);
    BundleAdjusterPointGroup read(int group) throws ReconstructionException;
    ```
    Its Javadoc states that groups have consecutive points in order, that a group always gives the same data, and that a
    group is not used after asking for the next one
  - [x] Task 2.2. Create the public record `BundleAdjusterPointGroup(List<ReconstructedPoint3D> points,
    List<List<Sample2D>> samples)`, where `samples.get(i)` are the samples of point `i`. Different sizes or nulls throw
    `IllegalArgumentException`
  - [x] Task 2.3. Create the public class `InMemoryBundleAdjusterInput implements BundleAdjusterInput`, built from
    collections of cameras, points and samples. It has a single group and finds the point of each sample by instance
    (`IdentityHashMap`). A null collection or element, a repeated point instance, or a sample whose point is null or is
    not in the points throws `IllegalArgumentException`
  - [x] Task 2.4. Add `BundleAdjusterPointGroupTest` and `InMemoryBundleAdjusterInputTest` (grouping, order, null and equal
    ids do not matter, each rejected input)
- [x] Task 3. Add the package-private final class `RotationIncrement` _(java)_ — tests in RotationIncrementTest (7); 100% line and
  branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Static methods on `double[9]` arrays stored by rows: `exp(d, result)` (Rodrigues), `leftJacobian(d,
    result)` and `multiply(a, b, result)`, without allocations. Use the Taylor series below an angle of 1e-4
  - [x] Task 3.2. Add `RotationIncrementTest`: `exp` equals the rotation of `Quaternion.setFromRotationVector`; the left
    Jacobian equals a central difference of `exp(d + h) exp(d)'`, for a random, a tiny and a null increment
- [x] Task 4. Add the public final class `BundleAdjusterResult` _(java)_ — tests in BundleAdjusterResultTest (17); 100% line coverage (no
  branches); no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. Immutable, with a package-private constructor: `getCameras()`, `getPoints()` (same order as the input),
    `isConverged()`, `getInitialError()`, `getFinalError()`, `getNumberOfPasses()`, `isCovarianceAvailable()`,
    `getOutliers()` (list of input `Sample2D`), `getUndeterminedViewIds()` and `getUndeterminedPoints()` (positions). The
    Javadoc defines the errors and the order of the camera covariance given in the Task summary
  - [x] Task 4.2. Add `BundleAdjusterResultTest` (each getter, lists and sets cannot be modified)

### Group 2 — Abstract adjuster, camera model and test scene

Parallelizable: yes

- [x] Task 5. Add the abstract class `BundleAdjuster` and its listener _(java)_ — tests in BundleAdjusterTest (18); 100% line and
  branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. Create the public interface `BundleAdjusterListener`: `onAdjustStart(BundleAdjuster)`,
    `onAdjustEnd(BundleAdjuster)` (only when a result is returned) and `onAdjustProgressChange(BundleAdjuster, float)`
  - [x] Task 5.2. Create the public abstract class `BundleAdjuster`: constructors with and without configuration and
    listener; `getConfiguration`/`setConfiguration` (not null) and `getListener`/`setListener`, whose setters throw
    `com.irurueta.geometry.estimators.LockedException` while running; `isLocked()`; `cancel()` (volatile flag, no effect if
    not running); and
    ```java
    public final BundleAdjusterResult adjust(BundleAdjusterInput input)
            throws LockedException, ReconstructionException
    protected abstract BundleAdjusterResult doAdjust(BundleAdjusterInput input) throws ReconstructionException;
    ```
    `adjust` rejects a null input, locks, clears the cancel flag, notifies start, progress 1.0 and end, and unlocks in
    `finally`. `protected final` helpers: `notifyProgress(float)`, which ignores values that do not increase, and
    `checkCancelled()`, which throws `CancelledReconstructionException`
  - [x] Task 5.3. Add `BundleAdjusterTest` with a `CALLS_REAL_METHODS` mock or a small subclass: locking, order of the
    notifications, progress that never decreases, cancellation, unlocking after an exception
- [x] Task 6. Add the package-private class `AdjustedView`: state, parameters and projection of a camera _(java)_ — tests in AdjustedViewTest (52); 98.0% line and
  95.3% branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 6.1. State from a copy of an `EstimatedCamera`: rotation (`double[9]`), centre and intrinsics (`double[5]`).
    A camera that is null, cannot be decomposed or has non-finite values throws `IllegalArgumentException`
  - [x] Task 6.2. Pose kind (`HELD`, `FREE`, `ON_SPHERE` with the centre of the sphere) and the positions of its common
    parameters. `ON_SPHERE` prepares `n0`, `e1`, `e2` and the radius
  - [x] Task 6.3. `project(commonParams, point, result, commonJacobian, pointJacobian)` as in "Mathematics to implement",
    keeping rotation, Jacobian and centre while the parameters do not change. It returns false when the projection is not
    finite. Also `project(point, result)` with the current state
  - [x] Task 6.4. `accept(commonParams)` makes the adjusted parameters the new state. `toCamera()` gives a new
    `EstimatedCamera` with the id, view id and quality score, and an exact copy of the input `PinholeCamera` if neither pose
    nor intrinsics changed
  - [x] Task 6.5. `covariance(commonCovar, variance)` gives the covariance in the order of the Task summary, applying
    `dC/dt` to a camera on the sphere, made exactly symmetric
  - [x] Task 6.6. Add `AdjustedViewTest`: projection equal to `PinholeCamera.project` with skewness; analytic derivatives
    equal to `JacobianEstimator` for each pose kind and intrinsics mode (relative tolerance 1e-6); the sphere keeps the
    distance; round trip of the state; the input camera is not modified; covariance of a camera on the sphere
- [x] Task 7. Add the test helper `BundleAdjustmentScene` in `src/test/java/com/irurueta/ar/sfm/` _(java)_ — test helper `BundleAdjustmentScene`, checked
  with a temporary test (initial RMS 6.5 to 11.1 px); no new test Checkstyle issues.
  - [x] Task 7.1. Seeded scene (`UniformRandomizer`, `GaussianRandomizer` with a seeded `Random`): number of views and
    points, views per point, intrinsics, noise, displaced samples, focal length factor and perturbation of cameras (all
    but the first two) and points, with an initial error over 5 px. Cameras point in clearly different directions, with
    different roll angles. It gives ground truth, input lists and displaced samples
  - [x] Task 7.2. Methods to add single elements (a camera, a point, a sample), needed by AC7 and AC11

### Group 3 — Problem state

Parallelizable: yes

- [x] Task 8. Add the package-private class `BundleAdjustmentProblem`: validated copy of the input in arrays _(java)_ — tests in BundleAdjustmentProblemTest (45);
  100% line and 97.8% branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 8.1. Read every group into arrays: views (`AdjustedView`), coordinates of the points, and for each sample its
    view, point, coordinates, weight and original `Sample2D`. Weight 1, or the quality score if `qualityScoresUsed`.
    Samples with weight 0 are not used. Points with non-finite coordinates (at infinity) are marked as undetermined
  - [x] Task 8.2. Validate before any work, with `IllegalArgumentException` and a message naming the cause: fewer than 2
    views, no points, repeated view id, sample of an unknown view, sample without finite coordinates, negative or
    non-finite weight, unknown held view or point, `PER_VIEW` with fewer than 8 views, `skewnessRefined` without `SHARED`,
    and coordinates not more than parameters (counted as the Task summary says)
  - [x] Task 8.3. Keep initial and current values. Methods: distance of a sample with the initial and with the current
    values, weighted sum of squares and error of a selection of samples for both states, initial shared intrinsics (given
    by the caller or the average of the views that take part)
  - [x] Task 8.4. Add `BundleAdjustmentProblemTest` (each validation, weights, errors against values computed by hand,
    average intrinsics, input not modified)

### Group 4 — Selection of data and evaluator

Parallelizable: yes

- [x] Task 9. Add the package-private class `ParticipationSelector` (R5, R7) _(java)_ — tests in ParticipationSelectorTest (34);
  100% line and 98.4% branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues. `AdjustedView` now takes the camera centre
  from `computeCameraCenterFiniteCamera`, because the one of `decompose` was only accurate to about 1e-8.
  - [x] Task 9.1. Repeat until nothing changes, only removing elements: views need 6 usable samples of different points that
    take part; points need 2 usable samples in views that take part, and two rays from the camera centres to the point
    with an angle over 1e-3 rad (stop at the first pair that has it; skip a centre that is the point itself). A sample
    whose projection is not finite is not usable. Apply the exceptions for held elements of the Task summary
  - [x] Task 9.2. Connectivity with union-find over views and points: keep only what is connected to the reference. All
    held elements count as joined. Without held elements the reference is the first view that takes part
  - [x] Task 9.3. Choose the references (pose held, pose on the sphere) with the rules of the Task summary, skipping views
    whose centre is the one of the first reference. Report that there is not enough data when there are fewer than 2 views,
    no points, no possible scale, fewer than 8 views with `PER_VIEW`, or not more coordinates than parameters
  - [x] Task 9.4. Add `ParticipationSelectorTest`: each cause of removal, a removal that causes another one, a separate
    group of views, first or second view left out, held views and points, every case of missing references, not enough data
- [x] Task 10. Add the package-private class `OutlierSelector` (R6) _(java)_ — tests in OutlierSelectorTest (9); 100% line and
  branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 10.1. From the current state, compute the distance of every sample with weight whose view and point have taken
    part in some adjustment. The median (`Sorter.median`) uses only those that take part now. A sample is an outlier if its
    distance exceeds `outlierFactor * median`. Elements left out are examined with their last adjusted value, so that the
    selection does not oscillate. Samples never adjusted are never outliers
  - [x] Task 10.2. Add `OutlierSelectorTest`: selection, a sample that is recovered later, a sample never adjusted, a median
    of 0 (without noise, rounding errors must not be outliers: use a minimum threshold of 1e-6 px)
- [x] Task 11. Add the package-private class `ReprojectionEvaluator implements
  BlockLevenbergMarquardtGroupFunctionEvaluator` _(java)_ — tests in
  ReprojectionEvaluatorTest (17); 97.9% line and branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues
  (`ParameterNumber` suppressed on `evaluate`, whose signature is the interface one).
  - [x] Task 11.1. Sample `2 i + c` is coordinate `c` of used sample `i`. Both coordinates come from one projection. It also
    builds the `BlockLevenbergMarquardtSampleGroup` (`sig = 1 / sqrt(weight)`, arrays of common parameters shared by the
    samples of a view) and the initial parameters
  - [x] Task 11.2. A projection that is not finite gives a large residual and null derivatives, so the step is rejected
  - [x] Task 11.3. The first sample of a pass increases the counter of passes and calls a callback, used for progress and
    for cancelling. Cancellation leaves the fitter as an `EvaluationException`
  - [x] Task 11.4. Add `ReprojectionEvaluatorTest` (values and derivatives, passes, not finite projection, weights,
    exception of the callback)

### Group 5 — In-memory adjuster

Parallelizable: yes

- [x] Task 12. Add the public class `InMemoryBundleAdjuster extends BundleAdjuster` _(java)_ — tests in
  InMemoryBundleAdjusterTest (53); 96.3% line and 90% branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  Also changed: `BundleAdjuster.isCancelled()`, `BundleAdjustmentProblem.setSharedIntrinsics` (a skewness that is not
  refined stays that of each view, unless initial intrinsics are given), the `BundleAdjusterResult` Javadoc (errors are
  NaN when no adjustment can run; definition of undetermined elements; passes exclude the covariance fit) and
  `BundleAdjustmentScene.scatteredTargets()`.
  For Task 14: with intrinsics per view, cameras whose principal axes all meet at one point do not determine the focal
  lengths (the adjustment converges with a null error and focal errors of about 0.1-0.2%). The per-view test of AC4 uses
  scattered targets for that reason.
  - [x] Task 12.1. Implement `doAdjust`:
    1. Build the `BundleAdjustmentProblem` (validation).
    2. Select who takes part. If there is not enough data, finish as not converged (step 6).
    3. Fit with `setCovarianceEnabled(false)`, `setCovarianceAdjusted(false)`, held points with `hold`, and one held
       dummy common parameter if there are none. Accept the parameters reached, also after a `FittingException` (which is
       "not converged", unless it was cancelled: then throw `CancelledReconstructionException`).
    4. With `outliersIgnored`, select outliers and repeat from step 2 while the selection changes and repetitions remain.
       The outliers reported are the ones left out of the last adjustment.
    5. With `covariancesKept` and after converging, fit again from the solution with covariances and `setNdone(1)`, keeping
       the block covariances through the listener. If it fails, the previous solution stays valid, without covariances.
    6. When not converged, compare the weighted sum of squares of the initial and the adjusted states over the samples of
       the last adjustment, and return the lower one.
    7. Build the result: elements that do not take part have their initial value; ids, colours, inlier flags and quality
       scores are kept; covariances only for adjusted elements.
    Progress of each repetition covers half of what is left, and grows with the passes inside it; 1.0 only at the end
  - [x] Task 12.2. Tests of AC1, AC2 and AC3, with the names of the coverage table. AC1 also compares every input object
    with a copy made before
  - [x] Task 12.3. Tests of AC4 (both modes, fixed, and skewness) and AC5 (default, held camera, held point), plus held
    points only, a single held camera, all cameras held, refined skewness with `SHARED`, and `initialIntrinsics`
  - [x] Task 12.4. Tests of AC6, AC7 and AC8, plus: outliers that leave a point undetermined, not enough data left after
    leaving elements out, first view left out so that the next two are the reference, first two views with the same centre
  - [x] Task 12.5. Tests of AC9 (also: covariance not available when the last solve fails, reusing the adjuster), AC10 with a
    Mockito listener (also: cancelling during an outlier repetition, the adjuster can be used again) and AC11
    (parameterized; as many coordinates as parameters is 2 views and 5 points: 20 and 20). Check one covariance against
    the dispersion of the point over at least 200 noisy repetitions of a small scene, within a factor of 1.5
  - [x] Task 12.6. Test of AC12 with `@Timeout(30)`. Record the measured time and passes for 5/200, 20/2000, 50/2000 and
    100/2000 views and points in the task note, for the documentation page.
    Measured on an Apple M5 (10 cores, 32 GB), OpenJDK 21.0.10, default configuration, 0.5 px of noise, 5 views per
    point (time of `adjust`, first run in the JVM / second run):

    | Views | Points | Passes | Time (s) |
    |---|---|---|---|
    | 5 | 200 | 9 | 0.053 / 0.006 |
    | 20 | 2000 | 9 | 0.080 / 0.069 |
    | 50 | 2000 | 10 | 0.109 / 0.096 |
    | 100 | 2000 | 10 | 0.249 / 0.234 |
  - [x] Task 12.7. If a default does not meet the criteria, change it in `BundleAdjusterConfiguration` and in this plan, with
    the measurement that justifies it. Do not change the thresholds of the acceptance criteria

### Group 6 — Project files and documentation

Parallelizable: no — the documentation page and the project files describe the same measured behaviour, and both need Group 5

- [x] Task 13. Update the project files and run the full checks — CHANGELOG.md and CLAUDE.md updated; 3533 tests, 0
  failures, 3 skipped; line coverage 94.872% (10805/11389), branch 88.514% (3229/3648); site build succeeds; 0
  Checkstyle (main and test), PMD, CPD and SpotBugs findings.
  - [x] Task 13.1. `CHANGELOG.md`, `Unreleased` / `Added`: the new public classes and what they do (#73)
  - [x] Task 13.2. `CLAUDE.md`: add `BlockLevenbergMarquardtGroupFitter` to the `irurueta-numerical` entry, and update the
    baselines with the measured values
  - [x] Task 13.3. Run `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'`,
    `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` (must end in `BUILD SUCCESS`),
    `mvn checkstyle:checkstyle@checkstyle-test` and `mvn checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs` (0
    findings)
- [x] Task 14. Write the functional documentation (AC-DOC) with `/iru-update-docs`, target Antora module ROOT — new
  page and 3 figures; nav, structure-from-motion, whats-new and reference updated; Java examples compiled; Antora exits
  with 0. The Triggs DOI resolves to Springer, which answered 503 to automated requests; metadata checked in Crossref.
  - [x] Task 14.1. New page `docs/modules/ROOT/pages/sfm/bundle-adjustment.adoc`, with the header attributes and AI note of the
    other pages. Equations (MathJax): projection, reprojection error and cost, rotation parameters, Jacobian blocks,
    normal equations, Schur complement and back substitution, damping, freedom of position and scale (including the sphere
    parameters), covariance. Then outliers, undetermined data, convergence, a table of options and defaults, measured
    times, key classes and references
  - [x] Task 14.2. Complete Java examples, compiled against the code before publishing: basic use, refining intrinsics, leaving
    outliers out
  - [x] Task 14.3. Figures in `docs/modules/ROOT/images/sfm/`, in the style of `epipolar/rectification-epipolar-lines.svg`:
    `bundle-of-rays.svg` (rays and reprojection errors), `bundle-adjustment-blocks.svg` (blocks of the Jacobian and normal
    matrices) and `reduced-camera-system.svg`. Look at each one rendered
  - [x] Task 14.4. Add the page to `nav.adoc` under "Structure from Motion"; link it from `sfm/structure-from-motion.adoc`; add
    an entry to `whats-new.adoc` under "Unreleased"; add B. Triggs et al., "Bundle Adjustment - A Modern Synthesis"
    (https://doi.org/10.1007/3-540-44480-7_21) to `reference.adoc`, checking that the link resolves
  - [x] Task 14.5. In `docs/`, run `npx antora --log-failure-level=warn antora-playbook.yml`: it must exit with 0
