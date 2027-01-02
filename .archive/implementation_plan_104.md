# Detect failing reconstructions and recover from them

## Task summary

A user processing a long sequence gets today either a dead re-constructor (a bad initial pair ends the process) or a
silently degraded reconstruction (nothing measures how good a view is). This work makes the sequential re-constructors
(`SparseReconstructor`, `KnownBaselineSparseReconstructor`) reject a bad second view and go on, report statistics of every
view, reject views below configurable minimums, guard bundle adjustments, notify when tracking is lost, and start a new
reconstruction while the previous ones remain readable. It also validates baselines in both known-baseline re-constructors.

Every new threshold is disabled by default. Only R1, R7 and the parallax floor below change behaviour unconditionally.

Source: GitHub issue #104
Base branch: develop
Evidence: text; target: pr

Decided by the user:

- **Scope**: all of R1-R8 in one branch and one pull request.
- **Pure rotation (AC1)**: initial pairs whose median triangulation angle is below 0.0001 degrees are always rejected,
  whatever the R8 setting. An experiment showed that a noise-free pure rotation is accepted today with 100 of 100 inlier
  points and a median angle below 0.00001 degrees. The R8 setting (default 0) is still what rejects noisy rotations.
- **Restart (R3)**: explicit call only, also from the tracking-lost callback. No automatic option.
- **Final adjustment**: when enabled, a reconstruction gets its own final adjustment before a new one starts.
- **Time budget (R6)**: two settings, one for local and one for final adjustments, both unlimited by default.

- **AC8, two-views re-constructor**: accepted that `KnownBaselineTwoViewsSparseReconstructor` delivers cameras and points
  unscaled before failing, since it notifies them before post-processing. It is documented, and the order is unchanged.

Choices made, open to change during review:

- **One storage for all reconstructions (R3).** View and point ids keep counting up, so they cannot collide, and any
  storage (memory, files, custom) works unchanged. Existing getters without arguments give the *current* reconstruction;
  `getPreviousReconstructions()` gives the earlier ones, which can be read until `reset()`, which removes everything.
- **When a restart takes effect.** `startNewReconstruction()` only records the request. It is applied in the next step,
  once the listener says that there are more views, and before their samples are requested. It returns `false` and does
  nothing when the process is not running (before any view, or after the end). If there are no more views the request is
  dropped. A reconstruction with fewer than 2 accepted views has no cameras: it is discarded instead of being kept.
- **Tracking lost (R2).** All rejected views count, and processing continues after the notification. It is notified once,
  when the count reaches the limit, and again only after an accepted view, a restart or a reset puts the count at zero.
- **Storage removal (R4, R6).** `ReconstructionStorage` and its parents are not in any release (1.6.2 does not have
  them), so they get new *abstract* methods. No compatibility is lost.
- **Rollback.** The guarded storage records the previous value of what a view overwrites, only when a setting can need
  it. Ids of views that are removed are reused; ids of points are not.
- **Withdrawn view (R6).** It is reported with the existing `onSamplesRejected` methods, with a new reason, and with the
  statistics callback. The count of failed local adjustments starts again after it.
- **Failed local adjustment (R6)**: an exception, an unusable result, a result discarded for not converging, or the time
  budget exceeded. Cancelling the reconstruction and not reducing the error are not failures.
- **Time budget enforcement**: inside `BundleAdjuster`, as a deadline checked wherever cancellation is already checked, so
  no thread is needed. A result that arrives after the deadline is also discarded.
- **Baselines (R7).** `setBaseline` does not throw, since AC8 requires those values to reach `onFail`. An estimated
  baseline of zero or not finite fails the process, as R7 says.
- **Non-finite initial values (R7).** A non-finite camera, or no finite point at all, rejects the second view. An isolated
  non-finite point is not stored, and does not reject the view.
- **Inliers of a camera (R4, R5)**: samples whose reprojection error with the final camera is at most
  `getAdditionalCamerasThreshold()`. This does not depend on the robust method or on keeping its inliers.
- **Camera quality score (R5)**: `inlierRatio / (1 + medianReprojectionError)`, from 0 to 1, higher is better. It is set on
  cameras of additional views; the first two keep the default value.
- **Statistics of a view rejected before its camera is estimated**: 0 inliers, ratio 0, 0 points, and `NaN` median error.
- **New reasons**: `QUALITY_BELOW_MINIMUM` (R4), `PARALLAX_TOO_LOW` (R8 and the floor), `ADJUSTMENT_FAILED` (R6).
- **Ranges**: see Task 1. The angle is in radians, as in the rest of the library.
- **Order of callbacks.** `onSamplesAccepted` is called after the initial cameras, or the matches of an additional view,
  are known to be good, so that an accepted view is never rejected in the same step. The order of calls does not change.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). in `SparseReconstructorTest`, a second view that is a pure rotation of the first is rejected, `onFail` is not called, and a third view with a baseline is accepted as second view (view id 1) and yields points." | unit tests `SparseReconstructorTest`, `InitialPairValidationTest` | Task 7, Task 10 | text |
| 2 | "AC2 (R2). with the limit set to 3, three consecutive rejected views produce exactly one tracking-lost notification with the value 3; with the default configuration ten rejected views produce none." | unit tests `SparseReconstructorTest` | Task 13 | text |
| 3 | "AC3 (R3). after 4 accepted views and a restart, the 4 cameras and their points are still returned by the previous reconstruction, 2 further views produce a new reconstruction, and no point id or view id is shared between both." | unit tests `SparseReconstructorTest`, `SparseReconstructionTest` | Task 8, Task 14 | text |
| 4 | "AC4 (R4). with minimum inlier count 50 and a view whose camera estimation has 20 inliers, the view is rejected with the reason "additional camera estimation failed" or a more specific one, and the camera and point counts equal those before the view; with the default configuration the same view is accepted." | unit tests `SparseReconstructorTest` | Task 6, Task 11 | text |
| 5 | "AC5 (R4). setting a negative minimum or a ratio outside [0, 1] throws `IllegalArgumentException`." | unit tests `BaseSparseReconstructorConfigurationTest` | Task 1 | text |
| 6 | "AC6 (R5). for a noise-free view with 100 matches the statistics report 100 matches, inlier ratio 1.0 and a median reprojection error below 1e-6, and `EstimatedCamera.getQualityScore()` of the new camera is finite." | unit tests `SparseReconstructorTest` | Task 5, Task 6, Task 11 | text |
| 7 | "AC7 (R6). with the discard option on and an adjuster mock returning `isConverged() == false`, cameras and points are unchanged and the failed-adjustment callback is called; with a time budget of 1 ms and an adjuster mock that takes 100 ms, the adjustment is cancelled and the reconstruction is unchanged; with a limit of 2 consecutive failed local adjustments, the last view is reported as rejected after the second failure." | unit tests `SparseReconstructorTest`, `ReconstructionAdjustmentTest`, `BundleAdjusterTest` | Task 3, Task 9, Task 12 | text |
| 8 | "AC8 (R7). in `KnownBaselineSparseReconstructorTest` and `KnownBaselineTwoViewsSparseReconstructorTest`, baselines 0.0, -1.0, `Double.NaN` and `Double.POSITIVE_INFINITY` end with `onFail` and the reason "scale or baseline invalid", and no Euclidean camera or point is delivered." | unit tests in both classes | Task 4 | text |
| 9 | "AC9 (R8). with the minimum angle set to 1 degree, a second view whose median triangulation angle is 0.1 degrees is rejected and one with 5 degrees is accepted; with the default 0 both are accepted." | unit tests `SparseReconstructorTest`, `InitialPairValidationTest` | Task 7, Task 10 | text |
| 10 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `sfm/structure-from-motion.adoc` (update, including the sentence that a failure in any step ends the process), `sfm/bundle-adjustment.adoc` (update: R6 settings), `whats-new.adoc` (update); content: workflow (detection and recovery flow: reject, tracking lost, restart), configuration (table of the new settings and defaults); formats: Mermaid for the flow." | `/iru-update-docs`; `npm run build` in `docs` prints no `WARN` or `ERROR` line | Task 15 | none |

## Current code state

All classes are in `src/main/java/com/irurueta/ar/sfm`, tests in `src/test/java/com/irurueta/ar/sfm`.

- **`BaseSparseReconstructor`**: `processStep()` asks for more views, `processView()` dispatches on `getViewCount()` (0, 1 or
  more), and `reject(reason, cause)` notifies. View ids are the number of accepted views. `processSecondView` calls
  `notifySamplesAccepted()` and `onFundamentalMatrixEstimated` *before* estimating the initial cameras, and a failure there
  returns `ViewOutcome.FAILED`. `processAdditionalView` stores the camera and samples with `reconstruction.acceptView`, and then
  `applyMatches` changes points. `adjust(finalAdjustment)` runs adjustments and notifies. `isSecondView()` depends on
  `currentEstimatedFundamentalMatrix` being null, so a rejected second view must set it to null again.
- **`SparseReconstruction`**: creates, extends and joins points. Assumes that the first views are 0 and 1
  (`FIRST_VIEW_ID`, `SECOND_VIEW_ID`). Point ids are consecutive numbers as text (`nextPointId`). Joined points are removed
  and kept in `aliases`; `adjustedPoints` is a `BitSet`. Stored instances are never modified, always copied and put again,
  so keeping references to previous instances is a valid undo record.
- **`GuardedReconstructionStorage`**: the only way in which the library writes to the storage.
- **Storages**: `CameraStorage` and `SampleStorage` cannot remove a camera or the samples of a view; `PointStorage` has
  `removePoint`. Implementations: `InMemoryReconstructionStorage`, `CompositeReconstructionStorage`,
  `TemporaryFileReconstructionStorage`, `TemporaryFileCameraStorage`, `TemporaryFileSampleStorage` (an open-addressing hash
  table of records, plus linked lists per view and per point), and `GuardedReconstructionStorage`.
- **`ReconstructionAdjustment`**: `adjustLocal` and `adjustAll` use `storage.getViewIds()` and `storage.getPointIds()`, so all
  the storage. `adjust` discards unusable results and those that do not reduce the error, and ignores `isConverged()`.
  `StoredPointsCovariance` also uses all the storage.
- **`BundleAdjuster`**: `adjust` is final. `checkCancelled()` and the package-private `isCancelled()` are polled by
  `BundleAdjustment` during the fit.
- **`AdditionalCameraEstimation.estimate`** returns `Result(camera, covariance)`. Inliers are discarded.
- **`KnownBaselineSparseReconstructor.postProcessOne`** and **`KnownBaselineTwoViewsSparseReconstructor.postProcessOne`**
  compute `baseline / estimatedBaseline` and only fail when a later step throws.
- **`BaseSparseReconstructorConfiguration`**: each setting has a `DEFAULT_...` constant, a field, a getter, a setter that
  returns `T`, and a line in `copyState`. `serialVersionUID` is fixed. `setLocalAdjustmentViews` is the model for validation.
- **Tests**: `SequenceScene` and `SequenceViews` supply seeded sequences to a mocked listener, by view id. Tests of rejected
  views need to supply samples by *request* and not by view id. `SparseReconstructorTest.
  start_whenInitialCamerasCannotBeEstimated_failsWithReasonUntilReset` checks the behaviour that R1 changes.

## Implementation steps

### Group 1 — Building blocks (Parallelizable: yes)

- [x] Task 1. Add the new settings to `BaseSparseReconstructorConfiguration` _(java)_ — tests in BaseSparseReconstructorConfigurationTest; BaseSparseReconstructorConfiguration 100% line / 100% branch; no new Checkstyle/PMD/CPD/SpotBugs findings.
  - [x] Task 1.1. Add these settings, each with a public `DEFAULT_...` constant, a private field, a getter, a setter that
    returns `T` and throws `IllegalArgumentException` out of range (also for `NaN`), and Javadoc with unit, range and the
    value that disables it:

    | Setting | Type | Default (disabled) | Valid values |
    |---|---|---|---|
    | `maxConsecutiveRejectedViews` | `int` | `Integer.MAX_VALUE` | 1 or greater |
    | `minAdditionalCameraInliers` | `int` | 0 | 0 or greater |
    | `minAdditionalCameraInlierRatio` | `double` | 0.0 | 0 to 1 |
    | `maxAdditionalCameraMedianReprojectionError` | `double`, pixels | `Double.POSITIVE_INFINITY` | greater than 0 |
    | `minAdditionalViewPoints` | `int` | 0 | 0 or greater |
    | `nonConvergedAdjustmentDiscarded` | `boolean` | `false` | |
    | `maxLocalAdjustmentMilliseconds` | `int` | `Integer.MAX_VALUE` | 1 or greater |
    | `maxFinalAdjustmentMilliseconds` | `int` | `Integer.MAX_VALUE` | 1 or greater |
    | `maxConsecutiveFailedLocalAdjustments` | `int` | `Integer.MAX_VALUE` | 1 or greater |
    | `minInitialTriangulationAngle` | `double`, radians | 0.0 | 0 to pi/2 |

  - [x] Task 1.2. Copy them in `copyState`. Do not change `serialVersionUID`.
  - [x] Task 1.3. Configurations serialized before this change have no value for the new fields, which Java reads as zero.
    Zero is not valid for the settings whose default is a maximum, and would reject every view. Add a private
    `readObject(ObjectInputStream)` that calls `defaultReadObject()` and replaces a zero in those five settings by its default.
  - [x] Task 1.4. Tests in `BaseSparseReconstructorConfigurationTest`: default values, set and get, each limit of each range
    (AC5: negative minimums, ratios -0.1 and 1.1, `NaN`), copy, serialization round trip, and zeros replaced when reading.
    Extend the copy tests of the concrete configurations if they list all settings (`ReconstructorConfigurationCopyHelper`).
- [x] Task 2. Let storages remove a camera and the samples of a view _(java)_ — tests in BaseReconstructionStorageTest, Composite/Guarded/TemporaryFileReconstructionStorageTest (file growth test in the latter, as it needs the files); 100% line, branch 97-100% (InMemory 97.1%, TemporaryFileSampleStorage 97.6%); no new quality findings.
  - [x] Task 2.1. Add abstract methods, which do nothing if there is nothing to remove:
    ```java
    // CameraStorage
    void removeCamera(int viewId);
    // SampleStorage: samples of the view are also removed from the points that they belong to
    void removeViewSamples(int viewId);
    ```
  - [x] Task 2.2. Implement them in `InMemoryReconstructionStorage` (with its indexes), `CompositeReconstructionStorage`,
    `TemporaryFileReconstructionStorage` and `GuardedReconstructionStorage` (through `run`).
  - [x] Task 2.3. Implement `TemporaryFileCameraStorage.removeCamera` and `TemporaryFileSampleStorage.removeViewSamples`. Removed
    records are evicted from the cache and reused by later additions, so that repeated rejections do not make the file grow.
    In the sample storage unlink each record from its point, and remove it from the hash table without breaking the probing
    of the remaining ones (rebuild the table, or shift the entries that follow).
  - [x] Task 2.4. Tests in `BaseReconstructionStorageTest` (shared by the storages), `CompositeReconstructionStorageTest` and
    `GuardedReconstructionStorageTest`: remove and read, unknown view, other views and points untouched, add the same view
    again, samples of a point after removing one of its views, many removals with colliding hashes, and no file growth.
- [x] Task 3. Add a time limit to `BundleAdjuster` _(java)_ — tests in BundleAdjusterTest; BundleAdjuster 100% line / 100% branch; `maxMilliseconds` made volatile to fix a SpotBugs finding; no new quality findings.
  - [x] Task 3.1. Package-private `void setMaxMilliseconds(int maxMilliseconds)` (`Integer.MAX_VALUE` for none). `adjust`
    computes the deadline with `System.nanoTime()` when it locks; compare by difference to avoid overflow.
  - [x] Task 3.2. `isCancelled()` and `checkCancelled()` also report cancellation once the deadline has passed, so that
    `InMemoryBundleAdjuster`, `TemporaryFileBundleAdjuster` and custom subclasses stop with `CancelledReconstructionException`.
  - [x] Task 3.3. Tests in `BundleAdjusterTest` with a subclass whose `doAdjust` waits and then calls `checkCancelled()`: over
    the limit, under it, without limit, and the limit not kept for the next adjustment when it is set back.
- [x] Task 4. Reject invalid baselines in both known-baseline re-constructors _(java)_ — tests in both KnownBaseline re-constructor tests; 100% line, 92.9% / 90% branch; no new quality findings. The two-views re-constructor has no Euclidean callbacks: it notifies metric cameras and points before post-processing, so the test checks that they are not scaled.
  - [x] Task 4.1. `KnownBaselineSparseReconstructor.postProcessOne`: for the initial pair, if the configured baseline, the
    estimated one or the resulting scale is not finite and greater than 0, call
    `setFailure(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, null)` and return false before creating any Euclidean
    camera or point and before changing `currentScale`.
  - [x] Task 4.2. The same in `KnownBaselineTwoViewsSparseReconstructor.postProcessOne`, before `transformInPlace`.
  - [x] Task 4.3. Update the Javadoc of both classes and of `setBaseline` in both configurations: the value is not checked
    there, and an invalid one makes the process fail.
  - [x] Task 4.4. Parameterized tests (AC8) in `KnownBaselineSparseReconstructorTest` and
    `KnownBaselineTwoViewsSparseReconstructorTest` with 0.0, -1.0, `NaN` and `POSITIVE_INFINITY`: `onFail` once, the reason, and no
    `onEuclideanCameraEstimated` nor `onEuclideanReconstructedPointsEstimated` (or unscaled cameras and points in the two-views
    one). Adapt the existing `NaN` test.
- [x] Task 5. Add the reasons, the statistics and the listener methods _(java)_ — tests in ReconstructionFailureReasonTest, ViewStatisticsTest and BaseSparseReconstructorTest; 100% coverage; no new quality findings.
  - [x] Task 5.1. `ReconstructionFailureReason`: add `QUALITY_BELOW_MINIMUM`, `PARALLAX_TOO_LOW` and `ADJUSTMENT_FAILED` after
    `ADDITIONAL_CAMERA_ESTIMATION_FAILED`, all three only for rejections, and update the Javadoc of
    `INITIAL_CAMERAS_ESTIMATION_FAILED` (a rejection in the sequence re-constructors). Update `ReconstructionFailureReasonTest`.
  - [x] Task 5.2. Public record `ViewStatistics(int viewId, boolean accepted, int samples, int matches, int inliers, double
    inlierRatio, double medianReprojectionError, int activeInlierPoints)`. Its Javadoc says what each value means for the
    first, second and additional views, and when the camera was not estimated. Add `ViewStatisticsTest`.
  - [x] Task 5.3. Default methods of `BaseSparseReconstructorListener`, which do nothing:
    ```java
    default void onViewProcessed(R reconstructor, ViewStatistics statistics)
    default void onTrackingLost(R reconstructor, int rejectedViews)
    ```
    Javadoc: `onViewProcessed` is called once for each accepted or rejected view, after the other methods of the view and
    before its local adjustment; and again, as rejected, if the view is withdrawn. `onTrackingLost` can call
    `startNewReconstruction()`. Update the Javadoc of `onSamplesAccepted`, `onSamplesRejected` and `onFail`.
  - [x] Task 5.4. Tests in `BaseSparseReconstructorTest` that both methods do nothing by default, as the existing ones.

### Group 2 — Measures and undo (Parallelizable: yes)

- [x] Task 6. Measure the estimation of additional cameras _(java)_ — tests in AdditionalCameraEstimationTest; AdditionalCameraEstimation 97.9% line / 81.3% branch (Result 100%/100%); no new Checkstyle/PMD/CPD/SpotBugs findings.
  - [x] Task 6.1. `AdditionalCameraEstimation.Result` gets `int inliers` and `double medianReprojectionError`, computed with the
    final camera: inliers are the samples with error at most `configuration.getAdditionalCamerasThreshold()`, and the median is
    that of the inliers (`NaN` without inliers). Errors that are not finite are not inliers. Reuse the projection code of
    `selectSamples`.
  - [x] Task 6.2. `double qualityScore(int samples)` in the record: `inliers / samples / (1 + median)`, and 0 without inliers.
  - [x] Task 6.3. Tests in `AdditionalCameraEstimationTest`: noise-free, with displaced samples, without inliers.
- [x] Task 7. Validate the initial pair in a new class `InitialPairValidation` _(java)_ — tests in InitialPairValidationTest; 94.6% line / 90.9% branch; a MagicNumber Checkstyle finding was fixed; no new quality findings.
  - [x] Task 7.1. Package-private final class with
    `static StepOutcome<Double> validate(InitialCamerasEstimation.Result estimation, List<Point3D> points, double minimumAngle)`.
    It fails with `INITIAL_CAMERAS_ESTIMATION_FAILED` when a camera is not finite or has no finite centre, or when no point is
    finite; and with `PARALLAX_TOO_LOW` when the median angle between the rays from both centres to each finite point is below
    `Math.max(MIN_ANGLE, minimumAngle)`, with `MIN_ANGLE = Math.toRadians(1e-4)`. Otherwise its value is the median angle.
  - [x] Task 7.2. Compute angles with `atan2` of the norms of the cross and dot products, which is accurate for tiny angles. Do
    not modify the given cameras: decompose copies. Reuse what `irurueta-geometry` has for centres and distances.
  - [x] Task 7.3. `InitialPairValidationTest`: angles of 0, 0.1, 1 and 5 degrees with minimum 0 and 1 degree, points at
    infinity, some and all points not finite, and a non-finite camera.
- [x] Task 8. Undo record and several reconstructions in `SparseReconstruction` _(java)_ — tests in SparseReconstructionTest, GuardedReconstructionStorageTest and StoredPointsCovarianceTest; line/branch: SparseReconstruction 98.7%/97.3%, GuardedReconstructionStorage 99.3%/83.9%, ReconstructionRange 100%/100%, StoredPointsCovariance 94.3%/90%; no new quality findings. Added `discardCurrent(int)` for Task 14.2.
  - [x] Task 8.1. `GuardedReconstructionStorage`: `startRecording()`, `stopRecording()` (forgets the record) and `rollback()`.
    While recording, the first time that a camera, point or sample is put or removed, keep its previous value, or that there
    was none. `rollback()` restores previous values and removes what did not exist, with the methods of Task 2. `clear()` also
    forgets the record. Nothing is read or kept when it is not recording.
  - [x] Task 8.2. `SparseReconstruction`: the same three operations, which also restore `aliases` and `adjustedPoints`. Do not
    restore `nextPointId`, since ids are not reused.
  - [x] Task 8.3. Package-private record `ReconstructionRange(int firstViewId, int endViewId, long firstPointId, long
    endPointId, double scale)` for a closed reconstruction. `SparseReconstruction` keeps the first view id and first point id of
    the current one, `List<ReconstructionRange>` of the closed ones, and has `ReconstructionRange closeCurrent(int endViewId,
    double scale)`, emptied by `clear()`. `getViewIds()` and `getPointIds()` give those of the current reconstruction, and
    overloads those of a range. Points are given in numeric order of id, which is their order of creation, also after a
    rollback puts a removed point again.
  - [x] Task 8.4. Replace `FIRST_VIEW_ID` and `SECOND_VIEW_ID` by the first view of the current reconstruction and the next one
    (`isCameraCovarianceKept`, `cameraModel`, `firstCameraCentre`).
  - [x] Task 8.5. `evaluate` ignores a match that names a sample or a point of a closed reconstruction, so that
    reconstructions never mix.
  - [x] Task 8.6. `addInitialPoints` creates no point for a match whose estimated point is not finite.
  - [x] Task 8.7. `StoredPointsCovariance` takes the view ids and point ids to use instead of reading all those of the storage.
    Adapt its caller, keeping today's result for a single reconstruction.
  - [x] Task 8.8. Tests in `SparseReconstructionTest`, `GuardedReconstructionStorageTest` and the test of
    `StoredPointsCovariance`: rollback after creating, extending and joining points (cameras, points, samples, aliases and
    order equal those before), with memory and file storage; closed ranges; matches that name a closed reconstruction.

### Group 3 — Detection and recovery in the re-constructors (Parallelizable: no — Tasks 9 to 14 all edit `BaseSparseReconstructor.java` and its tests, in this order)

- [x] Task 9. Guard the adjustments in `ReconstructionAdjustment` _(java)_ — implemented in ReconstructionAdjustment, BaseSparseReconstructor(Listener) and SparseReconstruction.getPointIds(); tests added in ReconstructionAdjustmentTest and SparseReconstructorTest; group validated (5584 tests, 0 failures, 12 skipped; no Checkstyle/PMD/CPD/SpotBugs findings; BaseSparseReconstructor 98.5% line / 90.8% branch, ReconstructionAdjustment 100% / 98.9%, SparseReconstruction 98.7% / 97.8%).
  - [x] Task 9.1. Use the view and point ids of the current reconstruction (Task 8.3) in `adjustLocal` and `adjustAll`.
  - [x] Task 9.2. `adjustLocal` and `adjustAll` receive the time budget and whether results that did not converge are discarded.
    Set the limit of the adjuster before running it and set it back to `Integer.MAX_VALUE` in the `finally` that restores the
    configuration. Measure the time as well: a result that arrives after the budget gives `Changes.failed(result, cause)`
    with a `CancelledReconstructionException`, converted with `ReconstructionStepException.unchecked`. This also covers adjusters
    that do not check cancellation.
  - [x] Task 9.3. A result with `isConverged() == false` gives `Changes.failed(result, null)` when the option is on. A
    cancellation of the whole reconstruction is still not a failure.
  - [x] Task 9.4. Pass the settings from `BaseSparseReconstructor.adjust`. Tests in `ReconstructionAdjustmentTest` and, for the
    first two cases of AC7, in `SparseReconstructorTest` with an adjuster mock.
- [x] Task 10. Reject a bad second view instead of failing (R1, R7, R8) _(java)_ — implemented in BaseSparseReconstructor, tests added in SparseReconstructorTest; all estimated points (not only inliers) are used in the check; group validated (5584 tests, 0 failures, 12 skipped; no Checkstyle/PMD/CPD/SpotBugs findings; BaseSparseReconstructor 98.5% line / 90.8% branch).
  - [x] Task 10.1. In `processSecondView`, estimate the initial cameras and validate them with `InitialPairValidation` before
    `notifySamplesAccepted()` and `onFundamentalMatrixEstimated`. On failure set `currentEstimatedFundamentalMatrix` to null and
    return `reject(reason, cause)`. The next view is then tried against the first one, as view id 1.
  - [x] Task 10.2. Replace the existing test of the failed initial pair by one that expects a rejection, no `onFail`, and no
    failure reason. Check other tests that expect `INITIAL_CAMERAS_ESTIMATION_FAILED` as a failure of the sequence
    re-constructors (the paired-views and two-views ones do not change).
  - [x] Task 10.3. Tests in `SparseReconstructorTest`: AC1 (noise-free pure rotation, then a view with baseline), AC9 (angles of
    0.1 and 5 degrees, minimum of 0 and of 1 degree), non-finite cameras, and several rejected second views in a row.
- [x] Task 11. Statistics of every view and minimums of additional views (R4, R5) _(java)_ — implemented in BaseSparseReconstructor (and ViewStatistics Javadoc), tests in SparseReconstructorTest; group validated (5584 tests, 0 failures, 12 skipped; no Checkstyle/PMD/CPD/SpotBugs findings; BaseSparseReconstructor 98.5% line / 90.8% branch).
  - [x] Task 11.1. In `processAdditionalView`, after estimating the camera and before storing anything, reject with
    `QUALITY_BELOW_MINIMUM` a view below the minimum inliers or ratio, or above the maximum median error. Restore the previous
    fundamental matrix, and do not notify `onFundamentalMatrixEstimated` for a rejected view.
  - [x] Task 11.2. Then store the view and apply its matches, and only then notify `onSamplesAccepted`,
    `onFundamentalMatrixEstimated`, `onMetricCameraEstimated` and `onMetricReconstructedPointsEstimated`, in the same order as
    today. When `minAdditionalViewPoints` is greater than 0, record before storing, and if fewer inlier points were
    triangulated or updated, roll back and reject with `QUALITY_BELOW_MINIMUM`.
  - [x] Task 11.3. Set the quality score of the new camera from Task 6.2.
  - [x] Task 11.4. Call `onViewProcessed` for every accepted or rejected view. For the second view, inliers are its inlier
    samples with a point, and the median is that of their reprojection errors. Keep the statistics in a local builder or a
    small package-private class, not in many fields.
  - [x] Task 11.5. Tests in `SparseReconstructorTest`: AC4 (30 matches, 20 of them good, minimum 50, and the same view with the
    default configuration), each other minimum, points joined by a view that is rolled back, AC6, and the statistics of
    first, second and rejected views. Check that the results of a whole sequence with default settings equal those before.
- [x] Task 12. Withdraw a view after repeated failed local adjustments (R6) _(java)_ — implemented in BaseSparseReconstructor and SparseReconstruction.isRecording(), tests in SparseReconstructorTest, KnownBaselineSparseReconstructorTest and SparseReconstructionTest; group validated (5584 tests, 0 failures, 12 skipped; no Checkstyle/PMD/CPD/SpotBugs findings; BaseSparseReconstructor 98.5% line / 90.8% branch, SparseReconstruction 98.7% / 97.8%).
  - [x] Task 12.1. Private record with the state of the re-constructor before a view (cameras, active points, Euclidean ones,
    fundamental matrix, tracked samples, scale), taken when a view starts.
  - [x] Task 12.2. Count consecutive failed local adjustments; one that does not fail sets the count to zero. When
    `maxConsecutiveFailedLocalAdjustments` is not unlimited, record while the view is stored and stop recording once its local
    adjustment ends. When the count reaches the limit, roll back the last view, restore that state, subtract the view
    from the count of views, notify it as rejected with `ADJUSTMENT_FAILED` and the cause of the last failure, and set the
    count to zero. Withdrawing the second view leaves only the first one waiting for another.
  - [x] Task 12.3. Tests: third case of AC7, withdrawing the second view, the next view after a withdrawn one gets the same
    view id and is accepted, and a success between two failures.
- [x] Task 13. Notify when tracking is lost (R2) _(java)_ — implemented in BaseSparseReconstructor, tests in SparseReconstructorTest; group validated (5584 tests, 0 failures, 12 skipped; no Checkstyle/PMD/CPD/SpotBugs findings; BaseSparseReconstructor 98.5% line / 90.8% branch).
  - [x] Task 13.1. Count consecutive rejected views in `reject` and for withdrawn views. Set it to zero when a view is accepted
    and in `reset()`. Call `onTrackingLost` when it reaches the limit, after the other notifications of the view.
  - [x] Task 13.2. Tests: AC2, no second notification for a fourth rejected view, and a new one after an accepted view.
- [x] Task 14. Start a new reconstruction keeping the previous ones (R3) _(java)_ — implemented in BaseSparseReconstructor, PreviousReconstruction (new) and SparseReconstruction.getFirstViewId(), tests in SparseReconstructorTest, KnownBaselineSparseReconstructorTest and PreviousReconstructionTest; initial matches now use the ids of both views instead of 0 and 1; group validated (5584 tests, 0 failures, 12 skipped; no Checkstyle/PMD/CPD/SpotBugs findings; BaseSparseReconstructor 98.5% line / 90.8% branch, PreviousReconstruction 100% / 100%, SparseReconstruction 98.7% / 97.8%).
  - [x] Task 14.1. Public `boolean startNewReconstruction()`, as described in the Task summary. Add a volatile or plain flag as
    `cancel()` requires, cleared in `reset()` and when it is applied.
  - [x] Task 14.2. Apply it in `processStep()` after `hasMoreViewsAvailable`: with 2 or more views, run the final adjustment if
    enabled and close the range with the current scale; with 1 view, remove its samples; with none, do nothing. Then clear
    cameras, active points, fundamental matrix, scale and both counts. Ids go on from `getViewCount()`.
  - [x] Task 14.3. Use the number of views of the current reconstruction, and not `getViewCount()`, in `isFirstView()`,
    `processView()`, `lastViewId()`, and the conditions of both adjustments. `getViewCount()` stays the total of accepted views.
  - [x] Task 14.4. Public final class `PreviousReconstruction` with `getFirstViewId()`, `getViewCount()`, `getScale()`,
    `getMetricCameras()`, `getEuclideanCameras()`, `getPointIds()`, `getMetricPoints()` and `getEuclideanPoints()`, which read the
    storage when called and throw `IllegalStateException` after `reset()`. Add `List<PreviousReconstruction>
    getPreviousReconstructions()` to `BaseSparseReconstructor`, oldest first.
  - [x] Task 14.5. Getters without ids give the current reconstruction. Getters by view id or point id work for any
    reconstruction, with its own scale. `getPointsJointCovariance` uses the reconstruction of its points, and throws
    `IllegalArgumentException` if they belong to different ones. Update their Javadoc and that of the class.
  - [x] Task 14.6. Tests: AC3 with memory and file storage, restart from `onTrackingLost`, before the start, during a callback,
    after the end, with 0 and 1 views, twice in a row, with final adjustment enabled, in `KnownBaselineSparseReconstructor`
    with different scales, covariance of points of a previous one, and `reset()`. Add `PreviousReconstructionTest`.

### Group 4 — Documentation and final checks (Parallelizable: no — Task 16 checks the result of Task 15)

- [x] Task 15. Update the documentation with `/iru-update-docs` (target: antora; pages: `sfm/structure-from-motion.adoc`, `sfm/bundle-adjustment.adoc`, `whats-new.adoc`; content: workflow, configuration)
  - [x] Task 15.1. `structure-from-motion.adoc`: correct the sentences that say that a failure in any step ends the process;
    a Mermaid diagram of detection and recovery (reject, tracking lost, restart); the state diagram; the table of reasons
    (new ones, and initial cameras as a rejection in the sequence re-constructors); statistics; a table of the new settings
    with unit, default and valid values; reading previous reconstructions, with an example that restarts from
    `onTrackingLost`. Say that noise can give a pure rotation an angle above the minimum, so R8 reduces bad initial pairs but
    does not exclude them. Update the custom storage example with the new methods.
  - [x] Task 15.2. `bundle-adjustment.adoc`: discarding results that did not converge, both time budgets, and withdrawn views.
  - [x] Task 15.3. `whats-new.adoc` and `CHANGELOG.md`, under Unreleased: the additions, and the changes for existing users (a
    bad initial pair is a rejection, invalid baselines fail, and custom storages need two more methods).
  - [x] Task 15.4. `npm run build` in `docs` prints no `WARN` or `ERROR` line.
- [x] Task 16. Final checks — 5584 tests, 0 failures, 12 skipped; site BUILD SUCCESS; 0 quality findings; `CLAUDE.md` baselines updated with the approval of the user.
  - [x] Task 16.1. `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'` ends in
    `BUILD SUCCESS` with 0 failures, and coverage is not below the baseline of `CLAUDE.md`. Delegate it to `iru-gate-runner`.
  - [x] Task 16.2. `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` ends in `BUILD SUCCESS` (it also checks the Javadoc of
    private members).
  - [x] Task 16.3. 0 findings of Checkstyle (main and test), PMD, CPD and SpotBugs. Check by hand that methods are ordered from
    public to private.
  - [x] Task 16.4. Update the baselines of `CLAUDE.md` with the new number of tests and coverage.
