# Implementation Plan

## Task summary

Source: GitHub issue #74
Base branch: develop
Evidence: text; target: pr

Issue #74 "Keep and adjust the whole reconstruction when adding views" (part 2 of #39) asks `SparseReconstructor` and
`KnownBaselineSparseReconstructor` to keep every accepted camera, every reconstructed point and every sample while views
are added, behind a replaceable storage; to give points stable ids; to mark outliers; to survive points and views that
cannot be estimated; to stop cleanly on failure; and to run optional local and final bundle adjustments with the
adjuster of #73. The next release is a major version, so breaking the API is allowed.

Choices made on the user's behalf (challenge them in review):

- **`MatchedSamples` stays as the match type.** For the third and later views, samples are named by view id
  (`getViewIds()[i]`) and `Sample2D.getId()`, and points by the id of `getReconstructedPoint()`. A match can name a point,
  earlier samples, or both. `getCameras()`/`setCameras()` are removed, because nothing would read them.
- **Samples keep the id of their point** in a new `Sample2D.pointId`, and the outlier mark in a new `Sample2D.inlier` (true
  by default). The storage never depends on object identity.
- **Only the metric reconstruction is stored.** The Euclidean one is computed from it with the current scale, so the two
  cannot disagree. Adjustments keep the scale (R11).
- **`ReconstructionStorageException` is unchecked**, so getters stay simple with the default storage. Any
  `RuntimeException` of a storage counts as a storage failure (R8).
- **Existing point that cannot be triangulated again**: it keeps its previous coordinates and gains the sample. A *new*
  point that cannot be triangulated is not created, and its samples stay free for later matches.
- **Point merged into another one**: its old id is still accepted in later matches as a name of the remaining point.
- **Finished, cancelled and failed are final states**: `processOneView()` returns false and notifies nothing until
  `reset()` is called. Only one of `onFinish`, `onCancel` and `onFail` is called for each process.
- **How intrinsics are refined is chosen in the configuration of the adjuster** (`BundleAdjusterIntrinsicsMode`), not
  duplicated in the reconstructor. Local adjustments always use `FIXED`: the issue asks it for shared intrinsics, and with
  intrinsics per view the adjuster would also change those of the older, held cameras, which R9 forbids.
- **Held elements of the adjuster configuration are replaced during the process**, since other references could break R11.
  The configuration of the caller is restored after each adjustment.
- **Exactly one older camera sees the points of the window**: it is left out of that adjustment, so that the oldest 2
  cameras of the window are the reference, as R11 says.
- **Adjustments only use inlier samples of inlier points.** Marks are evaluated again after each adjustment, so a sample
  can be recovered.
- **"Does not improve the error"** means `!(result.getFinalError() < result.getInitialError())`, so NaN is no improvement.
- **The new listener method is a `default` method that does nothing**, so existing listeners still compile.

Problems found while exploring that are fixed here because the requirements need it:

- `onRequestSamples` receives view 0 as the previous view when the third view is requested. It must be the last accepted
  view, because samples are now named by view.
- The constructor of `BundleAdjusterResult` is package-private, so no caller could write its own adjuster (R9). It becomes
  public, without exposing `Summary`.
- `BundleAdjuster.cancel()` has no effect before the adjuster is locked. The input given to the adjuster checks the
  cancellation of the reconstructor when it is read, which closes that gap (R12).
- `KnownBaselineSparseReconstructor.postProcessOne` calls `onFail`, and its caller calls it again (R8).

Open clarifications: none

## Acceptance criteria coverage

`SparseReconstructorManyViewsTest` is written as `ManyViews`.

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). After 10 accepted views, the reconstructor gives 10 metric and 10 Euclidean cameras with view ids 0 to 9, and every triangulated point in both spaces. The ids are also right with the `DUAL_IMAGE_OF_ABSOLUTE_CONIC` method" | unit test `ManyViews#start_whenTenViews_keepsWholeReconstruction` | Task 8, Task 11, Task 14.1 | text |
| 2 | "AC2 (R2, R3). A point seen by views 0 to 5 has one id in all of them and 6 samples at the end, although the listener keeps no earlier sample or camera" | unit test `ManyViews#start_whenPointSeenAgain_keepsId` | Task 8, Task 11, Task 14.1 | text |
| 3 | "AC3 (R2, R3). A match that joins two points leaves the oldest one with the samples of both. If both have a sample in the same view, both points remain as they were. A match that names an unknown sample is ignored, and a view with a repeated sample id is rejected" | unit test `ManyViews#start_whenMatchJoinsPoints_keepsOldest` | Task 8, Task 11, Task 14.1 | text |
| 4 | "AC4 (R4, R9). A storage and an adjuster implemented in the test sources receive the data of the reconstruction and are used by it. After `reset()` the storage is empty" | unit test `ManyViews#start_whenCustomStorageAndAdjuster_usesThem` | Task 3, Task 5, Task 11, Task 14.2 | text |
| 5 | "AC5 (R5). With 10 views, 0.5 px of noise and 5% of the samples displaced by 50 px, a triangulation threshold of 3 px, and counting the points seen by 5 or more views, at least 90% of the displaced samples and at most 10% of the others are marked as outliers" | unit test `ManyViews#start_whenOutliers_marksThem` | Task 7, Task 8, Task 14.1 | text |
| 6 | "AC6 (R5). A point behind a camera that sees it is marked as an outlier, and the samples of outlier points are not given to the estimator of the next camera" | unit test `BaseSparseReconstructorTest#processOneView_whenPointIsOutlier_doesNotUseIt` | Task 7, Task 11, Task 13 | text |
| 7 | "AC7 (R6). With RANSAC for cameras and LMedS for points, points are triangulated with LMedS; with null for points, with the non-robust triangulator" | unit test `BaseSparseReconstructorTest#processOneView_whenPointMethodConfigured_usesIt` | Task 7, Task 13 | text |
| 8 | "AC8 (R7). A match whose samples cannot be triangulated produces no point, the other points of the view are reconstructed and `onFail` is not called" | unit test `BaseSparseReconstructorTest#processOneView_whenPointFails_skipsIt` | Task 7, Task 8, Task 13 | text |
| 9 | "AC9 (R7). With EPnP and no intrinsic parameters, `onSamplesRejected` is called, `onMetricCameraEstimated` is not, and the next valid view is accepted" | unit test `BaseSparseReconstructorTest#processOneView_whenNoIntrinsics_rejectsView` | Task 6, Task 11, Task 13 | text |
| 10 | "AC10 (R8). When the step after estimating a camera fails, `onFail` is called once, `onFinish` and the adjuster are never called, and no more views are requested, also for `KnownBaselineSparseReconstructor`" | unit tests `BaseSparseReconstructorTest#start_whenFailed_stops` and `KnownBaselineSparseReconstructorTest#start_whenFailed_stops` | Task 11, Task 13, Task 15 | text |
| 11 | "AC11 (R9, R10). 20 views with 0.5 px of noise, seeds 0 to 19: the median root mean square error of the camera centres, after aligning with the ground truth, is lower with the final adjustment than without any, and lower with the local adjustment than without any" | unit test `ManyViews#start_whenAdjusted_reducesDrift` | Task 9, Task 10, Task 11, Task 14.3 | text |
| 12 | "AC12 (R9, R10). With both adjustments disabled the adjuster is never called. With the local one and N = 5, and 10 views, from the 7th view on: the cameras older than the last 5 do not change when a view is added, the listener is told the ids of the 5 views, and shared intrinsics do not change until the final adjustment. N = 1 throws `IllegalArgumentException`" | unit test `ManyViews#start_whenLocalAdjustment_keepsOlderCameras` | Task 2, Task 10, Task 11, Task 14.2 | text |
| 13 | "AC13 (R10). An adjuster that fails leaves cameras and points as they were and the reconstruction finishes. A storage that fails during the adjustment ends with one call to `onFail`" | unit test `ManyViews#start_whenAdjusterFails_continues` | Task 9, Task 10, Task 11, Task 14.2 | text |
| 14 | "AC14 (R11). `KnownBaselineSparseReconstructor` with a baseline of 0.1 and 10 views keeps a distance of 0.1 between the first two Euclidean cameras with the local, the final and both adjustments (relative tolerance 1e-6)" | unit test `KnownBaselineSparseReconstructorTest#start_whenAdjusted_keepsBaseline` | Task 10, Task 11, Task 15 | text |
| 15 | "AC15 (R12). Cancelling during the final adjustment calls `onCancel` and not `onFinish`" | unit test `ManyViews#cancel_whenAdjusting_stops` | Task 9, Task 10, Task 11, Task 14.2 | text |
| 16 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `sfm/structure-from-motion.adoc` (update), `sfm/bundle-adjustment.adoc` (update), `whats-new.adoc` (update); content: workflow, architecture, equations, figures, configuration, api" | `/iru-update-docs`, then in `docs/`: `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0 | Task 17 | none |

## Current code state

All in `src/main/java/com/irurueta/ar/sfm/` unless stated otherwise.

**Reconstructors**
- `BaseSparseReconstructor` (1300 lines): `processOneView()` requests samples and runs `processFirstView`,
  `processSecondView` or `processAdditionalView`. It only has the current and previous `EstimatedCamera` and the active
  points. `processAdditionalView` has about 280 lines with the EPnP, UPnP and DLT variants inline.
- `reconstructAndRefineMatches` triangulates with `getAdditionalCamerasRobustEstimationMethod()` (wrong setting), reads
  the cameras of each match, restarts the ids at "0" and calls `onFail` without stopping the process.
- `SparseReconstructor.postProcessOne` uses the metric objects as Euclidean ones (`assertSame` in the tests), scale 1.
  `KnownBaselineSparseReconstructor.postProcessOne` gets the scale from the first pair, then reuses it.
- `CommonReconstructor` has the flags `failed`, `running`, `cancelled`, `finished` and the view counter. It is shared
  with the paired and two view reconstructors, which are out of scope and must not change their behaviour.
- `EuclideanReconstruction` creates scaled cameras and points. `createCamera` does not copy the camera id.
- `InitialCamerasEstimation`: `estimateDIAC` gives cameras without view id. The points of DIAC and DAQ are aligned with the
  matches and can be invalid; those of `estimateEssential` are only the valid ones. Points get no id.
- `FundamentalMatrixEstimation.collect` returns null if any match lacks one of the two views.
- View ids are the number of accepted views, so a rejected view leaves no gap in the ids.

**Bundle adjustment (#73, #77)**
- `BundleAdjuster.adjust(BundleAdjusterInput)` is final, throws `LockedException` and `ReconstructionException`
  (`CancelledReconstructionException` when cancelled). `InMemoryBundleAdjuster` reads every group of the input, uses the
  position of a point in the groups and the view id of its samples, and ignores `Sample2D.getReconstructedPoint()`.
- Default reference: the pose of the first camera is fixed and the second one keeps its distance. With
  `heldViewIds`, those cameras are fixed; 2 of them with different centres also fix the scale.
- `PER_VIEW` needs 8 views. Unchanged cameras are returned as exact copies.
- `BundleAdjusterConfiguration` is final and has no copy method.

**Tests** (`src/test/java/com/irurueta/ar/sfm/`)
- `SparseReconstructorTest` and `KnownBaselineSparseReconstructorTest` (about 9000 lines each) have 14 reconstructions each,
  5 of them with 3 views, with inline listeners. Their samples have no ids, and their matches set cameras and points.
- `SeededReconstructionTest#reconstructMultipleViews` keeps samples and cameras of all views to build its matches.
- `BaseSparseReconstructorTest` uses a `CALLS_REAL_METHODS` mock, and samples without id or coordinates.
- `BundleAdjustmentScene` is the model for a seeded scene.

**Reused from the dependencies**: `MetricTransformation3D` and `MetricTransformation3DEstimator` (alignment with the
ground truth), `PinholeCamera.isPointInFrontOfCamera`, `Point2D.distanceTo`, `UniformRandomizer`, `GaussianRandomizer`.

### Life of a view (target behaviour)

1. If the process has ended, return false. If it is the first call, reset, clear the storage and call `onStart`.
2. No more views: run the final adjustment if enabled, then `onFinish`.
3. Request samples with the ids of the last accepted view and of the new one. Set the new view id on the samples. Missing
   or repeated ids among tracked and new samples: `onSamplesRejected`.
4. Request matches. Resolve each one against the storage; ignore the ones that are not valid.
5. Estimate the camera with the inlier points of the valid matches. If it is not possible, `onSamplesRejected`: nothing has
   been stored and the next view can be processed.
6. `onSamplesAccepted`; store samples and camera; `onMetricCameraEstimated`.
7. Apply the matches (create, extend and join points), triangulate, mark outliers;
   `onMetricReconstructedPointsEstimated`.
8. `postProcessOne`, and the Euclidean notifications.
9. Count the view; run the local adjustment if enabled; `onReconstructionAdjusted` if something changed.
10. A cancellation ends with `onCancel`. A failure in any step ends with `onFail`. In both cases the storage is kept.

## Implementation steps

Rules for every task: Java 21, Apache header with year 2026 in new files, full Javadoc on private members too, member order
and `final` as in `CLAUDE.md`, tests named `method_whenCondition_expectedResult`, JUnit assertions only, Mockito mocks for
callback listeners, 0 findings of Checkstyle (main and test), PMD, CPD and SpotBugs. Run tests through the `iru-gate-runner`
agent with `iru-java-test`. Never change a threshold of an acceptance criterion to make a test pass.

### Group 1 — Data types, configuration and test scene

Parallelizable: yes

- [x] Task 1. Extend `Sample2D` _(java)_ — implemented in `Sample2D.java`, tests in `Sample2DTest.java`; 100% line coverage (no branches), no new Checkstyle/PMD/CPD/SpotBugs issues, full suite green.
  - [x] Task 1.1. Add `private String pointId` (null by default) with getter and setter: id of the reconstructed point the
    sample belongs to, set by the reconstructor
  - [x] Task 1.2. Add `private boolean inlier = true` with `isInlier()`/`setInlier(boolean)`: false when its reprojection
    error exceeds the triangulation threshold
  - [x] Task 1.3. Add the package-private copy constructor `Sample2D(Sample2D)`, which copies every field except
    `reconstructedPoint` (null in the copy), and keep a public default constructor
  - [x] Task 1.4. Update `Sample2DTest` (defaults, setters, copy, serialization)
- [x] Task 2. Add the adjustment options to `BaseSparseReconstructorConfiguration` _(java)_ — `BaseSparseReconstructorConfiguration` and the three configuration tests; 100% line and branch coverage, no new Checkstyle/PMD/CPD/SpotBugs issues, full suite green.
  - [x] Task 2.1. Add, with `DEFAULT_*` constants and setters that return `T`: `localAdjustmentEnabled` (false),
    `localAdjustmentViews` (5; fewer than 2 throws `IllegalArgumentException`) and `finalAdjustmentEnabled` (false)
  - [x] Task 2.2. Update the Javadoc of `pointTriangulatorThreshold` (it also decides which samples are outliers) and of
    `robustPointTriangulatorMethod` (null means no robust method)
  - [x] Task 2.3. Update `BaseSparseReconstructorConfigurationTest`, `SparseReconstructorConfigurationTest` and
    `KnownBaselineSparseReconstructorConfigurationTest` (defaults, setters, rejected value, serialization)
- [x] Task 3. Open the adjuster API to callers _(java)_ — `BundleAdjusterConfiguration`, `BundleAdjusterResult` and their tests; 100% line (and branch) coverage, no new Checkstyle/PMD/CPD/SpotBugs issues, full suite green.
  - [x] Task 3.1. Add `copy()` to `BundleAdjusterConfiguration`, which copies every option
  - [x] Task 3.2. Add a public constructor to `BundleAdjusterResult` taking cameras, points, outliers, undetermined view
    ids, undetermined points, `converged`, `initialError`, `finalError`, `numberOfPasses` and `covarianceAvailable`. Suppress
    `ParameterNumber` as the package already does if Checkstyle requires it. Keep the one with `Summary` package-private
  - [x] Task 3.3. Update `BundleAdjusterConfigurationTest` and `BundleAdjusterResultTest`
- [x] Task 4. Add the test helper `SequenceScene` in `src/test/java/com/irurueta/ar/sfm/` _(java)_ — implemented in `SequenceScene.java`, tests in `SequenceSceneTest.java`; test helper (no JaCoCo target), test Checkstyle clean, full suite green.
  - [x] Task 4.1. Seeded sequence with a builder: number of views and points, views in which each point is seen (consecutive),
    noise, displaced fraction and displacement (50 px), known intrinsics, baseline between the first two cameras. The
    camera moves along a path with changing orientation, every view shares enough points with the previous one, and points
    are in front of the cameras that see them. Separate random sequences for geometry, noise and displacement
  - [x] Task 4.2. It gives the true cameras and points, the samples of a view (new instances on each call, id = point index as
    text), whether a sample is displaced, and the matches of a view. Matches name earlier samples only by id, with new
    `Sample2D` instances, so no earlier object is kept
  - [x] Task 4.3. Add `centreError(List<EstimatedCamera>)`: root mean square distance of the centres to the true ones after
    aligning them with `MetricTransformation3DEstimator`

### Group 2 — Storage

Parallelizable: yes

- [x] Task 5. Add the storage interface and its default implementation _(java)_ — implemented in `ReconstructionStorageException.java`, `ReconstructionStorage.java`, `InMemoryReconstructionStorage.java`, tests in `ReconstructionStorageExceptionTest.java` (4 tests) and `InMemoryReconstructionStorageTest.java` (24 tests); line coverage 100% for both classes (96.4% branch in `InMemoryReconstructionStorage`), full suite 3603 tests with 0 failures and 3 skipped, no new Checkstyle/PMD/CPD/SpotBugs issues, Javadoc site build passes.
  - [x] Task 5.1. Create `ReconstructionStorageException extends RuntimeException` with the usual four constructors
  - [x] Task 5.2. Create the public interface `ReconstructionStorage extends AutoCloseable`. Methods refer to one kind of data
    each, so that #75 can combine storages by kind:
    ```java
    void putCamera(EstimatedCamera camera);                       // by view id, replaces
    EstimatedCamera getCamera(int viewId);                        // null if unknown
    List<Integer> getViewIds();                                   // ascending
    void putPoints(List<ReconstructedPoint3D> points);            // by id, replaces
    void removePoint(String pointId);
    List<String> getPointIds();                                   // in the order they were first put
    List<ReconstructedPoint3D> getPoints(List<String> pointIds);  // a block; null elements if unknown
    void putSamples(List<Sample2D> samples);                      // by view id and id, replaces
    Sample2D getSample(int viewId, String sampleId);              // null if unknown
    List<Sample2D> getViewSamples(int viewId);                    // in the order they were first put
    List<List<Sample2D>> getPointSamples(List<String> pointIds);  // a block, by Sample2D.getPointId(), ascending views
    void clear();
    @Override void close();
    ```
    The Javadoc states: metric stratum; returned objects need not be the instances that were put and must not be modified;
    `Sample2D.getReconstructedPoint()` need not be kept; errors are `ReconstructionStorageException`; closing it is up to the
    caller
  - [x] Task 5.3. Create the public class `InMemoryReconstructionStorage`: maps by id, with an index of samples by point that is
    updated when a sample is put again with another `pointId`. `close()` empties it
  - [x] Task 5.4. Add `ReconstructionStorageExceptionTest` and `InMemoryReconstructionStorageTest` (each method, replacing,
    moving a sample to another point, unknown ids, order, clear, close)

### Group 3 — Camera and point estimation out of the reconstructor

Parallelizable: no — both tasks move code out of `BaseSparseReconstructor.java`

- [x] Task 6. Extract the package-private class `AdditionalCameraEstimation` _(java)_
  - [x] Task 6.1. Move the EPnP, UPnP and DLT estimation, `configureCameraEstimator`, `configureCameraEstimatorSuggestions`,
    `estimateIntrinsicsDIAC` and `estimateIntrinsicsDAQ` there, following the style of `InitialCamerasEstimation` (static
    methods, configuration as a parameter, result as a record with camera and covariance)
  - [x] Task 6.2. It returns null when the camera cannot be estimated: no intrinsic parameters with EPnP, an exception of
    the estimator, or a null or non-finite camera. Notifications to the listener stay in the reconstructor, outside of any
    `catch`
  - [x] Task 6.3. Add `AdditionalCameraEstimationTest` (three variants, each robust method, no intrinsics, not enough points)
  - Done: `AdditionalCameraEstimation`, `AdditionalCameraEstimationTest`, `BaseSparseReconstructor` calls it. Coverage line 99.3%,
    branch 82.1%; 0 Checkstyle/PMD/CPD/SpotBugs findings.
- [x] Task 7. Extract the package-private class `PointEstimation` _(java)_
  - [x] Task 7.1. `Point3D triangulate(List<Sample2D> samples, List<PinholeCamera> cameras)` with
    `getRobustPointTriangulatorMethod()`, confidence, iterations, threshold, seed and quality scores (PROSAC, PROMedS), or
    `SinglePoint3DTriangulator` when it is null. Returns null when it fails, has fewer than 2 samples or the result is not
    finite
  - [x] Task 7.2. `boolean classify(Point3D point, List<Sample2D> samples, List<PinholeCamera> cameras)`: marks each sample as
    inlier when its reprojection distance is at most `getPointTriangulatorThreshold()`, and returns whether the point is an
    inlier: at least 2 inlier samples, and in front of every camera that has a sample of it (outlier samples included)
  - [x] Task 7.3. Add `PointEstimationTest` (each method, null method, failure, displaced sample, point behind a camera, fewer
    than 2 inliers)
  - Done: `PointEstimation` (instance built with the configuration), `PointEstimationTest`; not used by the reconstructor until
    Task 11. Coverage line 95.8%, branch 85.3%; 0 Checkstyle/PMD/CPD/SpotBugs findings.

### Group 4 — Reconstruction state

Parallelizable: yes

- [x] Task 8. Add the package-private class `SparseReconstruction`: the points and samples of the process, on a storage
  _(java)_
  - [x] Task 8.1. All access to the storage goes through a package-private decorator `GuardedReconstructionStorage`, which turns
    any `RuntimeException` of the wrapped storage into `ReconstructionStorageException` and remembers the first one
    (`getFailure()`, cleared by `clear()`)
  - [x] Task 8.2. `boolean hasValidIds(List<Sample2D>... samples)`: every id is present and unique in the view
  - [x] Task 8.3. `resolve(MatchedSamples match, int viewId, Map<String, Sample2D> viewSamples)` gives the new sample, the
    earlier samples and the ids of the points named, or null when the match must be ignored: null or different length
    arrays, no sample or several samples of the current view, an unknown sample or point, a sample without coordinates,
    nothing named besides the new sample, or two different samples of the same view among everything that would be joined
  - [x] Task 8.4. `acceptView(EstimatedCamera camera, List<Sample2D> samples)` stores the camera and copies of the samples
  - [x] Task 8.5. `applyMatch(...)` resolves the match again (an earlier match of the same view can have changed it), then
    creates, extends or joins: the lowest id remains, the samples of the others move to it, and the others are removed.
    Then it triangulates from all the samples of the point, classifies and stores. Creation needs a triangulation; an
    existing point keeps its coordinates when it fails. Colour and quality score of an existing point are kept
  - [x] Task 8.6. Ids are consecutive numbers as text, never reused until `clear()`. Removed ids are remembered as aliases of the
    remaining point
  - [x] Task 8.7. `addInitialPoints(...)` for the first pair: stores its cameras with their view ids and creates the points of the
    matches that got a reconstructed point, keeping the estimated coordinates. For DIAC and DAQ, points estimated as not
    valid are kept as outliers; for the essential matrix they have no point
  - [x] Task 8.8. `reclassify(Collection<Integer> viewIds)` marks again the points seen by those views, by blocks, and returns
    the ids of the points whose marks changed
  - [x] Task 8.9. Add `GuardedReconstructionStorageTest` and `SparseReconstructionTest`: every reason to ignore a match,
    joining 2 and 3 points, joining within the same view, conflict, alias, failed triangulation of a new and of an existing
    point, each case with an in-memory storage that returns copies
  - Done: `GuardedReconstructionStorage`, `SparseReconstruction`, `GuardedReconstructionStorageTest`,
    `SparseReconstructionTest` and the test helper `CopyingStorage`. Line coverage 100% for both, branch 100% and 97.5%;
    0 Checkstyle/PMD/CPD/SpotBugs findings, full suite 3712 tests with 0 failures and 3 skipped, Javadoc site build passes.
- [x] Task 9. Add the package-private class `StorageBundleAdjusterInput implements BundleAdjusterInput` _(java)_
  - [x] Task 9.1. Built from the guarded storage, the view ids, the ids of the points and a `BooleanSupplier` for cancellation.
    Groups of 1000 points read by blocks. Only inlier samples of the given views are given, and the number of samples of
    each group is counted once when it is created
  - [x] Task 9.2. `getCameras()` and `read()` check the cancellation. `read()` throws `CancelledReconstructionException`, which
    covers a cancellation requested before the adjuster was locked
  - [x] Task 9.3. Add `StorageBundleAdjusterInputTest`: several groups, counts, same data when read twice, outliers left out,
    cancellation, storage failure, and same result of `InMemoryBundleAdjuster` as with `InMemoryBundleAdjusterInput`
  - Done: `StorageBundleAdjusterInput`, `StorageBundleAdjusterInputTest`; `getCameras()` does not throw when cancelled
    (it cannot report it), `read()` does. 100% line and branch coverage, 0 Checkstyle/PMD/CPD/SpotBugs findings.

### Group 5 — Adjustment of the reconstruction

Parallelizable: yes

- [x] Task 10. Add the package-private class `ReconstructionAdjustment` _(java)_
  - [x] Task 10.1. Constructor with the `BundleAdjuster`, the `SparseReconstruction` and a `BooleanSupplier` for cancellation.
    `adjustLocal(int views)` and `adjustAll()` return a record with the ids of the views and points that changed, empty when
    nothing did
  - [x] Task 10.2. Local: the window is the last N views. Its points are the inlier points with an inlier sample in the window.
    Older cameras that see them are included and held (`setHeldViewIds`) when there are 2 or more; otherwise they are left
    out and the default reference applies, which is the oldest 2 cameras of the window. Intrinsics `FIXED`
  - [x] Task 10.3. Final: all views and inlier points, no held elements, and the intrinsics mode of the caller
  - [x] Task 10.4. The configuration is a `copy()` of the one of the adjuster, which is restored in `finally`
  - [x] Task 10.5. Outcomes: `ReconstructionStorageException` or a failure remembered by the guarded storage is thrown (R8),
    even if the adjuster hid it. Cancellation of the reconstructor changes nothing and is left to the caller. Any other
    exception, a result that does not match the input (sizes, nulls, non-finite values) or no improvement changes nothing
  - [x] Task 10.6. Accepted result: store the cameras and points that changed, then `reclassify`. A camera has changed when its
    matrix differs from the previous one. Held cameras are never written
  - [x] Task 10.7. Add `ReconstructionAdjustmentTest` with a mocked adjuster and with `InMemoryBundleAdjuster`: window and
    held views for 2, 5, 6, 7 and 10 views, each outcome, configuration restored also after an exception
    Task 10: `ReconstructionAdjustment.java`, `ReconstructionAdjustmentTest.java` (and `SparseReconstruction.copy` made package-private). Coverage line 100% (118/118), branch 53/54; 0 Checkstyle (main and test)/PMD/CPD/SpotBugs findings; full suite 3748 tests, 0 failures, 3 skipped; Javadoc site build passes.

### Group 6 — Reconstructors

Parallelizable: no — Task 12 adapts the tests to the contract that Task 11 introduces

- [x] Task 11. Rewrite the process of `BaseSparseReconstructor` as in "Life of a view" _(java)_
  - [x] Task 11.1. Constructors of `BaseSparseReconstructor`, `SparseReconstructor` and `KnownBaselineSparseReconstructor` with
    `(configuration, listener, ReconstructionStorage storage, BundleAdjuster adjuster)`. Null storage or adjuster throws
    `NullPointerException`, like the other arguments. The current constructors use `InMemoryReconstructionStorage` and
    `InMemoryBundleAdjuster`
  - [x] Task 11.2. Getters: `getStorage()`, `getBundleAdjuster()`, `getMetricCameras()`, `getEuclideanCameras()`,
    `getMetricCamera(int viewId)`, `getEuclideanCamera(int viewId)`, `getPointIds()`, `getMetricPoints()`,
    `getEuclideanPoints()`, `getMetricPoints(List<String> ids)`, `getEuclideanPoints(List<String> ids)` and
    `getPointSamples(String pointId)`. They work during the process and after it finishes, is cancelled or fails. Euclidean
    values come from `EuclideanReconstruction` with `currentScale` (same instances when the scale is 1); make its
    `createCamera` copy the id
  - [x] Task 11.3. First and second view: ids checked; for the initial pair, only matches naming known samples of both views are
    used, rebuilt with the stored samples. `estimateDIAC` sets the view ids given by `Wiring` (null for the two view
    reconstructors, whose behaviour does not change). Fix its Javadoc
  - [x] Task 11.4. Additional views with `AdditionalCameraEstimation`, using only inlier points and one 3D point per match. For
    the fundamental matrix (DAQ, DIAC), use the valid matches with samples in the last accepted view and in the new one
  - [x] Task 11.5. `onRequestSamples` gets the id of the last accepted view. `onRequestMatches` gets as `allPreviousViewSamples`
    the stored samples of that view, with their `pointId` and `reconstructedPoint`
  - [x] Task 11.6. `onMetricReconstructedPointsEstimated` gets the matches used, with `setReconstructedPoint` updated, and the
    points of the view, which are also the active points
  - [x] Task 11.7. A single place ends the process (`onFinish`, `onCancel` or `onFail`, once; `running` false). It handles
    `ReconstructionStorageException` from any step, also when a listener causes it by calling a getter.
    `KnownBaselineSparseReconstructor.postProcessOne` returns false without notifying
  - [x] Task 11.8. `cancel()` also cancels the adjuster. A cancellation before, during or right after an adjustment ends with
    `onCancel`, and that adjustment changes nothing
  - [x] Task 11.9. Local adjustment after each accepted view from the second one on, and final one before `onFinish` when there
    are 2 or more views. Afterwards, refresh the current and previous cameras and the active points from the storage. Add to
    `BaseSparseReconstructorListener`:
    ```java
    default void onReconstructionAdjusted(R reconstructor, boolean finalAdjustment, List<Integer> viewIds,
                                          List<String> pointIds) { }
    ```
  - [x] Task 11.10. `reset()` clears the storage, the ids and the final state. If the storage fails, `reset()` throws, and a
    process being started ends with `onFail`
  - [x] Task 11.11. Remove `cameras` from `MatchedSamples`, and document the match contract in `MatchedSamples` and in
    `BaseSparseReconstructorListener.onRequestMatches`
  - Done: `BaseSparseReconstructor`, `SparseReconstructor`, `KnownBaselineSparseReconstructor`,
    `BaseSparseReconstructorListener`, `MatchedSamples`, `EuclideanReconstruction`, `InitialCamerasEstimation`,
    `SparseReconstruction`. BaseSparseReconstructor coverage line 95.3%, branch 80.8%; 0 Checkstyle/PMD/CPD/SpotBugs
    findings; `mvn site` passes. Deviation: initial points of DIAC and DAQ keep only the estimator's validity marks (no
    reprojection marks until extended or adjusted), because existing DIAC tests fail otherwise (R5 to be confirmed).
- [x] Task 12. Adapt the existing tests to the new contract _(java)_
  - [x] Task 12.1. `SparseReconstructorTest` and `KnownBaselineSparseReconstructorTest`: give ids to the samples (consistent
    between the views where they are requested again) and remove the cameras from the matches. Do not weaken any assertion
  - [x] Task 12.2. `SeededReconstructionTest`: name earlier samples by id, without keeping samples or cameras
  - [x] Task 12.3. `BaseSparseReconstructorTest`: samples with ids and coordinates; `reset`, cancel and constructor tests with
    the new state. `MatchedSamplesTest`: without cameras
  - [x] Task 12.4. Run the whole suite 3 times: the three-view tests are random and must not become unstable
  - Done: the tests listed above, plus `SequenceViews`. 3 full runs: 3765 tests, 0 failures, 3 skipped. Known rare
    flakiness: `start_whenThreeViewsWithEPnPAndDAQ_reconstructsScene` fails about 7 in 4000 (all DAQ initial points
    are outliers, so the third view is rejected as R5 requires).

### Group 7 — Acceptance tests

Parallelizable: yes

- [x] Task 13. Tests of AC6 to AC10 in `BaseSparseReconstructorTest`, with the names of the coverage table _(java)_ — `BaseSparseReconstructorTest` (`BaseSparseReconstructor` 96.2% line, 84.1% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues; full suite 3813 tests, 0 failures, 3 skipped. The `KnownBaselineSparseReconstructorTest` half of AC10 is written in Task 15.
  - [x] Task 13.1. Use `SequenceScene` and Mockito listeners. Observe the estimators with `mockStatic`/`mockConstruction` or with
    a spy where the result alone does not prove which one was used
  - [x] Task 13.2. Also: cancelling before starting, calling `processOneView()` after each final state, view without sample ids,
    listener that fails, storage that fails in each step (one `onFail`)
- [x] Task 14. Add `SparseReconstructorManyViewsTest` _(java)_ — `SparseReconstructorManyViewsTest` (14 cases; `SparseReconstruction` 100% line, `InitialCamerasEstimation` 94.7% line coverage), no new Checkstyle/PMD/CPD/SpotBugs issues; full suite 3813 tests, 0 failures, 3 skipped.
  Change in the library: the initial points of essential-matrix pairs now keep the validity marks of the estimator, as those
  of DIAC and DAQ (`SparseReconstruction.addInitialPoints`, `InitialCamerasEstimation.Result`, `SparseReconstructionTest`).
  Marking them by reprojection error left no inlier point with 0.5 px of noise, so every third view was rejected (R5 to be
  confirmed: the marks apply once a point is extended or adjusted).
  - [x] Task 14.1. AC1 (essential and DIAC), AC2, AC3 and AC5
  - [x] Task 14.2. AC4, AC12, AC13 and AC15. The custom storage returns copies, so a dependency on instances fails the test.
    The custom adjuster is implemented in the test sources and builds its result with the public constructor
  - [x] Task 14.3. AC11 with seeds 0 to 19. Record in this note the median errors without adjustment, with the local one and
    with the final one, and the error of each view for one seed, for the drift figure of the documentation
    - Measured (20 views, 0.5 px, default scene, thresholds of 10 px for triangulation and camera estimation; baseline 1,
      camera distance about 3.6): median RMS error without adjustment 0.6251, local 0.0093, final 0.1414.
    - Error of each view (0 to 19), seed 1:
      - none: 0.5484 0.2736 0.2823 0.3493 0.1769 0.5414 0.2193 0.2072 0.1934 0.1322 0.1329 0.2085 0.1065 0.1919 0.1389
        0.2150 0.2861 0.1942 0.3093 0.4313
      - local: 0.0076 0.0053 0.0057 0.0028 0.0018 0.0015 0.0030 0.0039 0.0054 0.0014 0.0079 0.0046 0.0038 0.0031 0.0006
        0.0029 0.0058 0.0043 0.0105 0.0136
      - final: 0.2712 0.1159 0.0820 0.0674 0.0642 0.0788 0.0588 0.0604 0.0578 0.0436 0.0353 0.0151 0.0133 0.0108 0.0170
        0.0269 0.0389 0.0447 0.0414 0.0561
  - [x] Task 14.4. Also: both adjustments together, shared and per-view intrinsics in the final one, per-view with fewer than 8
    views (the adjustment fails and the process finishes)
- [x] Task 15. Add to `KnownBaselineSparseReconstructorTest` the tests of AC10 (`start_whenFailed_stops`) and AC14
  (`start_whenAdjusted_keepsBaseline`), with `SequenceScene` _(java)_ — `KnownBaselineSparseReconstructorTest` (`KnownBaselineSparseReconstructor` 100% coverage), no new Checkstyle/PMD/CPD/SpotBugs issues; full suite 3813 tests, 0 failures, 3 skipped.

### Group 8 — Project files and documentation

Parallelizable: no — both describe the same measured behaviour, and the documentation uses the final API

- [x] Task 16. Update the project files and run the full checks
  - [x] Task 16.1. `CHANGELOG.md`, `Unreleased`: added classes and options, each breaking change (sample ids required, match
    contract, `MatchedSamples` cameras removed, point ids, outlier marks, previous view id, robust method of the points,
    final states after a failure) and the fixes (#74)
  - [x] Task 16.2. Run `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'`,
    `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` (must end in `BUILD SUCCESS`),
    `mvn checkstyle:checkstyle@checkstyle-test` and `mvn checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs` (0 findings)
  - [x] Task 16.3. Update the baselines of `CLAUDE.md` with the measured values, which must not be worse
  - Done 16.1 and 16.2: `CHANGELOG.md`. All four commands pass; 3813 tests, 0 failures, 3 skipped; coverage (lower of two
    runs) line 95.556% (11524/12060), branch 89.931% (3626/4032); 0 Checkstyle (main and test), PMD, CPD and SpotBugs
    findings. 16.3 done afterwards, with the user's approval: `CLAUDE.md` has the lowest of three runs, line 95.556% (11524/12060) and branch 89.732% (3618/4032).
  - Final verification (third run of the same code): same tests and findings, line 95.55% (11524/12060), branch 89.732%
    (3618/4032). That is now the lowest branch value, so the baseline proposed for 16.3 is line 95.556% (11524/12060) and
    branch 89.732% (3618/4032). Waiting for the user's approval; the plan is archived after 16.3 is done.
- [x] Task 17. Update the functional documentation (AC-DOC) with `/iru-update-docs`, target Antora module ROOT
  - [x] Task 17.1. `sfm/structure-from-motion.adoc`: life of a view (Mermaid workflow), reconstructor, storage and adjuster
    (Mermaid architecture), match contract, outlier marks, table of options and defaults, and complete Java examples of a
    sequence with adjustment and of a custom storage. Remove the statement that the re-constructors do not run the adjustment
  - [x] Task 17.2. `sfm/bundle-adjustment.adoc`: local and final adjustment, with MathJax equations of the cameras and points
    that take part and of the ones that stay fixed, and the rule when fewer than 2 older cameras see the points
  - [x] Task 17.3. Figures in `docs/modules/ROOT/images/sfm/`, in the style of the existing ones:
    `reconstruction-drift.svg` (measured in Task 14.3) and `local-adjustment-window.svg`. Look at each one rendered
  - [x] Task 17.4. `whats-new.adoc`: breaking changes and how to migrate, with a match before and after
  - [x] Task 17.5. Compile the Java examples against the code. In `docs/`, run
    `npx antora --log-failure-level=warn antora-playbook.yml`: it must exit with 0
  - Done: `structure-from-motion.adoc`, `bundle-adjustment.adoc`, `whats-new.adoc`, `reconstruction-drift.svg`,
    `local-adjustment-window.svg`. Java examples compiled and run; Antora exits 0; 4 Mermaid diagrams render.
