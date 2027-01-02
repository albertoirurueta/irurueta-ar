# Report why a reconstruction fails or rejects a view

## Task summary

Today a caller cannot tell why a reconstruction failed or a view was rejected: `onFail` and `onSamplesRejected` carry no
reason, several steps drop the exception that caused the problem, and the paired-views and two-views reconstructors keep
looping after a failure. This work gives every failure and rejection a reason and a cause, delivers the result of every
bundle adjustment, and makes a failure terminal in all reconstructors. It adds no new check, threshold or retry (#104).

Source: GitHub issue #103
Base branch: develop
Evidence: text; target: pr

Decided by the user (issue #103, "Decisions"):

- `getFailureCause()` keeps returning `RuntimeException`; checked causes are wrapped in a new unchecked exception.
- New default listener methods carry the reason and the cause, and the reconstructors also have getters.
- A specific reason per existing path.
- The two-views reconstructor starts calling `onSamplesRejected` for too few samples or matches.

Choices made, open to change during review:

- **Names.** Enum `ReconstructionFailureReason`; exception `ReconstructionStepException` (`FailedReconstructionException`
  and a nested `UncheckedReconstructionException` already exist, so those names would be confusing).
- **New listener methods are overloads** of `onFail`, `onSamplesRejected` and `onReconstructionAdjustmentFailed` with the
  reason and/or cause at the end, plus the new `onReconstructionAdjustmentResult`. The reconstructor calls the existing
  method first and then the overload. The overloads do nothing by default: they do not call the existing method.
- **`hasFailed()`, not `isFailed()`.** AC5 names `isFailed()`, which does not exist. The existing `hasFailed()` is used.
- **Additional view with too few usable matches** is rejected with `NOT_ENOUGH_MATCHES`. Any other reason for not having
  its camera (fundamental matrix, intrinsic parameters or camera estimation) gives `ADDITIONAL_CAMERA_ESTIMATION_FAILED`,
  as the issue says, with the original cause.
- **Matches that cannot be used** (`FundamentalMatrixEstimation.collect...` returns null) give `INVALID_SAMPLES_OR_MATCHES`.
- **General and planar estimation both fail**: the cause is that of the general one, with the planar one as a suppressed
  exception. If only one has a cause, that one is used.
- **`INVALID_SCALE_OR_BASELINE` only classifies an existing failure**: it is used when post-processing already fails and
  the scale is not a finite positive number. Invalid scales that are accepted today stay accepted (#104 changes that).
- **Paired views**: a failure to transform a pair to the reference frame or to the Euclidean stratum is
  `POST_PROCESSING_FAILED`, the equivalent of `postProcessOne` in the other reconstructors.
- **Ids of a rejected pair**: `onSamplesRejected` of the paired reconstructor gives today the ids of the last accepted
  pair (0 and 0 at first) instead of those of the rejected one, and existing tests fix that. It is left as it is (R6), and
  the new overload gives the ids of the rejected pair.
- **Finish and cancel of the paired-views and two-views reconstructors do not change**; only failures become terminal. An
  exception thrown by `onFinish`, `onCancel` or `onFail` itself is propagated, as in the sequential reconstructors, so
  that the process never ends with two notifications.
- **Reentrant calls**: `processOneViewPair()` and `processOneView()` called from a listener callback return true and do
  nothing, as in the sequential reconstructors. Otherwise a nested failure would be followed by more callbacks.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). in `SparseReconstructorTest`, a second view for which initial cameras cannot be estimated ends with `onFail`, and both the new listener method and the getter give "initial cameras estimation failed"; a listener that throws `IllegalStateException` in `onRequestMatches` gives "listener exception"; a storage that throws `ReconstructionStorageException` gives "storage exception". In `PairedViewsSparseReconstructorTest`, a pair without intrinsic parameters gives "missing intrinsic parameters". In `KnownBaselineSparseReconstructorTest`, a post-processing that returns false gives "post-processing failed" or "scale or baseline invalid", whichever the step sets. After `reset()` the getter returns null." | unit tests in those classes | Task 1, Task 5, Task 6.5, Task 7.4 | text |
| 2 | "AC2 (R2). in `SparseReconstructorTest`, `PairedViewsSparseReconstructorTest` and `TwoViewsSparseReconstructorTest`: a view with 3 samples is rejected with "not enough samples"; a view with 5 matches against the previous one is rejected with "not enough matches"; 20 matches that fit no fundamental matrix are rejected with "fundamental matrix estimation failed". In `SparseReconstructorTest`, a view with a duplicated sample id is rejected with "invalid samples or matches", and an additional view whose camera cannot be estimated with "additional camera estimation failed"." | unit tests in those classes | Task 3, Task 6.5, Task 7.4, Task 8.4 | text |
| 3 | "AC3 (R3). in the listener-exception case of AC1 `getFailureCause()` returns the same `IllegalStateException` instance; when the fundamental matrix estimator throws a checked exception (a mock throwing `RobustEstimatorException`), the cause received with the rejection is the new unchecked exception and its `getCause()` is that `RobustEstimatorException`; for a rejection without exception (3 samples) the cause is null." | unit tests | Task 1, Task 3, Task 6.5 | text |
| 4 | "AC4 (R4). in `SparseReconstructorTest` with local adjustment enabled, 6 accepted views and an adjuster spy, the listener receives as many `BundleAdjusterResult` as calls the spy counts, each with finite initial and final errors, including the adjustments that changed nothing; with an adjuster mock that throws, the failed-adjustment callback receives that exception." | unit tests | Task 4, Task 6.5 | text |
| 5 | "AC5 (R5). in `PairedViewsSparseReconstructorTest` and `TwoViewsSparseReconstructorTest`, when initial cameras fail `start()` returns, `onFail` is called exactly once, `onFinish` and `onCancel` are never called, `isFailed()` is true, `isRunning()` is false and a further call to process a view returns false; after `reset()` processing is possible again." | unit tests (with `hasFailed()`) | Task 7.4, Task 8.4 | text |
| 6 | "AC6 (R5). a listener that throws `IllegalStateException` in `onRequestSamplesForCurrentViewPair` (paired) or `onRequestSamplesForCurrentView` (two views) ends with `onFail` once, instead of propagating the exception." | unit tests | Task 7.4, Task 8.4 | text |
| 7 | "AC7 (R6). a listener class that implements only the methods abstract before this change compiles and receives `onFail` and `onSamplesRejected` as before (`mvn clean install -P '!extras'` ends in `BUILD SUCCESS` with 0 failures)." | unit tests with such a listener class + full build | Task 2, Task 6.6, Task 7.5, Task 8.5, Task 11.1 | text |
| 8 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `sfm/structure-from-motion.adoc` (update); content: workflow (states of a reconstructor: running, rejected view, failed, cancelled, finished), api (failure and rejection reasons, new listener methods); formats: Mermaid for the state diagram. Verification: `npm run build` in `docs` prints no `WARN` or `ERROR` line, and `npm run validate:mermaid` passes." | `/iru-update-docs` + cli: both commands | Task 10, Task 11.3 | none |

## Current code state

All classes are in `src/main/java/com/irurueta/ar/sfm`, tests in `src/test/java/com/irurueta/ar/sfm`.

- **`CommonReconstructor<C, L>`** (package-private): configuration, listener, flags `failed`, `running`, `cancelled`,
  `finished`, view counter and `resetState()`. Its public methods (`hasFailed()`, `isRunning()`...) are inherited by the
  three public base classes. The three base listeners have no common supertype.
- **`BaseSparseReconstructor`** (sequential): `processOneView()` runs `processStep()` in a try that keeps any
  `RuntimeException` in `failureCause`, and `end(failure)` notifies exactly once. `processing` ignores reentrant calls and
  `ended` blocks later ones. `reject()` and `ViewOutcome.FAILED` carry no reason. `adjust(boolean)` uses
  `ReconstructionAdjustment.Changes`.
- **`BasePairedViewsSparseReconstructor`**: after `onFail`, `processOneViewPair()` returns `!isFinished()`, which is
  true, so `start()` loops. With missing intrinsic parameters `onFail` is called twice (`estimateWithEssentialMatrix` and
  then `processViewPair`). `estimatePairOfCamerasAndPoints` swallows any `RuntimeException`, also those of
  `listener.onBaselineRequested`, which `PairedViewsSparseReconstructor.transformPairOfCamerasAndPoints` calls.
- **`BaseTwoViewsSparseReconstructor`**: same loop. Too few samples or matches call no listener method. Every view that
  is processed uses up a view id, also if it is not accepted. `KnownBaselineTwoViewsSparseReconstructor.postProcessOne`
  calls `onFail` itself and then the base class goes on.
- **Steps that drop the exception** (static, package-private, return null): `FundamentalMatrixEstimation.estimateGeneral`
  and `estimatePlanar` (which also swallows exceptions of its `intrinsics` supplier, and in the paired reconstructor that
  supplier calls the listener); `InitialCamerasEstimation.estimateDAQAndEssential`, `estimateDAQ`, `estimateDIAC` and
  `estimateEssential`; `AdditionalCameraEstimation.estimate`, `estimateIntrinsicsDIAC` and `estimateIntrinsicsDAQ`;
  `ReconstructionAdjustment.run`. `KnownBaselineSparseReconstructor.postProcessOne` returns false.
- The choice between general and planar estimation is repeated in the three base classes.
- `GuardedReconstructionStorage` wraps any storage failure in a `ReconstructionStorageException` and remembers the first
  one (`getFailure()`). The same idea is used here for exceptions of the listener.
- **Tests**: `Base*SparseReconstructorTest` use `CALLS_REAL_METHODS` mocks, a mocked listener, and `SequenceScene` with
  `SequenceViews` to supply many-view scenes. `SparseReconstructorTest` and the other concrete classes use anonymous
  listeners that implement only the abstract methods. `ReconstructionAdjustmentTest` uses `Changes.NONE`, `Changes.FAILED`
  and its constructor. `FundamentalMatrixEstimationTest` and `AdditionalCameraEstimationTest` assert null results.

## Implementation steps

### Group 1 — New types and listener methods (Parallelizable: no — Task 2 uses the enum of Task 1)

- [x] Task 1. Add the reason, the unchecked exception and the outcome of a step _(java)_ — `ReconstructionFailureReason`, `ReconstructionStepException`, `StepOutcome` and their tests (100% line and branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Create public enum `ReconstructionFailureReason` with Javadoc on each constant, saying when it is used
    for a failure and when for a rejection: `NOT_ENOUGH_SAMPLES`, `INVALID_SAMPLES_OR_MATCHES`, `NOT_ENOUGH_MATCHES`,
    `FUNDAMENTAL_MATRIX_ESTIMATION_FAILED`, `MISSING_INTRINSIC_PARAMETERS`, `INITIAL_CAMERAS_ESTIMATION_FAILED`,
    `ADDITIONAL_CAMERA_ESTIMATION_FAILED`, `POST_PROCESSING_FAILED`, `INVALID_SCALE_OR_BASELINE`, `LISTENER_EXCEPTION`,
    `STORAGE_EXCEPTION`, `LIMIT_REACHED` (not produced yet), `OTHER`.
  - [x] Task 1.2. Create public class `ReconstructionStepException extends RuntimeException` with a public constructor
    taking `Throwable cause`, and a package-private `static RuntimeException unchecked(Exception exception)` that returns
    the same instance if it is a `RuntimeException` and wraps it otherwise.
  - [x] Task 1.3. Create package-private `record StepOutcome<T>(T value, ReconstructionFailureReason reason,
    RuntimeException cause)` with `static success(T value)`, `static failure(ReconstructionFailureReason reason,
    Exception cause)` (cause can be null, converted with `ReconstructionStepException.unchecked`) and
    `boolean isFailure()` (reason is not null).
  - [x] Task 1.4. Add `ReconstructionFailureReasonTest` (`values()` with the 13 constants in order, `valueOf`),
    `ReconstructionStepExceptionTest` (cause kept; runtime exception returned as is; checked one wrapped) and
    `StepOutcomeTest`.
- [x] Task 2. Add the new default methods of the three base listeners _(java)_ — three `Base*SparseReconstructorListener` interfaces, tests in the three `Base*SparseReconstructorTest` (100% line coverage of the interfaces), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. `BaseSparseReconstructorListener`:
    ```java
    default void onSamplesRejected(R reconstructor, int viewId, List<Sample2D> previousViewTrackedSamples,
            List<Sample2D> currentViewTrackedSamples, ReconstructionFailureReason reason, RuntimeException cause)
    default void onFail(R reconstructor, ReconstructionFailureReason reason, RuntimeException cause)
    default void onReconstructionAdjustmentResult(R reconstructor, boolean finalAdjustment, BundleAdjusterResult result)
    default void onReconstructionAdjustmentFailed(R reconstructor, boolean finalAdjustment, RuntimeException cause)
    ```
    Parameters are `final`. Javadoc: each overload is called right after the method without the reason; the cause is null
    when no exception was involved; `onReconstructionAdjustmentResult` is called for every adjustment that gives a
    result, also if nothing changes or the result cannot be used, before the other adjustment methods and before the
    current cameras and active points of the re-constructor are refreshed; the result must not be modified, and keeping
    a reference to it keeps its cameras and points in memory. Say in the Javadoc of the existing methods that the
    overload gives the reason.
  - [x] Task 2.2. `BasePairedViewsSparseReconstructorListener`: overloads of `onSamplesRejected(R, int viewId1, int viewId2,
    List, List, reason, cause)` and `onFail(R, reason, cause)`. The ids of the overload are those of the rejected pair.
  - [x] Task 2.3. `BaseTwoViewsSparseReconstructorListener`: overloads of `onSamplesRejected(R, int viewId, List, reason,
    cause)` and `onFail(R, reason, cause)`. Update the Javadoc of `onSamplesRejected`: it is also called for too few
    samples or matches.
  - [x] Task 2.4. Tests in the three `Base*SparseReconstructorTest` that the new methods do nothing by default, like the
    existing `onReconstructionAdjusted_whenNotImplemented_doesNothing`.

### Group 2 — Steps keep their cause, and shared failure state (Parallelizable: no — Tasks 3 and 5 edit `BaseSparseReconstructor.java`)

- [x] Task 3. Make the estimation steps return a `StepOutcome` _(java)_ — tests in FundamentalMatrixEstimationTest, InitialCamerasEstimationTest (new) and AdditionalCameraEstimationTest (line coverage 100%, 98.25%, 97.77%), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. `FundamentalMatrixEstimation`: `estimateGeneral` and `estimatePlanar` return
    `StepOutcome<EstimatedFundamentalMatrix>` with reason `FUNDAMENTAL_MATRIX_ESTIMATION_FAILED` and the caught exception.
    In `estimatePlanar` call `intrinsics.get()` before the `try`, so that an exception of the listener is not swallowed.
    Add:
    ```java
    static StepOutcome<EstimatedFundamentalMatrix> estimate(CommonReconstructorConfiguration<?> configuration, Input input,
            int viewId1, int viewId2, Supplier<PinholeCameraIntrinsicParameters[]> intrinsics)
    ```
    A null input gives `INVALID_SAMPLES_OR_MATCHES`. Otherwise it tries the general estimation if allowed, and then the
    planar one if allowed. If both fail, the first cause is kept and the other is added with `addSuppressed` (unless it
    is null or the same instance).
  - [x] Task 3.2. `InitialCamerasEstimation`: the four `estimate...` methods return `StepOutcome<Result>` with reason
    `INITIAL_CAMERAS_ESTIMATION_FAILED`.
  - [x] Task 3.3. `AdditionalCameraEstimation`: `estimate`, `estimateIntrinsicsDIAC` and `estimateIntrinsicsDAQ` return a
    `StepOutcome` with reason `ADDITIONAL_CAMERA_ESTIMATION_FAILED`; the cause is null when intrinsic parameters are missing
    or the camera is not finite. Private refinement methods that return null to keep the previous camera do not change.
  - [x] Task 3.4. In the three base reconstructors replace the private `estimateFundamentalMatrix`,
    `estimatePlanarFundamentalMatrix` and `estimateAnyFundamentalMatrix` with the shared `estimate`, and adapt the other
    callers so that everything compiles and behaves as before. Reasons are reported in Group 3.
  - [x] Task 3.5. Adapt `FundamentalMatrixEstimationTest` and `AdditionalCameraEstimationTest`, and add tests: cause of
    each failure (a checked one wrapped, a runtime one as is), `estimate` with null input, with only one scene type
    allowed, and with both failing (first cause and suppressed one), and an exception of the supplier is propagated. Add
    `InitialCamerasEstimationTest` with the failures of its four methods.
- [x] Task 4. Keep the result and the cause of each adjustment in `ReconstructionAdjustment` _(java)_ — tests in ReconstructionAdjustmentTest (100% line coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. `Changes` gets the components `BundleAdjusterResult result` (null if the adjuster did not run or gave
    none) and `RuntimeException cause`. Keep `NONE` for an adjustment that is not run, and replace `FAILED` with factory
    methods `unchanged(result)` and `failed(result, cause)`. `isEmpty()` does not change.
  - [x] Task 4.2. The exception of `run` reaches `adjust` converted with `ReconstructionStepException.unchecked`. A
    `ReconstructionStorageException` and `storage.getFailure()` are still thrown, and a cancelled adjustment is still not
    a failure. An unusable result gives `failed(result, null)`, and one that does not reduce the error `unchanged(result)`.
  - [x] Task 4.3. Adapt `ReconstructionAdjustmentTest` and test the result and the cause in each case: changed, not
    improved, unusable, runtime exception, checked exception, cancelled, and without points.
- [x] Task 5. Add the shared failure state to `CommonReconstructor` _(java)_ — tests in CommonReconstructorTest (new; 100% line and branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. Fields `failureReason`, `failureCause` and `listenerFailure`, cleared by `resetState()`. Public
    `getFailureReason()` and `getFailureCause()`, both null until the process fails and after `reset()`. Move
    `getFailureCause()` here from `BaseSparseReconstructor`, with its field.
  - [x] Task 5.2. Package-private helpers:
    ```java
    void notifyListener(Runnable call)              // remembers in listenerFailure what the listener throws, and rethrows it
    <T> T requestListener(Supplier<T> call)         // same, for callbacks that return a value
    void setFailure(ReconstructionFailureReason reason, Exception cause)
    void setFailure(RuntimeException exception, ReconstructionFailureReason defaultReason)
    boolean runPostProcessing(BooleanSupplier step)
    static ReconstructionFailureReason getScaleFailureReason(double scale)
    ```
    The second `setFailure` uses `STORAGE_EXCEPTION` if the exception is the failure of the storage of the
    re-constructor, `LISTENER_EXCEPTION` if it is `listenerFailure`, `STORAGE_EXCEPTION` for any other
    `ReconstructionStorageException`, and otherwise the default reason. In that order, so that a storage failure that
    goes through a callback is still a storage failure. Use an overridable package-private method, which
    `BaseSparseReconstructor` overrides, to know the failure of the storage.
    `runPostProcessing` returns what the step returns. If it is false and no reason is set, the reason is
    `POST_PROCESSING_FAILED`; if it throws, it sets the failure with that default reason and returns false.
    `getScaleFailureReason` gives `INVALID_SCALE_OR_BASELINE` unless the scale is finite and greater than 0, and
    `POST_PROCESSING_FAILED` otherwise.
  - [x] Task 5.3. Set the reason and cause before the volatile `failed`, so that another thread that sees the failure also
    sees them.
  - [x] Task 5.4. Add `CommonReconstructorTest` (`CALLS_REAL_METHODS` mock) covering each helper and `resetState()`. Keep
    `getFailureCause_whenListenerThrows_returnsExceptionUntilReset` passing.

### Group 3 — Reasons in each reconstructor (Parallelizable: yes)

- [x] Task 6. Report reasons, causes and adjustment results in the sequential reconstructors _(java)_ — implemented in BaseSparseReconstructor and KnownBaselineSparseReconstructor, tests added to SparseReconstructorTest, KnownBaselineSparseReconstructorTest and BaseSparseReconstructorTest. Line/branch coverage: BaseSparseReconstructor 98.08%/88.74%, KnownBaselineSparseReconstructor 100%/100%; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 6.1. `BaseSparseReconstructor`: make every call to the listener during the process through `notifyListener` or
    `requestListener`. In `processOneView()` the catch calls `setFailure(e, OTHER)`. `end(true)` calls `onFail(R)` and then
    the overload with the reason and the cause, both read before the first call, since a listener can reset there.
  - [x] Task 6.2. `reject(reason, cause)` calls the existing `onSamplesRejected` and then the overload:
    missing or duplicated ids in any view `INVALID_SAMPLES_OR_MATCHES`; too few samples `NOT_ENOUGH_SAMPLES`; too few
    matches of the second view, or too few usable points of an additional one, `NOT_ENOUGH_MATCHES`; otherwise the reason
    and cause of the `StepOutcome`. `estimateAdditionalCamera` returns a `StepOutcome`, whose reason is
    `ADDITIONAL_CAMERA_ESTIMATION_FAILED` also when the fundamental matrix or the intrinsic parameters fail, with their
    cause. It must still restore the previous fundamental matrix on every failure after estimating a new one.
  - [x] Task 6.3. Initial cameras that fail set `INITIAL_CAMERAS_ESTIMATION_FAILED` and the cause before returning
    `FAILED`. `completeView` and `adjust` call `postProcessOne` through `runPostProcessing`.
  - [x] Task 6.4. `adjust(boolean)`: if there is a result, call `onReconstructionAdjustmentResult` first; if it failed, call
    both `onReconstructionAdjustmentFailed`. `KnownBaselineSparseReconstructor.postProcessOne`: in the catch, call
    `setFailure(getScaleFailureReason(currentScale), e)` before returning false. Update the class Javadoc and that of
    `postProcessOne`.
  - [x] Task 6.5. Tests in `SparseReconstructorTest` (AC1 to AC4), `KnownBaselineSparseReconstructorTest` (AC1) and
    `BaseSparseReconstructorTest` (remaining paths: DIAC and DAQ intrinsic parameters, post-processing after an
    adjustment, storage failure inside a callback, `OTHER`). For "fit no fundamental matrix" use 20 matches with the same
    point in both views, which fail always: a robust estimator can find a matrix for random matches. For the
    `RobustEstimatorException`, use `mockStatic(FundamentalMatrixRobustEstimator.class)` with planar scenes disabled.
  - [x] Task 6.6. In `BaseSparseReconstructorTest`, a nested listener class that implements only the methods that were
    abstract before this change (a real class, since AC7 is about its compilation) receives `onFail` and
    `onSamplesRejected`.
- [x] Task 7. Report reasons and make failures terminal in the paired-views reconstructor _(java)_ — implemented in BasePairedViewsSparseReconstructor and PairedViewsSparseReconstructor, tests added to PairedViewsSparseReconstructorTest and BasePairedViewsSparseReconstructorTest. Line/branch coverage: BasePairedViewsSparseReconstructor 95.11%/83.96%, PairedViewsSparseReconstructor 91.30%/62.50%; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 7.1. `BasePairedViewsSparseReconstructor.processOneViewPair()`: return true if it is a reentrant call and false
    if `hasFailed()`. Move the body to a private step run inside a try, as in `BaseSparseReconstructor`; any
    `RuntimeException` sets the failure (`OTHER` by default). On failure: `running = false`, `failed = true`, one
    `onFail(R)` and its overload, no `onCancel`, and return false. `onFinish` and `onCancel` are called out of the try, at
    the same moments and with the same state as today. Listener calls go through `notifyListener`/`requestListener`.
    `start()` must also return at once if the reconstructor has failed.
  - [x] Task 7.2. Reasons: as in Task 6.2 for samples, matches and fundamental matrix; `MISSING_INTRINSIC_PARAMETERS`
    (without calling `onFail` there, which today notifies twice); `INITIAL_CAMERAS_ESTIMATION_FAILED`;
    `POST_PROCESSING_FAILED` for `keepLastCenterAndRotation`, `transformPairOfCamerasAndPoints` and `upgradeToEuclidean`, or
    `INVALID_SCALE_OR_BASELINE` from `getScaleFailureReason(scale)` in `upgradeToEuclidean`, with the exceptions they
    catch. Call `transformPairOfCamerasAndPoints` through `runPostProcessing` and remove the catch-all of
    `estimatePairOfCamerasAndPoints`.
  - [x] Task 7.3. `PairedViewsSparseReconstructor`: `onBaselineRequested` goes through `requestListener`.
  - [x] Task 7.4. Tests in `PairedViewsSparseReconstructorTest` (AC1, AC2, AC5, AC6) and `BasePairedViewsSparseReconstructorTest`
    (listener exceptions in `onIntrinsicParametersRequested` with a planar scene and in `onBaselineRequested` give
    `LISTENER_EXCEPTION`; ids of the overload; cancelling still notifies as before; reentrant call). Use `assertTimeoutPreemptively`
    where a regression would loop forever.
  - [x] Task 7.5. In `BasePairedViewsSparseReconstructorTest`, a listener class with only the previously abstract methods, as in
    Task 6.6.
- [x] Task 8. Report reasons and make failures terminal in the two-views reconstructor _(java)_ — implemented in BaseTwoViewsSparseReconstructor and KnownBaselineTwoViewsSparseReconstructor, tests added to TwoViewsSparseReconstructorTest, BaseTwoViewsSparseReconstructorTest and KnownBaselineTwoViewsSparseReconstructorTest. Line/branch coverage: BaseTwoViewsSparseReconstructor 100%/97.92%, KnownBaselineTwoViewsSparseReconstructor 100% line; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 8.1. `BaseTwoViewsSparseReconstructor.processOneView()`: same structure as Task 7.1. A call when there are no
    more views still returns false without notifying, and rejected views still use up a view id. `onFinish` is still
    called before the view is counted.
  - [x] Task 8.2. Call `onSamplesRejected` and its overload for too few samples (first and second view) and too few
    matches, besides the fundamental matrix. `INITIAL_CAMERAS_ESTIMATION_FAILED` and `postProcessOne` (through
    `runPostProcessing`) end with a failure.
  - [x] Task 8.3. `KnownBaselineTwoViewsSparseReconstructor.postProcessOne`: on an exception call
    `setFailure(getScaleFailureReason(scale), e)` and return false, without notifying the listener. Document in the
    Javadoc of `postProcessOne` that implementations must not notify failures.
  - [x] Task 8.4. Tests in `TwoViewsSparseReconstructorTest` (AC2, AC5, AC6), `BaseTwoViewsSparseReconstructorTest` and
    `KnownBaselineTwoViewsSparseReconstructorTest` (post-processing that fails: `onFail` once, reason and cause).
  - [x] Task 8.5. In `BaseTwoViewsSparseReconstructorTest`, a listener class with only the previously abstract methods, as in
    Task 6.6.

### Group 4 — Documentation (Parallelizable: yes)

- [x] Task 9. Update `CHANGELOG.md`, section `## [Unreleased]`, citing #103 (done: `Added`, `Changed` and `Fixed` entries): `Added` (enum, exception, listener methods,
  getters), `Changed` (the two-views reconstructor calls `onSamplesRejected` for too few samples or matches; subclasses of
  `BaseTwoViewsSparseReconstructor` must not notify failures in `postProcessOne`) and `Fixed` (paired-views and two-views
  reconstructors looped after a failure, and the paired one notified missing intrinsic parameters twice)
- [x] Task 10. Update the Antora docs with `/iru-update-docs` (`npm run build` clean, `npm run validate:mermaid` passed 8
  diagrams with the installed Chrome), target Antora module ROOT, page
  `sfm/structure-from-motion.adoc`
  - [x] Task 10.1. Section on how a reconstruction ends: a Mermaid state diagram (running, rejected view, failed,
    cancelled, finished, and `reset()`), a table of reasons saying whether each is a failure or a rejection and which
    reconstructors give it, the new listener methods and the getters, and the cause with `ReconstructionStepException`. State
    the differences of the paired-views and two-views reconstructors. Revise the paragraphs on `onFail`,
    `getFailureCause()` and `onReconstructionAdjustmentFailed`, and add the new classes to "Key classes".
  - [x] Task 10.2. Entry in `whats-new.adoc`, section "Unreleased".

### Group 5 — Final verification (Parallelizable: no — Maven builds share `target`)

- [x] Task 11. Verify the whole change _(java)_ — 5355 tests, 0 failures, 12 skipped; line 96.824%, branch 92.932%; Checkstyle (main and test), PMD, CPD and SpotBugs 0 findings; docs build and Mermaid validation pass.
  - [x] Task 11.1. `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'` ends in
    `BUILD SUCCESS` with 0 failures, through the `iru-gate-runner` agent. Coverage is not below the baseline of `CLAUDE.md`.
  - [x] Task 11.2. `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` ends in `BUILD SUCCESS`, and Checkstyle (main and
    test), PMD, CPD and SpotBugs give 0 findings.
  - [x] Task 11.3. In `docs`, `npm run build` prints no `WARN` or `ERROR` line and `npm run validate:mermaid` passes.
  - [x] Task 11.4. Update the number of tests and the coverage in the "Baselines" section of `CLAUDE.md` with the measured
    values and date.
