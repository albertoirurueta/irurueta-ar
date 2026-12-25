# Implementation Plan

## Task summary

Source: GitHub issue #77
Base branch: develop
Evidence: text,cli; target: pr
Evidence captures: /private/tmp/claude-501/s/763788268595/scratchpad/iru-evidence-77.EwjDvQ

Issue #77 "Reuse geometry and algebra classes inside the bundle adjuster" (follow-up of #73, from three review comments
on pull request #76) asks to replace, in the package-private classes of the bundle adjuster, the `double[]` fields and
the hand-written matrix, rotation and distance code by the classes that `irurueta-geometry` and `irurueta-algebra`
already have. It is an internal refactoring: no public API change, no change of results beyond rounding, and no slowdown
that matters.

Choices made on the user's behalf (challenge them in review):

- **The rotation of an increment is computed with a reused `AxisRotation3D`, not with
  `Quaternion.rotationVectorToMatrixRotation`** (which the issue names). That method returns the identity for angles up to
  1e-7 rad (`Quaternion.AXIS_NORM_THRESHOLD`), so it would drop small increments: about 1e-4 px at a focal length of 800,
  which is more than rounding (R7). `AxisRotation3D` is the class that method uses inside, it is accurate down to 1e-12,
  and `setAxisAndRotation` + `asInhomogeneousMatrix(Matrix)` create no objects. So no allocation-free conversion has to be
  requested from `irurueta-geometry` (R4): only the left Jacobian is missing.
- **A point exactly at the camera centre is checked explicitly** before `PinholeCamera.project`, because rounding in the
  camera matrix can turn its 0/0 into a finite wrong projection. Today it is reported as not finite.
- **The package-private accessors take and return geometry objects too** (`Point3D`, `Point2D`,
  `PinholeCameraIntrinsicParameters`), instead of converting at every call. Tests adapt their calls, never their
  tolerances. `double[]` stays only in what the solver gives and receives (R5).
- **"Measurably slower" (R6) means more than 10% on the median of the warm benchmark of Task 2.1.** The time of
  `adjust_whenTwentyViews_finishesInTime` is dominated by JVM warm-up (0.162 to 0.211 s between identical runs), so it is
  reported as AC4 asks, but it cannot decide on its own.
- **The cross product inside `ParticipationSelector.angle` stays.** It is not in the table of the issue, it runs for every
  pair of samples of a point, and `Utils.crossProduct` creates two matrices per call.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2, R5). `AdjustedView` and `BundleAdjustmentProblem` have no `double[]` field for a rotation, a centre, intrinsic parameters, a point or a sample, except those kept by R6 and documented" | manual: review of the fields of both classes | Task 3, Task 4, Task 5 | none |
| 2 | "AC2 (R3). `RotationIncrement` has no `exp` and no `multiply`, and `AdjustedView` has no cross product or distance of its own" | manual: review of the diff | Task 3 | none |
| 3 | "AC3 (R4). An issue exists in `albertoirurueta/irurueta-geometry` for the left Jacobian, linked from this one" | manual: open the issue and its link | Task 1 | none |
| 4 | "AC4 (R6). The pull request states the time of `adjust_whenTwentyViews_finishesInTime` before and after, as the median of 5 runs, and the test still passes with its 30 s timeout" | performance: `InMemoryBundleAdjusterTest#adjust_whenTwentyViews_finishesInTime`, 5 runs | Task 2, Task 5 | text |
| 5 | "AC5 (R7). All the tests of #73 pass without changing their tolerances" | unit tests `InMemoryBundleAdjusterTest`, `AdjustedViewTest`, `BundleAdjustmentProblemTest`, `ParticipationSelectorTest`, `ReprojectionEvaluatorTest`, `RotationIncrementTest` (and `OutlierSelectorTest`) | Task 3, Task 4, Task 6 | text |
| 6 | "AC6. The baselines of `CLAUDE.md` are not worse: tests, coverage, and 0 findings of Checkstyle, PMD, CPD and SpotBugs. `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` ends in `BUILD SUCCESS`" | cli: the commands of Task 6 | Task 6 | cli |
| 7 | "AC-DOC. Functional documentation: not required, because no behaviour or public API changes. The Javadoc of the changed classes is updated" | not required (no behaviour or public API changes); Javadoc checked by the site build | Task 3, Task 4, Task 7 | none |

## Current code state

All classes are package-private, in `src/main/java/com/irurueta/ar/sfm/`, with tests in the same package of `src/test/java`.

**`AdjustedView`** (1048 lines): state and projection of one camera.
- `double[]` fields to replace: `initialRotation`, `rotation`, `cachedRotation` (9, by rows); `initialCenter`, `center`,
  `cachedCenter`, `sphereCenter` (3); `initialIntrinsics`, `intrinsics`, `cachedIntrinsics` (5); `cameraPoint` (3).
- `double[]` fields that are not a rotation, centre, intrinsics, point or sample, and can stay: `direction`, `tangent1`,
  `tangent2` (`Utils.crossProduct` works with arrays), `covarianceCenterJacobian`, `cachedCenterJacobian`,
  `cachedParameters`, `localParameters`, `increment`, `projectionJacobian`.
- Hot path, called once per sample and pass: `project(commonParams, point, result, commonJacobian, pointJacobian)` ->
  `update` (returns at once when parameters are cached) -> `projectPoint` + `derivatives`. The rotation is computed once per
  camera and set of parameters.
- Paths without derivatives: `project(point, result)` and `projectInitial(point, result)`.
- Exact behaviour to keep: a null increment does not change the state at all; an unchanged camera returns an exact copy of
  the input one; `project` and `projectInitial` give identical values for an unchanged state.

**`RotationIncrement`**: `exp`, `leftJacobian`, `multiply` on arrays by rows, sharing `compose`.

**`BundleAdjustmentProblem`** (1046 lines): `initialPoints`, `points`, `observations`, `initialIntrinsics` as flat arrays, and
the work arrays `pointBuffer` and `projection`. `centreDistance` and `isCentre` compute distances by hand.

**Callers of the array accessors**: `ReprojectionEvaluator` (`createInitialParametersArray`, `evaluate`, `accept`,
`createSampleGroup`, `sharedIntrinsics`), `ParticipationSelector` (`hasParallax`, `computeRay`, and the centre at line 523),
`InMemoryBundleAdjuster` (`sharedIntrinsics`, `createPoints`).

**Dependencies** (all already in the published snapshots):
- `AxisRotation3D.setAxisAndRotation(x, y, z, theta)` and `asInhomogeneousMatrix(Matrix)`: no objects created.
- `Matrix.multiply(other, result)`, `Matrix.copyFrom`, `Matrix.getElementAt(row, column)`; `Matrix.equals(Matrix)` is exact.
- `MatrixRotation3D.getInternalMatrix()` and `asInhomogeneousMatrix()` return copies: never call them per sample.
- `PinholeCamera.project` normalizes the camera it is called on, and creates several objects.
  `new PinholeCamera(intrinsics, rotation, center)` keeps the references it receives, so give it copies.
- `Point3D.equals(point)` has a tolerance: use `equals(point, 0.0)` where the comparison must be exact.
- `InhomogeneousPoint3D.isAtInfinity()` is true for any infinite or NaN coordinate, which is what `isUndetermined` needs.
- `Utils.crossProduct(double[], double[], double[])` throws the checked `WrongSizeException`.

**Baseline before any change** (`adjust_whenTwentyViews_finishesInTime`, 5 separate runs, commit `bac6c607`): 0.178, 0.176,
0.162, 0.211 and 0.177 s; **median 0.177 s**. Measured with:

```bash
mvn -o test -Djacoco.skip -Dtest='InMemoryBundleAdjusterTest#adjust_whenTwentyViews_finishesInTime' -P '!extras'
```

(`mvn surefire:test` alone fails, because the Mockito agent path is only set from the `initialize` phase.)

**Precedent**: `.archive/implementation_plan_73.md`, which created these classes.

## Implementation steps

Rules for every task: Java 21, Apache header, full Javadoc on private members too (with `@throws` tags that only name what
is really declared), member order, `final` and `final var` as in `CLAUDE.md`, tests named
`method_whenCondition_expectedResult`, JUnit assertions only, 0 findings of Checkstyle (main and test), PMD, CPD and SpotBugs.
**Never change a tolerance of an existing test.** Run tests through the `iru-gate-runner` agent with `iru-java-test`. Do not
commit the untracked `.DS_Store`, `.secrets.baseline` or `src/main/resources/` files.

### Group 1 — Request to irurueta-geometry and reference measurement

Parallelizable: yes

- [x] Task 1. File the issue of `irurueta-geometry` for the left Jacobian (R4) — filed as
  https://github.com/albertoirurueta/irurueta-geometry/issues/154, linked from issue #77
  - [x] Task 1.1. Create the issue in `albertoirurueta/irurueta-geometry`, only after the user confirms its text: left Jacobian
    of a rotation vector, `exp(d + h) = exp(J(d) h) exp(d)` to first order, with Taylor series for small angles and without
    creating objects. Mention the identity returned by `rotationVectorToMatrixRotation` up to 1e-7 rad
  - [x] Task 1.2. Link it from issue #77 with a comment, and write its URL in this task
- [x] Task 2. Measure the warm time of the adjustment before the change _(java)_
  - [x] Task 2.1. Add a temporary test class (deleted in Task 5.4) that builds the scene of
    `adjust_whenTwentyViews_finishesInTime` with `BundleAdjustmentScene`, adjusts it 20 times to warm up and 50 more times
    measured with `System.nanoTime()`, and reports the median (through an assertion message or a file in `target/`, not
    `System.out`) — implemented in `BundleAdjustmentBenchmarkTest` (writes `target/bundle-adjustment-benchmark.txt`)
  - [x] Task 2.2. Run it 3 times on the unchanged code, and write the 3 medians here
    - Medians on the unchanged code: 0.03839 s, 0.03778 s and 0.03810 s (median of the three: 0.03810 s), one Maven
      invocation per run with
      `mvn -o test -Djacoco.skip -Dtest='BundleAdjustmentBenchmarkTest#adjust_whenWarmedUp_reportsMedianTime' -P '!extras'`

### Group 2 — Reuse of the geometry and algebra classes

Parallelizable: no — Task 4 and Task 5 build on the accessors that Task 3 changes, and all of them edit the same callers

- [x] Task 3. Reuse the classes in `AdjustedView` and `RotationIncrement` _(java)_ — tests in AdjustedViewTest
  (96.3% line, 95.8% branch) and RotationIncrementTest (100%, 4 tests of `exp` and `multiply` removed); no new
  Checkstyle, PMD, CPD or SpotBugs findings. Also added `getInitialIntrinsics()` for Task 4.1
  - [x] Task 3.1. `RotationIncrement`: remove `exp` and `multiply`. Keep only `leftJacobian(double[] d, Matrix result)`, which
    writes into a 3x3 `Matrix`, folding `compose` into it. The Javadoc says that it stays here until a published snapshot of
    `irurueta-geometry` has it, with the URL of Task 1
  - [x] Task 3.2. State: `initialRotation` and `rotation` as `MatrixRotation3D`, `initialCenter`, `center` and `sphereCenter` as
    `InhomogeneousPoint3D`, `initialIntrinsics` and `intrinsics` as `PinholeCameraIntrinsicParameters`. Initial values are
    never shared with the current ones: `restoreInitialState` copies them. In `decompose`, keep the validation of finite
    values and non-null focal lengths, with the same messages
  - [x] Task 3.3. Cached values: `cachedRotation` and `cachedLeftJacobian` as `Matrix`, `cachedCenter` as `InhomogeneousPoint3D`,
    `cachedIntrinsics` as `PinholeCameraIntrinsicParameters`, `cameraPoint` as `InhomogeneousPoint3D`. In `update`:
    ```java
    // Quaternion.rotationVectorToMatrixRotation is not used because it ignores angles up to 1e-7
    incrementRotation.setAxisAndRotation(increment[0], increment[1], increment[2], Utils.normF(increment));
    incrementRotation.asInhomogeneousMatrix(incrementMatrix);
    incrementMatrix.multiply(currentRotationMatrix, cachedRotation);
    ```
    with `incrementRotation` a reused `AxisRotation3D` and `currentRotationMatrix` a `Matrix` refreshed only when `rotation`
    changes (or `rotation.asInhomogeneousMatrix(matrix)`, which copies without creating objects)
  - [x] Task 3.4. `accept`: a null increment keeps rotation and centre exactly, as now. Otherwise `rotation` is built from
    `cachedRotation` with an infinite threshold, as `createRotation` does today; remove `createRotation` if it is not needed
  - [x] Task 3.5. Accessors: `Point3D getCenter()`, `Point3D getInitialCenter()` and `PinholeCameraIntrinsicParameters
    getIntrinsics()` (document whether they return a copy; the caller must never be able to change the state by accident),
    `setIntrinsics(PinholeCameraIntrinsicParameters)`, `setOnSphere(int, Point3D)`, `scaleCenter(Point3D, double)`. One pair of
    private helpers converts intrinsic parameters to and from their positions in the parameters of the solver
  - [x] Task 3.6. `project(Point3D, Point2D)` and `projectInitial(Point3D, Point2D)` call `PinholeCamera.project` on a camera
    built once per state (invalidated by `accept`, `reset`, `setIntrinsics` and `scaleCenter`), never on `inputCamera`. Build
    the initial and the current camera in the same way, so that an unchanged state gives identical values. Return false when
    the point is exactly at the centre or the result is not finite. `project` with derivatives keeps its `double[]`
    parameters, which are those of the solver (R5)
  - [x] Task 3.7. `prepareSphere` uses `Utils.crossProduct`, and `Point3D.distanceTo` replaces `distance`. Remove `distance`.
    `toCamera` compares states exactly: `Matrix.equals` and `Point3D.equals(point, 0.0)`
  - [x] Task 3.8. Adapt the callers so that everything compiles: `BundleAdjustmentProblem`, `ReprojectionEvaluator`,
    `ParticipationSelector` and `InMemoryBundleAdjuster` (`sharedIntrinsics` as `PinholeCameraIntrinsicParameters`)
  - [x] Task 3.9. Tests. `RotationIncrementTest`: remove the tests of `exp` and `multiply`, and compute the rotations of the
    left Jacobian tests with `AxisRotation3D` and `Matrix`, with the same tolerances. `AdjustedViewTest`: adapt the calls, and add
    `accept_whenIncrementBelowQuaternionThreshold_rotatesCamera` (an increment of 5e-8 rad is not lost) and
    `project_whenPointAtCentre_returnsFalse` (rotated camera with a centre that is not the origin, current and initial
    state). Update the class Javadoc, which now says that arrays are used and that no memory is allocated
- [x] Task 4. Reuse the classes in `BundleAdjustmentProblem` _(java)_ — tests in BundleAdjustmentProblemTest
  (100% line, 96.8% branch), ReprojectionEvaluatorTest, ParticipationSelectorTest, OutlierSelectorTest; full suite
  3537 run, 0 failures, 3 skipped; 0 findings; site `BUILD SUCCESS`. The assertion of ReprojectionEvaluatorTest for a
  shared intrinsics array of wrong length was removed, since the type no longer allows it
  - [x] Task 4.1. `initialPoints` and `points` as `InhomogeneousPoint3D[]`, `observations` as `InhomogeneousPoint2D[]`. They are
    copies: input objects are never kept as state nor modified. Remove `initialIntrinsics` (ask each view for its initial
    ones) and turn `pointBuffer` and `projection` into geometry objects, or remove them
  - [x] Task 4.2. Accessors: `Point3D getInitialPoint(int)`, `Point3D getPoint(int)`, `setPoint(int, Point3D)` (copies the
    coordinates), `Point2D getObservation(int)`. `isUndetermined` uses `isAtInfinity()`
  - [x] Task 4.3. `centreDistance`, `isCentre` and `squaredDistance` use `distanceTo` and `sqrDistanceTo`. Norms are distances to
    the origin. `initialSharedIntrinsics` returns `PinholeCameraIntrinsicParameters`, and `copy` is removed
  - [x] Task 4.4. Adapt `ReprojectionEvaluator` (coordinates are only converted when writing or reading the parameters of the
    solver), `ParticipationSelector` and `InMemoryBundleAdjuster.createPoints`, and the tests of all of them, including
    `OutlierSelectorTest`. Update the class Javadoc ("Validated copy, in arrays")
- [x] Task 5. Measure, and keep an array only where it is needed (R6) _(java)_ — done; no array stays
  - [x] Task 5.1. Run the benchmark of Task 2.1 3 times, alternating with the unchanged code if the machine is noisy, and write
    the medians here
    - After the change: 0.03805 s, 0.03825 s and 0.03850 s (median 0.03825 s, +0.4% over 0.03810 s), three sequential
      invocations, not alternated with the unchanged code because the spread was about 1%
  - [x] Task 5.2. Only if it is more than 10% slower: find the field responsible by returning to an array, one at a time, the
    fields read for every sample (`cachedRotation`, `cachedLeftJacobian`, `cachedIntrinsics`, `cachedCenter`,
    `cameraPoint`). Keep as arrays only those needed to be within 10%, and write why in the Javadoc of `AdjustedView`, with the
    measurement. If it is not slower, no array stays
    - Not slower than 10%, so no array stays and the Javadoc records no exception
  - [x] Task 5.3. Run the command of "Baseline before any change" 5 times, and write here the 5 times and their median, next to
    the 0.177 s of before, for the pull request
    - After the change: 0.164, 0.179, 0.210, 0.187 and 0.173 s; **median 0.179 s** (before: 0.177 s). The test passes
      every time, well within its 30 s timeout
  - [x] Task 5.4. Delete the temporary benchmark class — deleted

### Group 3 — Full checks

Parallelizable: yes

- [x] Task 6. Run the full checks and update the baselines _(java)_ — done, all checks pass
  - [x] Task 6.1. Run and record the results of:
    ```bash
    mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'
    mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'
    mvn checkstyle:checkstyle@checkstyle-test
    mvn checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs
    ```
    All tests pass, the site ends in `BUILD SUCCESS`, and there are 0 findings
    - Results (2026-12-26): `install` `BUILD SUCCESS`, 3537 run, 0 failures, 0 errors, 3 skipped; line coverage
      95.009% (10908/11481), branch 88.621% (3341/3770). `site` `BUILD SUCCESS`. Checkstyle main 0, Checkstyle test 0,
      PMD 0, CPD 0, SpotBugs 0
  - [x] Task 6.2. Update "Baselines" in `CLAUDE.md` with the measured values. The number of tests can go down by the tests of
    `exp` and `multiply`, whose code no longer exists; say so in the note of this task. Coverage must not be worse beyond the
    few tenths of a point that randomised tests make it vary
    - Updated. The number of tests stays at 3537: the 4 tests of `exp` and `multiply` were removed with that code, and 4
      tests were added in `AdjustedViewTest` and `BundleAdjustmentProblemTest`. Coverage is not worse

### Group 4 — Documentation

Parallelizable: yes

- [x] Task 7. Run `/iru-update-docs`, target Antora module ROOT. AC-DOC is not required, so no page is expected to change:
  only correct `docs/modules/ROOT/pages/sfm/bundle-adjustment.adoc` if it says something that is no longer true
  - No page changed: `sfm/bundle-adjustment.adoc` was checked against the diff and everything it says is still true (only
    package-private classes changed, with no public API or behaviour change). No other page mentions the changed classes.
    The site was not rebuilt, as no documentation file changed
