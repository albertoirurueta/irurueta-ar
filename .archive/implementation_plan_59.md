# Allow seeding the robust estimators and the camera calibrators

## Task summary

`irurueta-numerical` 1.8.0 and `irurueta-geometry` 1.7.0 robust estimators have an optional seed
(`getSeed()` / `setSeed(Long)`, `null` = unseeded), but this library neither exposes it on its own robust estimators
nor on `CameraCalibrator`, so calibrations are not reproducible. Expose it on both, then remove the retry loops of
three tests, seed the benchmark and update the docs.

Source: GitHub issue #59
Base branch: develop
Evidence: text; target: pr

Both dependencies of the ticket are done: albertoirurueta/irurueta-numerical#66 and albertoirurueta/irurueta-geometry#139
are closed, and the SNAPSHOT versions already declared in `pom.xml` contain the seed API. `pom.xml` does not change.

Choices made on the user's behalf (challenge them during review):

- **The seed also reaches the radial distortion estimator.** The ticket names only the homography and IAC estimators,
  but `RadialDistortionCameraCalibrator` (parent of both calibrators) also owns a `RadialDistortionRobustEstimator`.
  Without seeding it, acceptance criterion 1 ("same intrinsic parameters and distortion") is not met.
- **One seed for all the estimators of a calibrator**, passed unchanged to each. Finer control stays possible through
  `getHomographyEstimator()`, `getIACEstimator()` and `getDistortionEstimator()`.
- **Changing a robust method keeps the seed of the estimator it replaces**, as threshold, confidence and maximum
  iterations already do.
- **The field and accessors go in the three package-private `RobustEstimatorBase` classes**, already identical copies
  exempted from CPD, so the 20 estimators inherit them.
- **Retrying a seeded calibration gives the same result.** Every text advising to calibrate again when
  `isFitConverged()` is false must say to change the seed or set it to `null`.
- **The default settings of `ErrorOptimizationCameraCalibrator` do not change**, whatever the seeded grid shows.
- **Not included:** the structure-from-motion reconstructors, which create their estimators internally. The ticket does
  not ask for them.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Two calibrations with the same seed and the same samples return the same intrinsic parameters and distortion." | unit tests `testCalibrateWithSameSeedIsReproducible` (both calibrators); `testEstimateWithSeed` in the 20 estimator tests | Task 1, Task 2, Task 3, Task 4 | text |
| 2 | "With no seed, behaviour is unchanged." | unit tests asserting the `null` default + full existing suite | Task 1, Task 2, Task 3, Task 4, Task 5 | text |
| 3 | "The three tests named above pass without retry loops, using fixed seeds." | unit tests, run 3 times | Task 5 | text |
| 4 | "The benchmark gives the same pass counts on repeated runs of the same seed." | performance: `nonConvergenceRate` run twice, comparing its tables; unit test comparing `getFitPasses()` | Task 4.4, Task 6 | text |
| 5 | "Javadoc, `CHANGELOG.md`, `whats-new.adoc` and `camera-calibration.adoc` describe the setting, and the sentences saying the calibrator cannot seed its estimators are removed." | `mvn site` build, Antora build, and `grep` for the removed sentences | Task 4.3, Task 7 | none |

## Current code state

- Java 21 library, Maven (no wrapper), single module, JUnit 5, JaCoCo, Checkstyle, PMD/CPD, SpotBugs. No UI.
  `CLAUDE.md` requires `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` to end in `BUILD SUCCESS` after any Javadoc
  or signature change.
- `src/main/java/com/irurueta/ar/{calibration/estimators,epipolar/estimators,sfm}/RobustEstimatorBase.java`: three
  copies, identical apart from the package, holding `listener`, `locked`, `progressDelta`, `confidence` and
  `maxIterations`. Setters throw `com.irurueta.geometry.estimators.LockedException` while locked.
- 20 concrete estimators extend them (RANSAC, LMedS, MSAC, PROSAC and PROMedS of `ImageOfAbsoluteConicRobustEstimator`,
  `DualAbsoluteQuadricRobustEstimator`, `FundamentalMatrixRobustEstimator` and `RobustSinglePoint3DTriangulator`). Each
  builds one local `innerEstimator` in `estimate()` and calls `setConfidence`, `setMaxIterations` and
  `setProgressDelta` on it, inside `estimateLocked(...)`, which translates the `irurueta-numerical` exceptions.
- `calibration/CameraCalibrator.java`: owns `homographyEstimator` and `iacEstimator`. `internalSetHomographyMethod` and
  `internalSetImageOfAbsoluteConicMethod` recreate them when the method changes and copy the previous settings.
- `calibration/RadialDistortionCameraCalibrator.java`: owns `distortionEstimator`; `internalSetDistortionMethod` does the
  same. It is the parent of `AlternatingCameraCalibrator` and `ErrorOptimizationCameraCalibrator`.
- `ErrorOptimizationCameraCalibrator.isFitConverged()` Javadoc advises calibrating the same data again.
- Tests in `src/test/java/com/irurueta/ar/calibration/`: `ErrorOptimizationCameraCalibratorTest` has the retry loops of
  `testFitIsRunAndImprovesReprojectionError`, `testFitIgnoresOutliers` and
  `testFittingProgressAdvancesBeforeConvergence`. `CalibrationSimulation.createCalibrator()` builds the calibrator.
  `ErrorOptimizationCameraCalibratorBenchmarkTest` (opt-in, `-Dbenchmark=true`) retries non-converged runs on the same
  data and measures the reference row of the grid twice to show the run-to-run spread; both need a different estimator
  seed once seeded.
- Docs: `docs/modules/ROOT/pages/calibration/camera-calibration.adoc`, "Performance and convergence" (says that the
  estimators cannot be seeded, twice), `docs/modules/ROOT/pages/whats-new.adoc`,
  `docs/modules/ROOT/pages/estimation/robust-vs-nonrobust.adoc`.
- Precedent: `.archive/implementation_plan_55.md` (same tests, benchmark and docs section).

## Implementation steps

### Group 1 — Seed the robust estimators

Parallelizable: yes — each task touches only the files of its own package

- [x] Task 1. Seed the estimators of `calibration/estimators` _(java)_ — base + 10 estimators + 10 tests; estimators 95-100% line coverage, base 86% line/96% branch; mutation check confirmed.
  - [x] Task 1.1. In `RobustEstimatorBase.java`, add `protected Long seed;` and its accessors, with Javadoc stating:
    `null` (default) means unseeded sampling; a non-null seed is applied again at the start of every estimation, so the
    same seed and data always give the same result.
    ```java
    public Long getSeed() { return seed; }

    public void setSeed(final Long seed) throws LockedException {
        checkNotLocked();
        this.seed = seed;
    }
    ```
    Mention the seed in the class Javadoc list of settings.
  - [x] Task 1.2. In the 10 `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}{ImageOfAbsoluteConic,DualAbsoluteQuadric}RobustEstimator`
    classes, add `innerEstimator.setSeed(seed);` after `innerEstimator.setProgressDelta(progressDelta);`.
  - [x] Task 1.3. In each of the 10 matching test classes add `testGetSetSeed` (default `null`, set a value, set `null`
    back), a `LockedException` assertion for `setSeed` next to the existing locked-setter assertions, and
    `testEstimateWithSeed`: on noisy data with outliers, two estimations with the same seed give exactly equal results
    and the same number of iterations. Check that the test fails when the forwarding line is removed (choose data
    whose unseeded results differ between runs).
- [x] Task 2. Seed the estimators of `epipolar/estimators` _(java)_ — 96-100% line coverage, base 88%/100%; mutation check confirmed.
  - [x] Task 2.1. Same change as Task 1.1 in `epipolar/estimators/RobustEstimatorBase.java`. Keep the three copies
    identical apart from the package.
  - [x] Task 2.2. Forward the seed in the 5 `*FundamentalMatrixRobustEstimator` classes.
  - [x] Task 2.3. Same tests as Task 1.3 in the 5 matching test classes.
- [x] Task 3. Seed the triangulators of `sfm` _(java)_ — 100% line coverage, base 86%/96%; mutation check confirmed.
  - [x] Task 3.1. Same change as Task 1.1 in `sfm/RobustEstimatorBase.java`.
  - [x] Task 3.2. Forward the seed in the 5 `*RobustSinglePoint3DTriangulator` classes.
  - [x] Task 3.3. Same tests as Task 1.3 in the 5 matching test classes.

### Group 2 — Seed the calibrators

Parallelizable: yes (single task; depends on Group 1)

- [x] Task 4. Add the seed to the camera calibrators _(java)_ — CameraCalibrator 93.6% line/85.9% branch, RadialDistortionCameraCalibrator 96.6%/97.9%, ErrorOptimizationCameraCalibrator 89.7%/80.7%; tests in AlternatingCameraCalibratorTest and ErrorOptimizationCameraCalibratorTest; no new Checkstyle/PMD/SpotBugs issues; site build BUILD SUCCESS.
  - [x] Task 4.1. In `CameraCalibrator`, add `protected Long seed;`, `getSeed()` and `setSeed(Long)`. `setSeed` throws
    `LockedException` while locked, stores the value and forwards it to `homographyEstimator` and `iacEstimator`.
    In `internalSetHomographyMethod` and `internalSetImageOfAbsoluteConicMethod`, copy the seed of the replaced
    estimator to the new one together with its other settings.
  - [x] Task 4.2. In `RadialDistortionCameraCalibrator`, override `setSeed` to call `super.setSeed(seed)` and then
    `distortionEstimator.setSeed(seed)`. Copy the seed in `internalSetDistortionMethod` in the same way.
  - [x] Task 4.3. Javadoc: `setSeed` lists the estimators reached and says that a seeded calibration repeated on the same
    data gives the same result. Update `ErrorOptimizationCameraCalibrator.isFitConverged()`: to try again when it
    returns false, set another seed, or `null`, before calibrating.
  - [x] Task 4.4. Tests in `AlternatingCameraCalibratorTest` and `ErrorOptimizationCameraCalibratorTest`:
    - `testGetSetSeed`: default `null` in the calibrator and its three estimators; a set value reaches the three;
      `null` clears them;
    - the seed is kept after changing each of the three robust methods;
    - `setSeed` throws `LockedException` while calibrating (next to the existing locked assertions);
    - `testCalibrateWithSameSeedIsReproducible`: two calibrators with the same seed and samples, and a second
      `calibrate()` on the first one, give exactly equal intrinsic parameters and `k1`, `k2`; for
      `ErrorOptimizationCameraCalibrator`, also equal `getFitPasses()`. Use `CalibrationSimulation` with 12 views.
  - [x] Task 4.5. Run the Javadoc site build required by `CLAUDE.md`, through the `iru-gate-runner` agent.

### Group 3 — Use the seed in the tests and the benchmark

Parallelizable: yes — Task 5 edits `ErrorOptimizationCameraCalibratorTest.java`, Task 6 edits
`ErrorOptimizationCameraCalibratorBenchmarkTest.java`; neither edits `CalibrationSimulation.java` (depends on Group 2)

- [x] Task 5. Remove the retry loops _(java)_ — done; fixed estimator seed 4 (`ESTIMATOR_SEED`); test class run 3 times: 49 tests, 0 failures each; full suite 1231 tests, 0 failures, 3 skipped benchmarks.
  - [x] Task 5.1. In `testFitIsRunAndImprovesReprojectionError`, `testFitIgnoresOutliers` and
    `testFittingProgressAdvancesBeforeConvergence`, remove the loop, call `calibrator.setSeed(...)` with a named
    constant, and keep every assertion. Keep the simulation seeds (1, 5 and 5).
  - [x] Task 5.2. Replace the comments about estimators that cannot be seeded with one saying why the seed is fixed.
    Prefer a seed that converges well before the iteration limit, so that small floating-point differences between
    platforms do not break the test.
  - [x] Task 5.3. Run the test class 3 times and then the full suite, through the `iru-gate-runner` agent.
- [x] Task 6. Seed the benchmark _(java)_ — done; benchmark test only changed (not run in `mvn test`).
  - [x] Task 6.1. In `ErrorOptimizationCameraCalibratorBenchmarkTest`, add an estimator seed parameter to both `run`
    methods and call `calibrator.setSeed(...)`. By default use the simulation seed.
  - [x] Task 6.2. `nonConvergenceRate`: each retry on the same data uses a different estimator seed (for example
    `seed + NON_CONVERGENCE_RUNS * (attempt + 1L)`). Add the passes of every run, or a digest of them, to the output, so
    that two runs can be compared.
  - [x] Task 6.3. `defaultsGrid`: every row uses the same estimator seeds, so rows differ only by their settings. The
    repeated reference row uses other estimator seeds, so it still shows the spread caused by the initial estimate.
    Update its label and comment.
  - [x] Task 6.4. Run `nonConvergenceRate` twice and check that the counts and passes are identical (times differ).
    Run `defaultsGrid` once. Run them in the background, since they take tens of minutes. Do not rerun
    `timeAndConvergenceVsViews` (over an hour). Keep the generated Markdown for Task 7 and note the key numbers here. — done. `nonConvergenceRate` run twice: tables byte-identical (not converged 12 views 2/100, 20 views 2/100; total passes 57072 and 46910; digests dd8bb181 and 49c2345f; retries converge 2/2 each). `defaultsGrid` (20 views, 30 seeds, same estimator seeds per row): reference 1e-12/1000 had 1 non-converged, median 184 passes, f err 0.9315%, pp 4.92 px, k1 2.17%; rule winner now 1e-04/1000 (1 non-converged, 141 passes, 2.1 s median vs 3.9 s); repeated reference with other estimator seeds: 1 non-converged, 218 passes, f err 0.6621%, so the spread of the initial estimate exceeds the 1% rule margin. Defaults NOT changed (plan decision).

### Group 4 — Documentation

Parallelizable: yes (single task; depends on the numbers of Group 3)

- [x] Task 7. Document the setting — CHANGELOG.md, camera-calibration.adoc, whats-new.adoc, robust-vs-nonrobust.adoc; grep clean, Antora build and `mvn site` BUILD SUCCESS.
  - [x] Task 7.1. `CHANGELOG.md` `[Unreleased]`, **Added**: `getSeed()` / `setSeed(Long)` in the robust estimators and in
    `CameraCalibrator`, including the radial distortion estimator, `null` by default (#59).
  - [x] Task 7.2. `camera-calibration.adoc`, by running `/iru-update-docs`: describe `setSeed` with a short example. In
    "Performance and convergence", remove the sentences saying that the calibrator cannot seed its estimators and that
    the tests retry; update the grid and the non-convergence numbers with those of Task 6.4; say that the table of
    times per number of views was measured before seeding; and explain that retrying needs another seed or `null`. If
    the seeded grid no longer favours the current defaults, say so plainly without changing them.
  - [x] Task 7.3. `whats-new.adoc` Unreleased entry, and one sentence about the seed in `robust-vs-nonrobust.adoc`.
  - [x] Task 7.4. Check that `grep -rniE 'cannot (be seeded|seed)|do not pass a seed' docs/modules src` finds nothing, that the
    Antora build passes and that the `CLAUDE.md` site build ends in `BUILD SUCCESS`.
