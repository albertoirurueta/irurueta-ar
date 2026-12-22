# Implementation Plan: Code best practices (Issue #36)

## Task summary

Source: GitHub issue #36
Base branch: develop
Evidence: text; target: pr

Bring `src/main/java` and `src/test/java` in line with the Java conventions of
`.claude/skills/iru-java-code-one-task/reference/` (`mandatory-rules.md`, `code-style.md`, `class-member-ordering.md`,
`testing.md`, `javadoc.md`). Then make Checkstyle check what it can on test sources, and document the rest in
`CLAUDE.md`. The change is behaviour-neutral: no public API change and no numerical result change.

Decided with the user on 2026-12-22:
- **Scope: everything** in the issue, including the parts it suggested as separate tickets: Mockito for callback
  listeners, Javadoc on all test sources, and test classes for the 17 public types that have none.
- **Enforcement**: a report-only `checkstyle-test.xml` for `src/test/java`, reusing the one of irurueta-numerical#57.
- **Reconstructor listeners stay real.** The anonymous `*SparseReconstructorListener` implementations supply the views
  and samples to reconstruct, so they are test inputs. Only pure callback listeners become Mockito mocks.
- **`ErrorOptimizationCameraCalibratorBenchmarkTest` keeps its name** and its opt-in command. Its methods are renamed
  to the pattern and its members reordered.

Choices made on the user's behalf (challenge during review):
- **Mockito 5.25.0** (`mockito-core` + `mockito-junit-jupiter`, test scope), the version irurueta-numerical uses, loaded
  as a Java agent through Surefire's `argLine`.
- **Callback mocks keep the lock checks.** Today each callback counts the call *and* asserts that every setter throws
  `LockedException`. The mock keeps both: `doAnswer(...)` runs the lock-check helper, `verify(...)` replaces the counter.
- **`switch` statements that call setters** become arrow-form `switch` (no value to yield). Those that return a value
  become `switch` expressions.
- **Positional access stays indexed.** Where `get(0)` sits next to `get(1)`/`get(2)`, only change it when it means
  "first element".
- **`SeededReconstructionTest`** (added by #59) covers several classes and has no production class of its name. It is
  kept, with the conventions applied.
- **Randomised tests are not re-seeded.** irurueta-numerical did this in its own ticket scope; issue #36 does not ask for it.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The 10 main and 53 test files above follow the public → private member order; overload groups stay contiguous." (54 test files on `develop`) | Checkstyle main + test, and the scripted method-order check of Task 28 | Task 2–4, Task 5–24, Task 28 | text |
| 2 | "Remaining explicitly typed initialised locals use `final var` (with type witnesses), except the documented exceptions; non-reassigned `var` locals are `final`." | scripted check of Task 28 and code review | Task 2–4, Task 5–24, Task 28 | text |
| 3 | "All test methods match `^[a-z][a-zA-Z0-9]*_when[A-Z][a-zA-Z0-9]*_[a-z][a-zA-Z0-9]*$`; combined get/set tests are split." | `checkstyle-test.xml` `MatchXpath` reports 0 | Task 1, Task 5–24, Task 28 | text |
| 4 | "Old `switch` statements are `switch` expressions; `List.get(0)` uses `getFirst()` where it means "first element"; the non-final test parameter is `final`." | Checkstyle `FinalParameters`; grep for `case …:` and `.get(0)`; review | Task 2–4, Task 5–24, Task 28 | text |
| 5 | "No public API change: in `src/main` only member order, local declarations and `switch` form change." | sorted public/protected signatures (`javap`) identical before and after | Task 2–4, Task 28 | text |
| 6 | "`mvn clean install` passes; Checkstyle, PMD, CPD and SpotBugs stay at 0; JaCoCo coverage does not drop." | full test suite, coverage and quality gates against the Task 1 baseline | Task 1, Task 28 | text |
| 7 | "`mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` ends in `BUILD SUCCESS` (moved members keep valid Javadoc)." | site build | Task 28 | text |
| 8 | "`CLAUDE.md` documents the conventions above." | manual: review `CLAUDE.md` | Task 29 | none |
| 9 | derived: every test class, method, field and constant has Javadoc | `checkstyle-test.xml` Javadoc modules report 0 | Task 1, Task 5–27, Task 28 | text |
| 10 | derived: no test class implements a callback listener; callbacks use Mockito mocks | grep for `class \w+Test implements` returns nothing | Task 1, Task 5–24, Task 28 | text |
| 11 | derived: every public production type except interfaces has its own `*Test` class | scripted comparison | Task 25–27, Task 28 | text |

## Current code state

- Java 21 library, Maven (no wrapper), single module, no UI. 182 production types; 119 test files (about 107,800 lines)
  with 1235 test methods in JUnit Jupiter 5.13.4. No Mockito, no AssertJ. Measured on `develop` @ `80dcac3f`.
- `checkstyle.xml` already has `DeclarationOrder`, `InnerTypeLast`, `FinalParameters` and
  `OverloadMethodsDeclarationOrder`. It runs on `src/main` only. #35 left Checkstyle, PMD, CPD and SpotBugs at 0.
- `pom.xml`: Surefire 3.5.4 has no configuration and there is no `argLine` property; `jacoco-maven-plugin` runs
  `prepare-agent`. `maven-checkstyle-plugin` 3.6.0 is configured under `<build>` with no executions.
- irurueta-numerical's test rules, run against this repository's tests, report **5489** findings:

  | Package | Total | Names | Missing Javadoc (type/method/field) | MagicNumber | Other |
  |---|---|---|---|---|---|
  | root | 6 | 1 | 5 | 0 | 0 |
  | `calibration` | 816 | 152 | 321 | 305 | 38 |
  | `calibration/estimators` | 1406 | 335 | 722 | 342 | 7 |
  | `epipolar` | 376 | 82 | 249 | 41 | 4 |
  | `epipolar/estimators` | 717 | 146 | 419 | 148 | 4 |
  | `epipolar/refiners` | 146 | 37 | 101 | 8 | 0 |
  | `sfm` | 2022 | 482 | 1100 | 414 | 26 |

### Production code to change

- **Member order (10 files)**: `calibration/ErrorOptimizationCameraCalibrator` (14 methods),
  `calibration/CameraCalibratorSample` (5), `epipolar/FundamentalMatrix` (3), `calibration/DualAbsoluteQuadric` (2),
  `epipolar/refiners/RightEpipoleRefiner` (2), and one each in `calibration/AlternatingCameraCalibrator`,
  `sfm/DualImageOfAbsoluteConicInitialCamerasEstimator`, `sfm/EssentialMatrixInitialCamerasEstimator`,
  `sfm/PointsInitialCamerasEstimator`, `sfm/FundamentalMatrixEstimation`. The issue lists the method names.
- **Old-style `switch` (11)**: `calibration/CameraCalibrator:862,1005`,
  `calibration/RadialDistortionCameraCalibrator:193`, `calibration/estimators/ImageOfAbsoluteConicEstimator:342,370`
  (both return a value), `sfm/BaseSparseReconstructor:598,659,720,902`, `sfm/FundamentalMatrixEstimation:254,333`.
- **`if`/`else if` that select by equality (2)**: `sfm/PlanarBestFundamentalMatrixEstimatorAndReconstructor:734,758`
  compare `homographyEstimator.getMethod()` with enum constants. The other 14 chains test unrelated conditions and stay.
- **Type inference**: `calibration/estimators/SingleHomographyPinholeCameraEstimator:241`,
  `sfm/DualImageOfAbsoluteConicInitialCamerasEstimator:753`. `calibration/CameraCalibratorSample:281` needs its
  `Point2D` supertype and stays. `final` is missing on 10 never-reassigned `var` locals: `sfm/BaseSparseReconstructor`
  (3), `epipolar/FundamentalMatrix` (3: `:268,271,274`), `sfm/BasePairedViewsSparseReconstructor` (2),
  `sfm/BaseTwoViewsSparseReconstructor` (1), `calibration/RadialDistortionCameraCalibrator` (1).
- **First-element access**: `calibration/estimators/ImageOfAbsoluteConicSolver:293`,
  `epipolar/estimators/SevenPointsFundamentalMatrixEstimator:410,444`. `CameraCalibratorSample:480,482` is positional.

### Test code to change

- **Listeners**: 51 test classes implement a callback listener (2 in `calibration`, 18 in `calibration/estimators`, 4 in
  `epipolar`, 10 in `epipolar/estimators`, 3 in `epipolar/refiners`, 14 in `sfm`). Current shape:
  ```java
  @Override
  public void onEstimateStart(final ImageOfAbsoluteConicRobustEstimator estimator) {
      estimateStart++;
      testLocked((LMedSImageOfAbsoluteConicRobustEstimator) estimator);
  }
  ```
  Anonymous callback listeners also exist in `ErrorOptimizationCameraCalibratorTest` (2),
  `ImageOfAbsoluteConicEstimatorTest`, `SinglePoint3DTriangulatorTest` and `CorrectorTest`.
- **Test subclasses**: `CustomPointColorData` in `sfm/{PointColorDataTest,ReconstructedPoint3DTest,Sample2DTest}`.
- **Combined get/set tests**: about 708.
- **Locals**: 26 typed objects, 23 typed primitives, 39 `var` without `final`, 3 `for (int …)`, 1 typed enhanced-for.
- **Public types without a test (17)**: listed in Group 6.

## Implementation steps

General rules for every task:
- Behaviour-neutral. Never change a public/protected signature, a `throws` clause or a numerical expression. Move
  members whole, with their Javadoc and comments.
- **Test names**: `method_whenCondition_expectedResult`; `constructor_…` for constructors. Split `testGetSetX` into
  `getX_whenDefault_returnsDefaultValue`, `setX_whenValid_updatesValue`, and, when that branch exists,
  `setX_whenLocked_throwsLockedException` and `setX_when<Invalid>_throwsIllegalArgumentException`. Use descriptive
  conditions, never numbers.
- **No assertion is lost.** Every assertion of the original test must exist in one of the resulting tests. Each test
  task reports the number of test methods and assertions per file before and after. A lower assertion count must be
  explained (for example, counters replaced by `verify`).
- **Every test-class task covers**: member order (constants, fields, lifecycle, tests, private helpers, nested types),
  `final var`, `final` parameters, `getFirst()`/`getLast()`, named constants for the magic numbers that
  `checkstyle-test.xml` reports, Javadoc on every class/method/field/constant/helper, and Mockito for callback listeners:
  ```java
  @ExtendWith(MockitoExtension.class)
  class LMedSImageOfAbsoluteConicRobustEstimatorTest {
      /** Listener notified by the estimators under test. */
      @Mock
      private ImageOfAbsoluteConicRobustEstimatorListener listener;

      doAnswer(invocation -> {
          assertLocked(invocation.getArgument(0));
          return null;
      }).when(listener).onEstimateStart(any());
      ...
      verify(listener).onEstimateStart(estimator);
      verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
  ```
  Keep the exactness of the old counters: `assertEquals(1, estimateStart)` becomes `verify(listener)`, and
  `assertTrue(estimateNextIteration > 0)` becomes `atLeastOnce()`. When a test repeats the estimation in a loop, create
  the mock inside the loop or call `clearInvocations(listener)` where the old code called `reset()`. Helpers named
  `testLocked`/`checkLocked` become `assertLocked`.
- Do not change seeds, tolerances, iteration counts or retry loops.
- **Files over 2000 lines** are edited section by section. Never rewrite one from memory, and never run a blind
  regular-expression rewrite over it without reviewing the diff.
- Tasks compile their own files. Group validation runs once per group through `iru-java-code-one-task-group`. A single
  test class is run through `iru-gate-runner`:
  `Agent({description: "Run tests for <Class>", subagent_type: "iru-gate-runner", prompt: "Invoke Skill({skill: \"iru-java-test\", args: \"<Class>\"}) and report a compact summary"})`.
- Never run two Maven builds at once on the same `target/` directory. To run parts of the suite in parallel, give each
  its own copy of the working tree under a temporary directory.
- If a randomised test fails, re-run that class alone before treating it as a regression, and report it either way.

### Group 1 — Build infrastructure (Parallelizable: yes — single task)

- [x] Task 1. Record the baseline, then add Mockito and the test Checkstyle configuration _(java)_
  - [x] Task 1.1. Before any edit, record in this task's note: number of tests, line and branch coverage, Checkstyle, PMD,
    CPD and SpotBugs counts, and the sorted public/protected signatures of all classes (`javap -protected`) saved to a
    temporary file outside the repository, for Task 28.
  - [x] Task 1.2. `pom.xml`: add the test-scoped `org.mockito:mockito-core` and `org.mockito:mockito-junit-jupiter` with a
    `mockito.version` property of `5.25.0`.
  - [x] Task 1.3. `pom.xml`: add an empty `<argLine></argLine>` property (with a comment), `maven-dependency-plugin` 3.8.1
    with the `properties` goal at `initialize` (id `mockito-agent-properties`), and the Surefire configuration
    `<argLine>@{argLine} -javaagent:${org.mockito:mockito-core:jar} -Xshare:off</argLine>`. Verify with
    `mvn clean jacoco:prepare-agent test jacoco:report -Dtest=ARExceptionTest`: no "dynamically loading agent" warning,
    and `target/jacoco.exec` is written.
  - [x] Task 1.4. Create `checkstyle-test.xml` with the content of irurueta-numerical's file (`git -C
    ../irurueta-numerical show origin/develop:checkstyle-test.xml`; that repository is read-only here). Adapt its comments
    to issue #36.
  - [x] Task 1.5. `pom.xml` `<build>`: add the report-only `checkstyle-test` execution to `maven-checkstyle-plugin`
    (`configLocation=checkstyle-test.xml`, `sourceDirectories=${project.build.testSourceDirectory}`,
    `includeTestSourceDirectory=false`, `outputFile=${project.build.directory}/checkstyle-test-result.xml`,
    `failOnViolation=false`). Run `mvn checkstyle:checkstyle@checkstyle-test`: about 5489 findings expected. Check that
    `mvn checkstyle:checkstyle` still reports 0 on `src/main`.

  Note (group validated: Checkstyle, PMD, CPD and SpotBugs all 0 after the `pom.xml` change; no production class
  changed, so per-class coverage and Javadoc do not apply).
  - Baseline on untouched `80dcac3f`: 1239 tests run (1235 methods, 4 extra parameterized invocations), 0 failures, 0 errors,
    3 skipped (benchmark). Line coverage 93.400% (8646/9257), branch 84.113% (2213/2631). Checkstyle 0, PMD 0, CPD 0,
    SpotBugs 0. Assertion calls 18428, test methods 1235.
  - Files in `/private/tmp/claude-501/s/251214889146/scratchpad/`: `javap-baseline.txt` (regenerate with
    `/private/tmp/claude-501/s/251214889146/scratchpad/javap-signatures.sh target/classes <absolute output file>` after `mvn clean compile`),
    `executed-tests-baseline.txt`, `assert-counts-baseline.tsv` (regenerate with
    `python3 /private/tmp/claude-501/s/251214889146/scratchpad/assert-counts.py <repo> <output>`), `checkstyle-test-baseline.xml`.
  - After the `pom.xml` changes: same 1239 tests (identical method list), 0 failures, 3 skipped; line 93.443% (8650/9257),
    branch 84.036% (2211/2631). The few lines and branches of difference come from randomised tests.
    `checkstyle-test`: 5489 findings, as expected; `checkstyle` on `src/main`: 0.
  - Parallel suite (about 160 s with 4 workers): `/private/tmp/claude-501/s/251214889146/scratchpad/run-suite.sh <repo> <label> /private/tmp/claude-501/s/251214889146/scratchpad/split-suite 4`, then
    `python3 /private/tmp/claude-501/s/251214889146/scratchpad/summarize.py /private/tmp/claude-501/s/251214889146/scratchpad/results-<label>`. A new test class must be added to a `split-suite/chunk-*.txt` list.

### Group 2 — Production code (Parallelizable: yes — disjoint packages; depends on Group 1)

Make the member moves first, then the `var`/`switch` changes, so that the diff can be reviewed in two steps. Checkstyle,
PMD, CPD and SpotBugs must stay at 0. If a move joins two duplicated blocks and CPD reports them, extract a
package-private helper instead of using `CPD-OFF`.

- [x] Task 2. `calibration` and `calibration/estimators` _(java)_ — implemented (`ErrorOptimizationCameraCalibrator`,
  `CameraCalibratorSample`, `DualAbsoluteQuadric`, `AlternatingCameraCalibrator`, `CameraCalibrator`,
  `RadialDistortionCameraCalibrator`, `ImageOfAbsoluteConicEstimator`, `ImageOfAbsoluteConicSolver`,
  `SingleHomographyPinholeCameraEstimator`); validated with the group (see note below).
  - [x] Task 2.1. Member order: `ErrorOptimizationCameraCalibrator`, `CameraCalibratorSample`, `DualAbsoluteQuadric`,
    `AlternatingCameraCalibrator`.
  - [x] Task 2.2. `switch`: `CameraCalibrator:862,1005` and `RadialDistortionCameraCalibrator:193` to arrow form
    (`case RANSAC: default:` becomes `default ->`); `ImageOfAbsoluteConicEstimator:342,370` to `return switch (type) {…}`
    with a `yield` in the `WEIGHTED_IAC_ESTIMATOR` block.
  - [x] Task 2.3. `SingleHomographyPinholeCameraEstimator:241` to `final var`; `final` on the
    `RadialDistortionCameraCalibrator` local; `ImageOfAbsoluteConicSolver:293` to `getFirst()`.
- [x] Task 3. `epipolar`, `epipolar/estimators` and `epipolar/refiners` _(java)_ — implemented (`FundamentalMatrix`,
  `RightEpipoleRefiner`, `SevenPointsFundamentalMatrixEstimator`); validated with the group (see note below).
  - [x] Task 3.1. Member order: `FundamentalMatrix` (the three private `internalSet…` methods) and `RightEpipoleRefiner`
    (`refineEpipole`, `setCoordinates`).
  - [x] Task 3.2. `FundamentalMatrix:268,271,274` to `final var`; `SevenPointsFundamentalMatrixEstimator:410,444` to
    `getFirst()`.
- [x] Task 4. `sfm` _(java)_ — implemented; validated with the group (see note below).
  - [x] Task 4.1. Member order: `DualImageOfAbsoluteConicInitialCamerasEstimator`,
    `EssentialMatrixInitialCamerasEstimator`, `PointsInitialCamerasEstimator`, `FundamentalMatrixEstimation`.
  - [x] Task 4.2. `switch` to arrow form: `BaseSparseReconstructor:598,659,720,902`, `FundamentalMatrixEstimation:254,333`.
    Keep the existing `default` behaviour of each one.
  - [x] Task 4.3. `PlanarBestFundamentalMatrixEstimatorAndReconstructor:726-742,752-766`: `if`/`else if` on `getMethod()` to
    `switch` with an empty `default`.
  - [x] Task 4.4. `DualImageOfAbsoluteConicInitialCamerasEstimator:753` to `final var`; missing `final` in
    `BaseSparseReconstructor` (3), `BasePairedViewsSparseReconstructor` (2), `BaseTwoViewsSparseReconstructor` (1).

  Note (group validation, 2026-12-22): 1239 tests run, 3 skipped. One full run was clean; on the final one
  `EssentialMatrixTest#testToFundamentalMatrix` (random input, class unchanged) errored once and passed 3 times alone.
  Line coverage 93.653% (8647/9233), branch 84.024% (2209/2629) against 93.400% / 84.113%; the branch gap is in classes
  with randomised tests. Checkstyle, PMD, CPD and SpotBugs 0; `javap` signatures identical to the baseline; site build
  `BUILD SUCCESS`; license headers already compliant.
  - `BaseSparseReconstructor` had 7 non-final `var` locals, not 3; all are `final` now.
  - The two planar switches use `Objects.requireNonNullElse(getMethod(), LMEDS)` so that a `null` method stays a no-op.
  - The Javadoc audit found 9 undocumented private members in `ImageOfAbsoluteConicSolver`; not added, since `src/main`
    changes are limited to member order, locals and `switch` form.

### Group 3 — Root and calibration tests (Parallelizable: yes — disjoint test files; depends on Groups 1–2)

Each task leaves 0 `checkstyle-test` findings in its files.

- [x] Task 5. `calibration/ErrorOptimizationCameraCalibratorTest` (3869 lines), including its 2 anonymous listeners _(java)_
- [x] Task 6. `calibration/AlternatingCameraCalibratorTest` (3311 lines) _(java)_
- [x] Task 7. Root package and the remaining `calibration` files _(java)_
  - [x] Task 7.1. `ARExceptionTest`, `SerializationHelper` (helper), and all other `calibration/*Test` classes.
  - [x] Task 7.2. `CalibrationSimulation` (helper): fields and constructor before methods, Javadoc.
  - [x] Task 7.3. `ErrorOptimizationCameraCalibratorBenchmarkTest`: move the nested `Run` class last and the private
    helpers below the tests, and rename the 3 methods to the pattern. Keep `@Order`, `@EnabledIfSystemProperty`, the
    settings and the output file. Compile it; do not run the two-hour benchmark.
- [x] Task 8. `calibration/estimators`: `{LMSE,Weighted,}ImageOfAbsoluteConicEstimatorTest`,
  `ImageOfAbsoluteConicRobustEstimatorTest` _(java)_
- [x] Task 9. `calibration/estimators`: `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}ImageOfAbsoluteConicRobustEstimatorTest`,
  including the constant order in the PROSAC class and the non-final parameter in the MSAC class _(java)_
- [x] Task 10. `calibration/estimators`: `{LMSE,Weighted,}DualAbsoluteQuadricEstimatorTest`,
  `DualAbsoluteQuadricRobustEstimatorTest`. The typo `tetIsSetSortWeightsEnabled` in the weighted class goes away with the
  rename _(java)_
- [x] Task 11. `calibration/estimators`: `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}DualAbsoluteQuadricRobustEstimatorTest` _(java)_
- [x] Task 12. `calibration/estimators`: every remaining class (`CameraPoseEstimatorTest`,
  `KruppaDualImageOfAbsoluteConicEstimatorTest`, `SingleHomographyPinholeCameraEstimatorTest`, the exception tests) _(java)_

  Note (group validation, 2026-12-22): Tasks 5 to 12 complete; all 43 changed test files have 0 `checkstyle-test`
  findings. Full suite: 1905 tests run, 0 failures, 0 errors, 3 skipped (benchmark compiled, never run). Line coverage
  93.512% (8634/9233), branch 83.986% (2208/2629), against 93.400% / 84.113% on the Task 1.1 baseline; the lines that
  differ from the earlier runs are reached only by some random inputs (checked by repeating the two calibration
  estimator tests). Totals over all test files: 1235 to 1901 test methods, 18428 to 17895 textual assertion calls
  (repeated default checks moved into helpers, listener counters replaced by `verify`, and the always-true
  `progressChange >= 0` checks dropped or turned into `atLeast(0)`). `src/main` unchanged by this group.
  - `DualImageOfAbsoluteConicTest` constructor test fails about 1 run in 25, also on the unchanged `HEAD` file.

### Group 4 — Epipolar tests (Parallelizable: yes — disjoint test files; depends on Groups 1–2)

- [x] Task 13. `epipolar`: all 18 files, including the listeners of the comparator and corrector tests and the anonymous one
  in `CorrectorTest` _(java)_
  - Done: all 18 files done: 263 test methods, 0 checkstyle-test findings, listeners are Mockito mocks.
- [x] Task 14. `epipolar/estimators`: `{RANSAC,LMedS,MSAC}FundamentalMatrixRobustEstimatorTest` _(java)_
  - Done: 3 files done: 133 test methods (47/43/43), 0 findings.
- [x] Task 15. `epipolar/estimators`: `{PROSAC,PROMedS}FundamentalMatrixRobustEstimatorTest`,
  `FundamentalMatrixRobustEstimatorTest` _(java)_
  - Done: 3 files done: 112 test methods (55/51/6), 0 findings.
- [x] Task 16. `epipolar/estimators`: every remaining class (`SevenPoints…`, `EightPoints…`, `Affine…`, `Planar…`,
  `HomographyDecomposer…`, …), and `epipolar/refiners`: all 3 files _(java)_
  - Done: 9 estimator and 3 refiner files done: 170 test methods (98 + 72), 0 findings.

  Group 4 validation: `checkstyle-test` on all 36 files reports 0 findings. Full suite: 2318 tests run, 0 failures,
  0 errors, 3 skipped. Line coverage 93.512% (8634/9233), branch 84.024% (2209/2629). Epipolar totals: 265 to 678
  test methods, 4175 to 3871 textual assertion calls (repeated default checks moved into helpers, listener counters
  replaced by `verify`). `src/main` unchanged by this group.
  - `HomographyDecomposerTest` checks `isLocked`/`isReady` on its `SingularValueDecomposer` instead of the
    `HomographyDecomposer`. Pre-existing, left unchanged.

### Group 5 — Structure-from-motion tests (Parallelizable: yes — disjoint test files; depends on Groups 1–2)

In Tasks 17 to 20 the anonymous reconstructor listeners stay real classes. Give their methods and any helper fields
Javadoc, and keep their logic unchanged.

- [x] Task 17. `KnownBaselineSparseReconstructorTest` (8905 lines) _(java)_
- [x] Task 18. `SparseReconstructorTest` (7935 lines) _(java)_
- [x] Task 19. `PairedViewsSparseReconstructorTest` (4890 lines), `SeededReconstructionTest` (nested/field/helper order) _(java)_
- [x] Task 20. `TwoViewsSparseReconstructorTest`, `KnownBaselineTwoViewsSparseReconstructorTest` (4000 lines each) _(java)_
- [x] Task 21. `DualImageOfAbsoluteConicInitialCamerasEstimatorTest`, `EssentialMatrixInitialCamerasEstimatorTest`,
  `DualAbsoluteQuadricInitialCamerasEstimatorTest`, `InitialCamerasEstimatorTest`,
  `PlanarBestFundamentalMatrixEstimatorAndReconstructorTest`, `FundamentalMatrixEstimationTest` _(java)_
- [x] Task 22. The five `*SparseReconstructorConfigurationTest` classes _(java)_
- [x] Task 23. All `*SinglePoint3DTriangulatorTest` classes (robust, LMSE, weighted and the two base classes) _(java)_
- [x] Task 24. Every remaining `sfm` test: `EstimatedFundamentalMatrixTest`, `EstimatedCameraTest`, `MatchedSamplesTest`,
  `Sample2DTest`, `ReconstructedPoint3DTest`, `PointColorDataTest` and the exception tests. Replace `CustomPointColorData`
  with a `CALLS_REAL_METHODS` mock, except where the object is serialized: a mock is not reliably serializable, so there
  keep a documented nested subclass _(java)_

Group 5 validation (done): 2907 tests, 0 failures, 3 skipped; line 93.610% (8643/9233), branch 84.443% (2220/2629);
`checkstyle-test` 0 findings over all test sources; `sfm` assertion calls 7594 -> 7575 and test methods 482 -> 1071.
Notes:
  - Assertion drop: counters became `verify` (robust triangulator tests, -2 each). The LMSE (-3 each) and weighted
    (-7 each) triangulator tests repeated the same invalid-argument calls in their "with listener" blocks without passing a
    listener; each check now runs once. Those listener constructors' invalid-argument paths stay untested (pre-existing).
  - Pure no-op listeners of the constructor tests are mocks in `SparseReconstructorTest`, `PairedViews…` and
    `TwoViews…`; `KnownBaselineTwoViews…` keeps a real class in `createIdleListener()`.

### Group 6 — Missing test classes (Parallelizable: yes — new files in disjoint packages; depends on Groups 3–5)

Enum tests assert `values()` and `valueOf(...)`. Abstract classes are tested through
`mock(X.class, withSettings().useConstructor(...).defaultAnswer(CALLS_REAL_METHODS))`, covering their concrete methods and
documented exceptions that subclass tests do not already prove. Where the constructor or type is package-private or
generic, the test lives in the same package.

- [x] Task 25. `calibration` and `calibration/estimators` _(java)_: `CameraCalibratorMethodTest`, `Pattern2DTypeTest`,
  `DualAbsoluteQuadricEstimatorTypeTest`, `ImageOfAbsoluteConicEstimatorTypeTest`
  Note: 4 new test classes, 3 tests each (12 tests); checkstyle-test 0.
- [x] Task 26. `epipolar`, `epipolar/estimators` and `epipolar/refiners` _(java)_: `CorrectorTypeTest`,
  `FundamentalMatrixComparatorTypeTest`, `FundamentalMatrixComparatorTest`, `FundamentalMatrixEstimatorMethodTest`,
  `RightEpipoleRefinerTest`
  Note: 5 new test classes (3, 3, 3, 16, 9 tests; 34 tests); checkstyle-test 0. `RightEpipoleRefinerTest` has no locked
  test (`Refiner.locked` is not settable from here; `HomogeneousRightEpipoleRefinerTest` covers `LockedException`).
- [x] Task 27. `sfm` _(java)_: `InitialCamerasEstimatorMethodTest`, `Point3DTriangulatorTypeTest`,
  `Base{,PairedViews,TwoViews}SparseReconstructorConfigurationTest`,
  `Base{,PairedViews,TwoViews}SparseReconstructorTest` (state, listener, readiness, cancel and not-ready behaviour; whole
  reconstructions are already covered by the concrete classes)
  Note: 8 new test classes (2, 2, 2, 2, 2, 14, 15, 12 tests; 51 tests); checkstyle-test 0. These base classes have no
  `isReady`/not-ready exception, so that behaviour is covered as too few samples or matches.

  Note (group validated): full suite 3004 tests, 0 failures, 0 errors, 3 skipped; line 93.881% (8668/9233), branch
  84.747% (2228/2629); checkstyle-test 0 findings overall. New classes are listed in `split-suite/chunk-11.txt`;
  `src/main` unchanged by this group.

### Group 7 — Final validation and documentation (Parallelizable: no — Task 29 records what Task 28 measures; depends on Groups 2–6)

- [x] Task 28. Full gates _(java)_
  - [x] Task 28.1. Through `iru-gate-runner`: `iru-java-test` (whole suite), `iru-java-coverage` (line and branch not below
    the Task 1.1 baseline) and `iru-java-code-quality` (Checkstyle, PMD, CPD and SpotBugs all 0).
  - [x] Task 28.2. `mvn checkstyle:checkstyle@checkstyle-test` reports 0. Scripted checks, kept outside the repository:
    methods are in public → private order in main and test sources; no `class \w+Test implements …Listener`; no old-style
    `case …:`; no typed initialised local or non-final `var` outside the documented exceptions; every public
    non-interface type has a `*Test`.
  - [x] Task 28.3. The sorted `javap -protected` signatures match the Task 1.1 file.
  - [x] Task 28.4. `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'` and then
    `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` both end in `BUILD SUCCESS`.

  Note (2026-12-22): gates run directly with the scratchpad scripts and Maven.
  - Suite: 3004 run, 0 failures, 0 errors, 3 skipped; merged coverage line 93.978% (8677/9233), branch 84.975%
    (2234/2629). `mvn install`: same totals, line 93.751% (8656/9233), branch 84.861% (2231/2629). Every baseline test
    class is present with at least as many tests.
  - Checkstyle, PMD, CPD, SpotBugs 0; `checkstyle-test` 0 (baseline 5489). `javap` signatures identical. `install` and
    `site` end in `BUILD SUCCESS`.
  - Fixed by the scripted checks, tests only: 3 old-style `switch` in `SeededReconstructionTest`; typed or non-final
    locals in `DualAbsoluteQuadricTest`, `DualImageOfAbsoluteConicTest`, `ImageOfAbsoluteConicTest`,
    `FundamentalMatrixEstimationTest`, `ErrorOptimizationCameraCalibratorTest`,
    `KnownBaselineTwoViewsSparseReconstructorTest`, `SparseReconstructorTest` and
    `RANSACFundamentalMatrixRobustEstimatorTest`. Only documented exception left: `CameraCalibratorSample:281`.
  - Assertion calls 18428 -> 17949.
  - One suite run hung in `KnownBaselineSparseReconstructorTest#start_whenPlanarPointsAndDAQWithTwoViews_reconstructsScene`:
    its `do ... while (!front1 || !front2)` loop sets `failedIter` but never exits. Pre-existing, left unchanged.

- [x] Task 29. Documentation _(untagged)_
  - [x] Task 29.1. `CLAUDE.md`: add a "Code conventions" section that points to
    `.claude/skills/iru-java-code-one-task/reference/` and states: member order (method visibility order is not checked by
    Checkstyle); `final var` with its exceptions (no initialiser, `null`, lambda target, required supertype, numeric
    width); `final` parameters; arrow-form `switch`; `getFirst()`/`getLast()`; no `System.out`; test names, one behaviour
    per test and Javadoc in tests; Mockito for callback listeners, with reconstructor listeners kept as real inputs; one
    `*Test` per public non-interface type.
  - [x] Task 29.2. `CLAUDE.md`: document the Mockito agent `argLine`, the `checkstyle-test` command, and the dated baselines
    of Task 28.
  - [x] Task 29.3. `CHANGELOG.md`, `[Unreleased]`: one entry under `### Changed` for the conventions, Mockito and the test
    Checkstyle configuration (#36). Run `/iru-update-docs` only if a page names a renamed test method; the benchmark class
    and its command do not change.

  Note (2026-12-22): 29.1 and 29.2 are not applied, because `CLAUDE.md` may not be edited by an agent. Apply with
  `git apply /private/tmp/claude-501/s/251214889146/scratchpad/claude-md-conventions.patch`. 29.3 done; no doc page
  names a renamed test method, so `/iru-update-docs` was not run.
