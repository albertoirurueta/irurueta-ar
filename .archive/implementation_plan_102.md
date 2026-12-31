# Add reconstruction benchmarks and record a performance baseline

## Task summary

#80 lists memory and CPU candidates found by reading the code, but none has been measured. This work adds opt-in
benchmarks (a many-view reconstruction and four micro-benchmarks), profiles the reconstruction with Java Flight
Recorder, and records the results as the baseline that #105 to #109 compare against. It only measures: nothing in
`src/main/java` changes.

Source: GitHub issue #102
Base branch: develop
Evidence: cli,text; target: pr

Decided by the user (issue #102, "Decisions"):

- 5 warm-up and 9 measured runs per variant, median reported.
- Peak heap in the same JVM, with the peaks of the memory pools reset before each variant.
- Two profiles: in-memory storage and file storage, both with covariances kept and no adjustment.
- The reference environment is the development machine, recorded with the baseline.

Choices made, open to change during review:

- **Duration: about one hour for the default run.** Measured before planning with one reconstruction per variant at
  200 views and 5,000 points (see "Current code state"): one pass over the 16 variants takes roughly 4 to 5 minutes,
  times 14 passes. The final adjustment without local adjustment dominates (26 to 48 s per reconstruction). The issue
  sets no maximum duration.
- **The profile is recorded from the test with the `jdk.jfr` API**, not with `-XX:StartFlightRecording` in Surefire's
  `argLine`. `pom.xml` builds that `argLine` from `@{argLine}`, which Surefire resolves from the project properties, so
  overriding it from the command line is fragile. The API also leaves the warm-up and the start of the JVM out of the
  recording. This meets R6 with a plain `mvn test -Dtest=...` command and no new system property.
- **Time per view** is the time of each `processOneView()` call that processes a view. The last call, which finds no
  more views and runs the final adjustment, only counts in the total time.
- **Peak heap includes garbage not yet collected**: it is the sum of the peaks of the heap pools. The documentation
  page says so, because #105 compares against it.
- **`FundamentalMatrixBenchmarkTest` lives in the `sfm` test package**, to reuse `SequenceScene`, which is
  package-private.
- **Shared code goes to a new public test helper `com.irurueta.ar.BenchmarkHelper`** (like `SerializationHelper`), with
  its own `BenchmarkHelperTest` that runs in the default build.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1). `mvn test -Dtest=SparseReconstructionBenchmarkTest -Dbenchmark=true -P '!extras'` ends in `BUILD SUCCESS` and writes `target/benchmark/sparse-reconstruction.md`, whose header states 200 views, 5,000 points, 5 warm-up and 9 measured runs, and whose table has the columns total time, median time per view, maximum time per view, peak heap and temporary file size." | cli: that command, full default run | Task 2, Task 7.2 | cli |
| 2 | "AC2 (R1). the same command with `-Dbenchmark.views=20 -Dbenchmark.points=500` reports 20 views and 500 points in the table; `-Dbenchmark.views=1` fails with a message saying that at least 2 views are required, and `-Dbenchmark.points=0` or a non-numeric value fails with a message naming the property." | unit test `BenchmarkHelperTest` + cli: the commands | Task 1, Task 2, Task 7.1 | cli |
| 3 | "AC3 (R2). the table has one row per variant: 2 storages x 2 covariance settings x 4 adjustment settings = 16 rows; peak heap is greater than 0 in every row and temporary file size is 0 only in the in-memory rows." | cli: read the table; both conditions are also asserted in the benchmark | Task 2, Task 7.2 | cli |
| 4 | "AC4 (R3). `mvn test -Dtest='*BenchmarkTest' -Dbenchmark=true -P '!extras'` writes `fundamental-matrix.md` (5 rows), `triangulation.md` (9 rows), `bundle-adjustment.md` (rows for 10, 50 and 200 views) and `file-storage.md` (rows for write, ordered read and random read of points and of samples)." | cli: the benchmark classes run one after another | Task 3, Task 4, Task 5, Task 6, Task 7.3 | cli |
| 5 | "AC5 (R4, R5). `mvn clean test -P '!extras'` without the property reports the new benchmark tests as skipped and creates no file under `target/benchmark/`." | cli: that command | Task 7.1 | cli |
| 6 | "AC6 (R6). a comment in #80 has the four top-10 tables (CPU and allocation, for the in-memory and the file storage profile)" | manual: the output of a profiling session | Task 2.4, Task 8 | none |
| 7 | "AC7 (R7). `npm run build` in `docs` prints no `WARN` or `ERROR` line; `sfm/performance.adoc` is listed in `docs/modules/ROOT/nav.adoc` and contains one table per benchmark of R1 to R3 and a line with JDK version, CPU model and maximum heap." | cli: documentation build + review of the page | Task 9 | cli |
| 8 | "AC-DOC. Functional documentation: Antora module ROOT; pages: `sfm/performance.adoc` (new); content: configuration, figures; formats: AsciiDoc tables only, no diagrams." | `/iru-update-docs` | Task 9 | none |

## Current code state

- **Existing benchmarks** (opt-in with `@EnabledIfSystemProperty(named = "benchmark", matches = "true")`, results as
  Markdown under `target/benchmark/`): `src/test/java/com/irurueta/ar/sfm/SparseReconstructionUncertaintyBenchmarkTest.java`
  (20 views, 2,000 points, 6 views per point, 0.5 px, `WARM_UP_RUNS = 5`, `MEASURED_RUNS = 9`, median) and
  `src/test/java/com/irurueta/ar/calibration/ErrorOptimizationCameraCalibratorBenchmarkTest.java` (about 12 minutes).
  Neither is changed.
- **Helpers to reuse** in `src/test/java/com/irurueta/ar/sfm/` (all package-private):
  - `SequenceScene.builder().views().points().viewsPerPoint().noise().seed().displacedFraction()`, with
    `createViewSamples(view)`, `getTrueCameras()`, `getTruePoints()`.
  - `SequenceViews.configure(configuration, scene)` (seeded, essential matrix, EPnP) and
    `SequenceViews.supply(listener, scene)` for a stub-only listener mock.
  - `BundleAdjustmentScene.builder()` with `createInput()`, which returns new instances on every call.
- **Processing loop**: `BaseSparseReconstructor.start()` is a loop over `processOneView()`. The call that finds no more
  views runs the final adjustment, ends the process and returns false.
- **Settings**: `setPointsCovarianceKept`, `setInitialCamerasCovarianceKept`, `setAdditionalCamerasCovarianceKept`,
  `setLocalAdjustmentEnabled`, `setFinalAdjustmentEnabled` in `BaseSparseReconstructorConfiguration`.
- **Seeds**: `epipolar/estimators/RobustEstimatorBase` and `sfm/RobustEstimatorBase` have `setSeed(Long)`.
- **Probe made before planning** (Apple M5, OpenJDK 21.0.10, `-Xmx4g`, several processes at once, so indicative only).
  Every variant tried at 200 views and 5,000 points finished with all the views:

  | Variant | Cold | Second run |
  |---|---|---|
  | in memory, covariances | 10.0 s | |
  | in memory, no covariances | 3.1 s | |
  | in memory, covariances, local | 16.0 s | |
  | in memory, covariances, final | 60.5 s | 48.1 s |
  | in memory, no covariances, final | 36.4 s | 26.2 s |
  | in memory, covariances, local and final | 23.9 s | |
  | files, covariances | 9.0 s | 4.1 s |
  | files, no covariances | 2.4 s | 2.2 s |
  | files, covariances, local and final | 25.1 s | 15.7 s |

- **Flight Recorder**: `jfr view hot-methods <file>` and `jfr view allocation-by-site <file>` work with this JDK. `jfr`
  is not on the `PATH`; it is in the `bin` directory of the Java home.
- **Documentation**: `docs/modules/ROOT/pages/sfm/` has `bundle-adjustment.adoc`, `structure-from-motion.adoc` and
  `uncertainty.adoc` (section "Time and disk cost" is the model for reporting measurements).
- **Baselines in `CLAUDE.md`**: 4885 tests, 6 skipped. This work adds 6 opt-in tests, so 12 are skipped, plus the tests
  of `BenchmarkHelperTest`, which run.
- **Conventions**: `CLAUDE.md` and `.claude/skills/iru-java-code-one-task/reference/`: Javadoc on every test type,
  method, field and constant, named constants, `final var`, JUnit assertions, Mockito mocks, no `System.out`, Apache
  license header. `checkstyle-test.xml` must stay at 0 findings.

## Implementation steps

### Group 1 — Shared helper

Parallelizable: yes (single task)

- [x] Task 1. Add the test helper `BenchmarkHelper` _(java)_ — BenchmarkHelper.java and BenchmarkHelperTest.java (13 tests pass; full suite 5223 run, 0 failures, 6 skipped; 0 checkstyle-test findings; test classes are not measured by JaCoCo).
  - [x] Task 1.1. Create `src/test/java/com/irurueta/ar/BenchmarkHelper.java`: a public final class with a private
    constructor and these static members:
    - `WARM_UP_RUNS = 5` and `MEASURED_RUNS = 9`.
    - `int intProperty(String name, int defaultValue, int minimum, String unit)`: reads a system property. Not set gives
      the default. A value that is not an integer throws `IllegalArgumentException` with a message that names the
      property and the value. A value below the minimum throws it with a message such as
      `benchmark.views: at least 2 views are required, but was 1`.
    - `double median(double[] values)`: does not modify the array. Throws `IllegalArgumentException` when it is empty.
    - `double medianSeconds(Runnable operation)`: runs the operation `WARM_UP_RUNS` times, then `MEASURED_RUNS` times
      measured with `System.nanoTime()`, and gives the median.
    - `<T> double medianSeconds(Supplier<T> preparation, Consumer<T> operation)`: the same for a benchmark that needs new
      data for each run. Only the operation is timed.
    - `void resetPeakHeap()`: `System.gc()` and `resetPeakUsage()` on every heap `MemoryPoolMXBean`.
    - `long peakHeapBytes()`: sum of `getPeakUsage().getUsed()` of the heap pools.
    - `String environment()`: `os.arch`, `java.vm.name`, `java.version`, available processors and
      `Runtime.getRuntime().maxMemory()` in MB. The CPU model is not available from Java, so it is added by hand in the
      documentation.
    - `void write(String fileName, String markdown)`: creates `target/benchmark/`, writes the file in UTF-8 and logs it.
      Throws `IOException`.
  - [x] Task 1.2. Create `src/test/java/com/irurueta/ar/BenchmarkHelperTest.java`, which runs in the default build:
    `intProperty` when not set, valid, equal to the minimum, below the minimum (message contains the property name and
    "at least 2 views are required") and not numeric (message contains the property name); `median` of an odd number of
    unsorted values, without modifying them, and of an empty array; `medianSeconds` calls the operation 14 times (verify
    a mock) and prepares new data for each run; `peakHeapBytes` is positive after `resetPeakHeap`; `environment` contains
    the Java version. Use property names of the test and clear them in `@AfterEach`. Do not test `write` by writing under
    `target/benchmark/` (AC5 requires that no file appears there): give it a package-private overload that takes the
    directory, and test that one with `@TempDir`.

### Group 2 — Benchmarks

Parallelizable: yes — each task creates one new file and only depends on Task 1. The benchmarks are not run at full size
in this group.

- [x] Task 2. Add `SparseReconstructionBenchmarkTest` _(java)_ — SparseReconstructionBenchmarkTest.java; both tests run through Maven at 20 views/500 points (16 rows, two non-empty .jfr) and the views=1, points=0, points=abc failures checked. Skipped by default (full suite 5229 run, 0 failures, 12 skipped); 0 checkstyle-test findings; test classes are not measured by JaCoCo. Full-size run pending (Group 3).
  - [x] Task 2.1. Create `src/test/java/com/irurueta/ar/sfm/SparseReconstructionBenchmarkTest.java`, opt-in as the
    existing benchmarks, with the commands in its Javadoc. Read `benchmark.views` (default 200, minimum 2) and
    `benchmark.points` (default 5,000, minimum 1) with `BenchmarkHelper.intProperty` inside the test methods, not in
    static fields, so that the failure shows the message and not an `ExceptionInInitializerError`. Scene: `min(6, views)`
    views per point, 0.5 px of noise.
  - [x] Task 2.2. Define the 16 variants with a private record
    `Variant(boolean files, boolean covariances, boolean local, boolean last)`. In-memory storage or
    `TemporaryFileReconstructionStorage` with cameras, points and samples on disk in a `@TempDir`; the three covariance
    settings together; local and final adjustment.
  - [x] Task 2.3. `processOneView_whenVariantsChange_recordsTimeHeapAndDiskUse`: 5 warm-up passes and 9 measured passes
    over all the variants in turns, as the existing benchmark does, so that a change of the load of the machine affects
    all of them. For each measured run: `resetPeakHeap()`, loop over `processOneView()` timing each call, total time,
    median and maximum of the calls that processed a view, `peakHeapBytes()`, and size of the files before closing the
    storage. Report the median of the 9 runs of each figure. Assert `isFinished()`, that all the views were accepted, that
    peak heap is positive, and that the size of the files is positive only with files. Write
    `target/benchmark/sparse-reconstruction.md`: a header with views, points, views per point, noise, warm-up and measured
    runs and `environment()`, and 16 rows with the variant, total time (s), median time per view (ms), maximum time per
    view (ms), peak heap (MB) and temporary files (MB).
  - [x] Task 2.4. `processOneView_whenProfiled_recordsFlight`: for in-memory storage and for file storage, with
    covariances and no adjustment, warm up `WARM_UP_RUNS` times and then record `MEASURED_RUNS` reconstructions with
    `new Recording(Configuration.getConfiguration("profile"))`, dumped to `target/benchmark/sparse-reconstruction-memory.jfr`
    and `target/benchmark/sparse-reconstruction-files.jfr`. Assert that both files are not empty.
- [x] Task 3. Add `FundamentalMatrixBenchmarkTest` _(java)_ — FundamentalMatrixBenchmarkTest.java; 5 rows. Smoke run on a reduced-size copy (1 warm-up, 1 measured run); skipped by default (full suite 5229 run, 0 failures, 12 skipped); 0 checkstyle-test findings; test classes are not measured by JaCoCo. Full-size run pending (Group 3).
  - [x] Task 3.1. Create `src/test/java/com/irurueta/ar/sfm/FundamentalMatrixBenchmarkTest.java`:
    `estimate_whenRobustMethodChanges_recordsTime`. 500 matches from a `SequenceScene` of 2 views, 500 points and 2 views
    per point with 0.5 px of noise. Displace the points of 20% of the matches in one view (100 matches exactly), instead of
    20% of the samples, which would spoil up to 40% of the matches. For each `RobustEstimatorMethod`, build the estimator
    with `FundamentalMatrixRobustEstimator.create(method)` and its defaults, set a fixed seed, and quality scores where the
    method needs them (higher for matches that are not displaced). Assert that the estimation gives a matrix.
  - [x] Task 3.2. Write `target/benchmark/fundamental-matrix.md` with 5 rows: method and median time (ms).
- [x] Task 4. Add `TriangulationBenchmarkTest` _(java)_ — TriangulationBenchmarkTest.java; 9 rows. Smoke run on a reduced-size copy (1 warm-up, 1 measured run); skipped by default (full suite 5229 run, 0 failures, 12 skipped); 0 checkstyle-test findings; test classes are not measured by JaCoCo. Full-size run pending (Group 3).
  - [x] Task 4.1. Create `src/test/java/com/irurueta/ar/sfm/TriangulationBenchmarkTest.java`:
    `triangulate_whenTrackLengthAndTriangulatorChange_recordsTime`. Tracks of 2, 3 and 10 views of 1,000 points of a
    `SequenceScene` with 0.5 px of noise, and three triangulators: `LMSEHomogeneousSinglePoint3DTriangulator`,
    `LMSEInhomogeneousSinglePoint3DTriangulator` and `RobustSinglePoint3DTriangulator.create()` (PROMedS, seeded, equal
    quality scores). A run triangulates the 1,000 points. Prepare points and normalized cameras before timing.
  - [x] Task 4.2. Write `target/benchmark/triangulation.md` with 9 rows: views of the track, triangulator and median time
    per point (µs).
- [x] Task 5. Add `BundleAdjustmentBenchmarkTest` _(java)_ — BundleAdjustmentBenchmarkTest.java; 3 rows. Smoke run on a reduced-size copy (1 warm-up, 1 measured run); skipped by default (full suite 5229 run, 0 failures, 12 skipped); 0 checkstyle-test findings; test classes are not measured by JaCoCo. Full-size run pending (Group 3).
  - [x] Task 5.1. Create `src/test/java/com/irurueta/ar/sfm/BundleAdjustmentBenchmarkTest.java`:
    `adjust_whenViewCountChanges_recordsTime`. `BundleAdjustmentScene` with 10, 50 and 200 views, 1,000 points seen by 6
    views each and 0.5 px of noise, adjusted by an `InMemoryBundleAdjuster` with the default configuration. Each run gets a
    new `createInput()`, created outside the measured time. Assert that the final error is lower than the initial one.
  - [x] Task 5.2. Write `target/benchmark/bundle-adjustment.md` with 3 rows: views, median time (s), passes and whether it
    converged.
- [x] Task 6. Add `FileStorageBenchmarkTest` _(java)_ — FileStorageBenchmarkTest.java; 6 rows. Smoke run on a reduced-size copy (1 warm-up, 1 measured run); skipped by default (full suite 5229 run, 0 failures, 12 skipped); 0 checkstyle-test findings; test classes are not measured by JaCoCo. Full-size run pending (Group 3).
  - [x] Task 6.1. Create `src/test/java/com/irurueta/ar/sfm/FileStorageBenchmarkTest.java`:
    `putAndGet_whenOrderChanges_recordsTime`. `TemporaryFileReconstructionStorage` in a `@TempDir`, with points and samples
    on disk and the default caches (10,000 each): 10,000 points with a covariance and 10 samples each, one per view, so
    100,000 samples in 10 views. Measure six operations: write points, write samples (one `putSamples` per view), ordered
    read of points (blocks of 1,000 with `getPoints`), ordered read of samples (`getViewSamples`), random read of points
    (single-id `getPoints` in a seeded shuffled order) and random read of samples (`getSample` in a seeded shuffled order).
    Writes use a new storage per run. The cache holds all the points, so before each measured read of points fill it with
    other data or reopen the data in a new storage, so that points are really read from the file; state in the output
    whether the cache was cold.
  - [x] Task 6.2. Write `target/benchmark/file-storage.md` with 6 rows: operation, median time (ms) and time per element
    (µs).

### Group 3 — Measurements

Parallelizable: no — benchmarks must run one at a time on an idle machine, or their times are not comparable. No other
agent, build or test may run meanwhile.

- [x] Task 7. Run the benchmarks and keep the results
  - [x] Task 7.1. Quick checks: `mvn clean test -P '!extras'` (12 skipped, no `target/benchmark/`), then
    `mvn test -Dtest=SparseReconstructionBenchmarkTest -Dbenchmark=true -Dbenchmark.views=20 -Dbenchmark.points=500 -P '!extras'`
    (16 rows, 20 views and 500 points), and the same command with `-Dbenchmark.views=1`, `-Dbenchmark.points=0` and
    `-Dbenchmark.points=abc`, which must fail with the messages of AC2. Add
    `#processOneView_whenVariantsChange_recordsTimeHeapAndDiskUse` to `-Dtest` in the failing cases.
  - [x] Task 7.2. Run `mvn test -Dtest=SparseReconstructionBenchmarkTest -Dbenchmark=true -P '!extras'` in the background
    (about one hour; the profile method adds a few minutes). Check the 16 rows and the header.
  - [x] Task 7.3. Run the four micro-benchmarks one after another and check the number of rows of each file. The two
    existing benchmarks are unchanged, so `-Dtest='*BenchmarkTest'` is not run as a whole.
  - [x] Task 7.4. Copy the results and both `.jfr` files out of `target/`, which `mvn clean` deletes, to a temporary
    folder outside the repository. Record the CPU model, JDK version and maximum heap.
- [x] Task 8. Extract the profiles
  - [x] Task 8.1. With `jfr view --width 200 hot-methods` and `jfr view --width 200 allocation-by-site` on both recordings,
    take the top 10 of each: four tables.
  - [x] Task 8.2. Map each row to the item of #80 it belongs to (with `jfr print --events jdk.ExecutionSample` stack traces
    where the method is generic, such as `SingularValueDecomposer`), or mark it as new. Write the comment to a file outside
    the repository and report its path. Do not post it: it is posted after the user confirms.

### Group 4 — Documentation

Parallelizable: yes (single task)

- [x] Task 9. Document the benchmarks and the baseline — new sfm/performance.adoc (39 table rows checked against the result files), nav.adoc, uncertainty.adoc, whats-new.adoc, CHANGELOG.md and CLAUDE.md; `npm run build` in docs exits 0 with no WARN or ERROR line. Documentation only: no tests, coverage or code-quality checks apply.
  - [x] Task 9.1. Run `/iru-update-docs` for the Antora module ROOT: create `docs/modules/ROOT/pages/sfm/performance.adoc`
    with the content kinds `configuration` (commands, `benchmark`, `benchmark.views`, `benchmark.points`, output files, how
    to extract the profiles with `jfr view`) and `figures` (AsciiDoc tables, no diagrams): one table per benchmark of Tasks 2
    to 6 with the numbers of Task 7, a line with JDK version, CPU model and maximum heap, how time per view and peak heap are
    measured and their limits, the duration of the default run, and that comparisons are only valid on the same machine.
  - [x] Task 9.2. Add the page to `docs/modules/ROOT/nav.adoc` under "Structure from Motion", and link it from the section
    "Time and disk cost" of `sfm/uncertainty.adoc`.
  - [x] Task 9.3. Add an entry to "Added" under `[Unreleased]` in `CHANGELOG.md` and to "Unreleased" in `whats-new.adoc`.
  - [x] Task 9.4. Update the baselines of `CLAUDE.md`: number of tests, 12 skipped, and which classes they belong to.
  - [x] Task 9.5. Run `npm run build` in `docs` and check that it prints no `WARN` or `ERROR` line.
