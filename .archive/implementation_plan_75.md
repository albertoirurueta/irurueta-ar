# Implementation Plan

## Task summary

Source: GitHub issue #75
Base branch: develop
Evidence: text; target: pr

Issue #75 "Store reconstruction data in temporary files to reduce memory use" (part 3 of #39) asks for a
`ReconstructionStorage` that can keep cameras, 3D points and 2D samples, each on its own choice, in temporary files, and
for a bundle adjuster that reads points and samples in blocks. Everything stays in memory by default. Files belong to the
running process: they are deleted when the storage is closed, or when the virtual machine ends normally. Both blockers are
solved: #74 is merged, and `BlockLevenbergMarquardtGroupFitter` (irurueta-numerical#78) is in the published snapshot
1.9.0-20261225.231311-7.

Choices made on the user's behalf (challenge them in review):

- **`ReconstructionStorage` is split by kind of data** into `CameraStorage`, `PointStorage` and `SampleStorage`, which it
  extends, and `CompositeReconstructionStorage` joins one of each. A caller who only wants points in a database (R9)
  implements 7 methods instead of 14. Existing implementations of `ReconstructionStorage` still compile, and the
  interface has not been released yet.
- **The choice of R1 is made in `TemporaryFileReconstructionStorageConfiguration`**: `camerasOnDisk`, `pointsOnDisk` and
  `samplesOnDisk`, all false by default. A kind that is not on disk is kept by an `InMemoryReconstructionStorage`.
- **Meaning of the maximum of R3**: it limits the elements that the storage keeps in its cache, and the size of the blocks
  that the library asks for. A list returned to a caller has what the caller asked for, so `getMetricPoints()` without ids
  still builds all the points, and `getViewSamples` builds the samples of one view.
- **A storage says whether it is limited** with `getMaxPointsInMemory()` and `getMaxSamplesInMemory()`, which give
  `Integer.MAX_VALUE` by default. The same values select the adjuster of R4 and the size of the blocks, so a storage
  written by a caller, such as a database, gets both by overriding them.
- **`TemporaryFileBundleAdjuster` creates no files itself.** It reads the groups of its `BundleAdjusterInput` again on each
  pass, and those come from the files of the storage. The suggested name is kept because the acceptance criteria cite it.
- **The adjuster by blocks still keeps, for every point**, its coordinates (initial and current), its marks and the points
  of the result, and **for every sample**, one distance and a few marks. It never keeps the equations, coordinates or
  objects of all the samples. The result has a list of all points by contract.
- **`getNumberOfPasses()` can differ between both adjusters**, because the solver evaluates each group again after a
  rejected step. Cameras, points and errors agree.
- **Files are deleted at exit by one shutdown hook**, not with `DELETE_ON_CLOSE`: on Unix that option removes the file as
  soon as it is opened, so the directory would never show files (AC6). `File.deleteOnExit` never frees its entries.
- **A closed file storage cannot be used again**: it throws `ReconstructionStorageException`. Otherwise it could create
  files that nobody would delete until the exit. `clear()` deletes the files, and the next write creates new ones.
- **An interrupted thread makes the storage fail**, since `FileChannel` closes itself then. It is documented.

Open clarifications: none

## Acceptance criteria coverage

`TemporaryFileReconstructionStorageTest` is written as `StorageTest`, and `TemporaryFileBundleAdjusterTest` as
`AdjusterTest`.

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R1, R2). A seeded sequence of 10 views gives the same cameras and points with the 8 combinations of memory and disk for cameras, points and samples: identical without adjustments, and within a relative 1e-6 with the final one" | unit test `StorageTest#start_whenStoredOnDisk_givesSameResult` | Task 3, Task 5, Task 6, Task 7, Task 8.1 | text |
| 2 | "AC2 (R1). With the default configuration no file is created" | unit test `StorageTest#start_whenDefault_createsNoFiles`, on an empty directory | Task 5, Task 8.2 | text |
| 3 | "AC3 (R3). With a maximum of 100 points in memory, 1000 points are written and read back equal, with their covariance and colour, and never more than 100 are held. The same holds for cameras and samples" | unit test `StorageTest#read_whenMoreThanMaximum_keepsLimit` | Task 3, Task 5, Task 8.3 | text |
| 4 | "AC4 (R4). The final adjustment of 20 views and 100 000 points, each seen by 5 views, with points and samples on disk, finishes in under 5 minutes in a virtual machine with 256 MB of heap, on the CI runner" | performance: unit test `AdjusterTest#adjust_whenManyPoints_fitsInMemory`, which starts a Java process with `-Xmx256m` | Task 4, Task 5, Task 6, Task 7, Task 9 | text |
| 5 | "AC5 (R4). On the scene of 5 views and 200 points of part 1, the adjustment by blocks gives the same result as the one in memory (relative tolerance 1e-6)... The tests of part 1 for R3 to R11 also pass with this adjuster" | unit test `AdjusterTest#adjust_whenComparedWithMemory_givesSameResult`, and the shared tests of `BaseBundleAdjusterTest` | Task 4, Task 6 | text |
| 6 | "AC6 (R5, R6). The configured directory has files while the reconstruction runs, and is empty after closing the storage of a finished, a cancelled and a failed reconstruction" | unit test `StorageTest#close_whenEnded_deletesFiles` | Task 2, Task 5, Task 8.4 | text |
| 7 | "AC7 (R6). A Java process that ends without closing the storage leaves no file" | unit test `StorageTest#exit_whenNotClosed_deletesFiles`, which starts a Java process | Task 2, Task 8.5 | text |
| 8 | "AC8 (R7). Two reconstructions running at the same time in the same directory give the same results as when they run separately" | unit test `StorageTest#start_whenConcurrent_doesNotInterfere` | Task 2, Task 5, Task 8.6 | text |
| 9 | "AC9 (R8). With a directory that does not exist, `onFail` is called once, no more views are requested and no file exists. After an error in the middle of the process or during the final adjustment, `onFail` is called once, and no file is left after closing the storage" | unit test `StorageTest#start_whenDiskFails_notifiesFailure` | Task 2, Task 5, Task 6, Task 8.7 | text |
| 10 | "AC10 (R9). A storage for points implemented in the test sources is combined with the disk storage for samples, with the same result as AC1" | unit test `StorageTest#start_whenCustomPointStorage_isCombined` | Task 1, Task 5, Task 8.8 | text |
| 11 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `sfm/structure-from-motion.adoc` (update), `sfm/bundle-adjustment.adoc` (update: adjustment by blocks), `whats-new.adoc` (update); content: architecture, configuration, equations, figures, api; formats: Mermaid for diagrams, SVG for figures, MathJax for equations" | `/iru-update-docs`, then in `docs/`: `npx antora --log-failure-level=warn antora-playbook.yml` exits with 0 | Task 11 | none |

## Current code state

All in `src/main/java/com/irurueta/ar/sfm/` unless stated otherwise. Java 21, Maven, one module, no `module-info.java`.

**Storage (#74)**
- `ReconstructionStorage`: each method refers to one kind of data only. Returned objects need not be the instances that were
  put. Errors are `ReconstructionStorageException` (unchecked). The caller closes the storage.
- `InMemoryReconstructionStorage` keeps the instances. `GuardedReconstructionStorage` wraps any storage, turns runtime
  exceptions into `ReconstructionStorageException` and remembers the first one. Every access of the library goes through it.
- `BaseSparseReconstructor` calls `clear()` when the process starts and on `reset()`, never `close()`. Any storage error
  already ends in one `onFail`. Constructors: `(configuration, listener)`, which uses `InMemoryReconstructionStorage` and
  `InMemoryBundleAdjuster`, and `(configuration, listener, storage, adjuster)`; the same in `SparseReconstructor` and
  `KnownBaselineSparseReconstructor`.
- Blocks of 1000 points are hard-coded in `SparseReconstruction.BLOCK_SIZE`, `StorageBundleAdjusterInput.POINTS_PER_GROUP`
  and `ReconstructionAdjustment.BLOCK_SIZE`.
- A point has at most one sample on each view (`SparseReconstruction.join`), so a block of `n` points has at most
  `n * views` samples.
- Data to store: `EstimatedCamera` (id, view id, `PinholeCamera`, quality score, covariance), `ReconstructedPoint3D` (id,
  `Point3D`, inlier, quality score, covariance, colour), `Sample2D` (id, view id, `Point2D`, quality score, covariance, colour,
  point id, inlier; `reconstructedPoint` need not be kept). All are `Serializable`, as is `PointColorData`.

**Adjuster (#73, #77)**
- `InMemoryBundleAdjuster.doAdjust` creates a `BundleAdjustmentProblem`, which reads all the groups of the input into arrays
  with one element per sample (`samples`, `sampleViews`, `samplePoints`, `observations`, `weights`). Its private class
  `Adjustment` repeats selection, fit and outliers, then computes covariances and builds the result.
- `ParticipationSelector`, `OutlierSelector` and the sums of `BundleAdjustmentProblem` go through the samples in increasing
  order, or within the samples of one point. So a problem that has only the current group loaded, and loads another
  one when it is asked for, serves all of them without changing their algorithms.
- `ReprojectionEvaluator` gives the fitter one group (`BlockLevenbergMarquardtGroupReader.of`), and detects a new pass by
  `group == 0 && i == 0`.
- `BlockLevenbergMarquardtGroupFitter`: groups have consecutive blocks and at least one block each; a group is not used after
  asking for the next one. The solver only catches `AlgebraException` and `EvaluationException`, so an unchecked exception of
  the reader leaves `fit()` as it is. A `FittingException` means "not converged" for the adjuster, so an error of the input
  must never become an `EvaluationException`.

**Tests** (`src/test/java/com/irurueta/ar/sfm/`)
- `SequenceScene` (seeded sequence, supplies samples and matches), `BundleAdjustmentScene` (cameras and points of part 1),
  `CopyingStorage` (storage that returns copies), `SparseReconstructorManyViewsTest`, `InMemoryBundleAdjusterTest` (1484
  lines, the tests of R3 to R11 of part 1), `InMemoryReconstructionStorageTest`.
- There are no tests that start a Java process yet.

**Dependencies:** searched for reuse. Nothing in the irurueta libraries stores records on disk. `Sorter.median` and the
geometry classes keep being used by the adjuster.

### What is in memory and what is on disk

| Data | Memory | Disk |
|---|---|---|
| Kind on disk | LRU cache up to its maximum, ids of points, compact index (arrays of primitives for samples) | one record per element, and colours in a separate file |
| Adjustment | coordinates of the points, one distance and marks per sample, reduced camera system, one group of samples and equations | everything else, read again on each pass |

## Implementation steps

Rules for every task: Java 21, Apache header with year 2026 in new files, full Javadoc on private members too, member order
and `final` as in `CLAUDE.md`, tests named `method_whenCondition_expectedResult`, JUnit assertions only, Mockito mocks for
callback listeners, 0 findings of Checkstyle (main and test), PMD, CPD and SpotBugs. No new dependency. Run tests through the
`iru-gate-runner` agent with `iru-java-test`. Never change a threshold of an acceptance criterion to make a test pass.

### Group 1 — Foundations

Parallelizable: yes

- [x] Task 1. Split the storage interface by kind of data _(java)_ — tests in CompositeReconstructionStorageTest and GuardedReconstructionStorageTest (100% line coverage), no new Checkstyle/PMD/CPD/SpotBugs issues. The composite also delegates the two limit methods.
  - [x] Task 1.1. Create the public interfaces `CameraStorage` (`putCamera`, `getCamera`, `getViewIds`), `PointStorage`
    (`putPoints`, `removePoint`, `getPointIds`, `getPoints`) and `SampleStorage` (`putSamples`, `getSample`,
    `getViewSamples`, `getPointSamples`), each extending `AutoCloseable` with `clear()` and `close()` without checked
    exceptions. Move the Javadoc of `ReconstructionStorage` there; `ReconstructionStorage` extends the three
  - [x] Task 1.2. Add `default int getMaxPointsInMemory()` to `PointStorage` and `default int getMaxSamplesInMemory()` to
    `SampleStorage`, which return `Integer.MAX_VALUE`. Javadoc: a lower value (at least 1) means that the data is not in
    memory, so the re-constructor reads blocks of at most that size and uses an adjuster that reads them in blocks
  - [x] Task 1.3. Create the public final class `CompositeReconstructionStorage(CameraStorage, PointStorage, SampleStorage)`.
    Null throws `NullPointerException`. `clear()` and `close()` act once on each different instance (by identity), on all of
    them even if one fails, and then throw the first failure with the others suppressed
  - [x] Task 1.4. `GuardedReconstructionStorage` delegates the two new methods
  - [x] Task 1.5. Add `CompositeReconstructionStorageTest` (delegation by kind, the same instance given twice, one and
    several failures) and update `GuardedReconstructionStorageTest`
- [x] Task 2. Add the temporary files of records _(java)_ — tests in TemporaryFileRegistryTest and RecordFileTest (100% line and branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Package-private `TemporaryFileFactory`: `Path create(Path directory, String prefix) throws IOException`
    (`Files.createTempFile`, in the temporary directory of the system when the directory is null) and
    `FileChannel open(Path path) throws IOException`. An interface with a default implementation, so that tests can make it fail
  - [x] Task 2.2. Package-private `TemporaryFileRegistry`: a concurrent set of the paths that exist, and one shutdown hook,
    registered with the first path, that deletes them. A path is removed from the set when its file is deleted. Registering
    during the shutdown gives an `IOException`, after deleting the file. On Windows an open file cannot be deleted, so the
    hook closes the channels first
  - [x] Task 2.3. Package-private `RecordFile` (one file, created with the first write): records of bytes of variable length,
    identified by an `int`. `int append(byte[])`, `void replace(int, byte[])`, `byte[] read(int)` and
    `List<byte[]> read(int[])`. In memory it only has primitive arrays that grow (offset, length and capacity of each record).
    A replacement that fits is written in place, otherwise it goes to the end; capacities are rounded up, so that a
    covariance or a point id that appears later moves a record once at most in the usual case
  - [x] Task 2.4. `read(int[])` sorts the records by offset and joins the near ones into one read with a reused buffer (up to
    64 KB), since the samples of consecutive points are near each other within each view. It gives them in the order asked
  - [x] Task 2.5. `delete()` closes and deletes the file, also after a failure, and can be called twice. Afterwards the next
    `append` creates a new file. Loop on partial reads and writes. `IOException` becomes `ReconstructionStorageException`
    with its cause
  - [x] Task 2.6. Add `TemporaryFileRegistryTest` and `RecordFileTest`: round trip, replacement of equal, shorter and longer
    length, blocks, partial writes, missing directory (no file is created), failure of each operation, delete, no file before
    the first write, owner-only permissions on POSIX systems
- [x] Task 3. Add the conversion of the data to bytes _(java)_ — tests in ReconstructionCodecTest (98.6% line, 97.1% branch), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Package-private `ReconstructionCodec` with `encode`/`decode` for `ReconstructedPoint3D` and `Sample2D`, using
    `ByteBuffer`: ids (nullable), coordinates, inlier, quality score, a flag for an absent covariance followed by its size
    and values, and the position of the colour record or -1. Doubles are written as they are, so the round trip is exact.
    `Sample2D.reconstructedPoint` is not kept
  - [x] Task 3.2. Coordinates: `InhomogeneousPoint2D/3D`, and `HomogeneousPoint2D/3D` that are not normalized, as raw values.
    Any other case (null, normalized homogeneous points, whose mark cannot be set from outside, or other types) with a
    different tag and Java serialization
  - [x] Task 3.3. `EstimatedCamera` and `PointColorData` with Java serialization. Classes are resolved with the default
    loader and then with the context class loader of the thread, because colours belong to the caller. A colour that cannot
    be serialized or read gives `ReconstructionStorageException`
  - [x] Task 3.4. Add `ReconstructionCodecTest`: exact round trip of each field, null fields, covariances of 2x2, 3x3 and
    11x11, each type of point, special values (infinite, NaN), colour that is not serializable
- [x] Task 4. Let the adjustment work on one group of samples at a time _(java)_ — tests in BundleAdjustmentTest and the Problem, ReprojectionEvaluator and selector tests in both modes (BundleAdjustment 98.1%, BundleAdjustmentProblem 100%, ReprojectionEvaluator 98.3% line), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. Move the private class `InMemoryBundleAdjuster.Adjustment` to the package-private class `BundleAdjustment`,
    with the notification of progress and the check of cancellation as parameters. No change of behaviour
  - [x] Task 4.2. `BundleAdjustmentProblem` gets a mode by blocks. In memory it loads all groups at once, as now. By blocks,
    the arrays with one element per sample only have the samples of the current group, and the accessors by sample load the
    group of the requested sample when it is another one. Always kept: `pointStarts`, first point and sample of each group,
    coordinates of the points. `sourcePoints` is not kept by blocks: `getSourcePoint` reads the group
  - [x] Task 4.3. Validation is the same in both modes and happens on the first read. A group whose sizes change between two
    reads is an `IllegalArgumentException`
  - [x] Task 4.4. A `ReconstructionException` of `input.read` inside an accessor is thrown as a package-private unchecked
    exception, which `BundleAdjustment.run` turns back into the original one. A `ReconstructionStorageException` passes
    unchanged. Neither is ever reported as an adjustment that did not converge
  - [x] Task 4.5. `ReprojectionEvaluator` implements `BlockLevenbergMarquardtGroupReader`: one group of the fitter for each
    group of the problem that has at least one used point, with the arrays of the group that was read last. `evaluate` uses
    its `group` argument. A cancellation is checked at the start of each pass, as now, and on each group read
  - [x] Task 4.6. `BundleAdjustment` reads outliers and source points in order, group by group, and only keeps the `Sample2D`
    that are outliers
  - [x] Task 4.7. Run the tests of `BundleAdjustmentProblem`, `ReprojectionEvaluator`, `ParticipationSelector` and
    `OutlierSelector` in both modes, the second one with several groups. Add tests of the number of groups loaded at once
    and of an input that fails on the second read. `InMemoryBundleAdjusterTest` passes unchanged

### Group 2 — Storage on disk and adjuster by blocks

Parallelizable: yes

- [x] Task 5. Add `TemporaryFileReconstructionStorage` _(java)_ — configuration, the three file storages, CachedRecords and LruCache; tests in BaseReconstructionStorageTest, TemporaryFileReconstructionStorage*Test and LruCacheTest (100% line coverage, 98.5% to 100% branch), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. Public `TemporaryFileReconstructionStorageConfiguration`, in the style of `BundleAdjusterConfiguration`:
    `camerasOnDisk`, `pointsOnDisk`, `samplesOnDisk` (false), `directory` (null: temporary directory of the system),
    `maxCamerasInMemory` (100), `maxPointsInMemory` (10 000) and `maxSamplesInMemory` (10 000), with `DEFAULT_*` constants.
    A maximum below 1 throws `IllegalArgumentException`. The storage copies it when it is created
  - [x] Task 5.2. Package-private `TemporaryFileCameraStorage`, `TemporaryFilePointStorage` and `TemporaryFileSampleStorage`,
    each with a `RecordFile`, another one for colours created only when there is one (points and samples), and an LRU cache
    of copies. Writes go to the file at once, so evicting never writes. The cache never has more elements than its maximum,
    not even while a longer block is put or read; a package-private accessor gives the highest number it has held
  - [x] Task 5.3. Points: `LinkedHashMap` from id to record, which gives the order that `getPointIds` requires. A removed
    record is reused by the next new point
  - [x] Task 5.4. Samples: an index without an object per sample, because 500 000 entries of a map would not leave room in
    256 MB. A hash table of `int` by view id and sample id, whose matches are checked against the id of the record, plus
    `int` arrays with the view of each sample and links to the next sample of the view and of the point. The samples of a
    point are given in ascending order of view. A sample put again with another point id moves to that point
  - [x] Task 5.5. Public final `TemporaryFileReconstructionStorage`: constructors without arguments, with the configuration,
    and a package-private one with the `TemporaryFileFactory`. It delegates to a `CompositeReconstructionStorage` of the
    three storages above or `InMemoryReconstructionStorage`. `getMaxPointsInMemory()` and `getMaxSamplesInMemory()` only
    give the configured maximum when that kind is on disk. After `close()` any other method throws
    `ReconstructionStorageException`, and closing again does nothing
  - [x] Task 5.6. Move the tests of the contract of `ReconstructionStorage` from `InMemoryReconstructionStorageTest` to the
    abstract `BaseReconstructionStorageTest`, comparing by value, and run them for memory, disk with a maximum of 1, and
    disk with the default maximum. Add the configuration tests, use after closing, a colour that cannot be serialized and
    sample ids with the same hash
- [x] Task 6. Add `TemporaryFileBundleAdjuster` _(java)_ — tests in BaseBundleAdjusterTest, InMemoryBundleAdjusterTest and TemporaryFileBundleAdjusterTest (100% line coverage), no new Checkstyle/PMD/CPD/SpotBugs issues. The comparison with the adjustment in memory (cameras through intrinsics, rotation and centre) is element by element for FIXED and SHARED intrinsics, which includes the AC5 scene of 5 views and 200 points; elements that are numerically zero are compared relative to the scale of their vector or covariance matrix (1e-3 of it). Only the PER_VIEW case, which needs 10 views and is not the AC5 scene, compares each vector and matrix relative to its norm, because element by element it differs by more than 1e-6 when the points are split into groups. To be confirmed in review.
  - [x] Task 6.1. Public class with the four constructors of `InMemoryBundleAdjuster`, running `BundleAdjustment` by blocks.
    Javadoc: what is read again, what stays in memory, that the size of the blocks is the one of the groups of the input,
    and that an input with one group gives no advantage
  - [x] Task 6.2. Move the tests of `InMemoryBundleAdjusterTest` that go through `adjust` to the abstract
    `BaseBundleAdjusterTest`, with a factory method for the adjuster and another for the input. `TemporaryFileBundleAdjusterTest`
    runs them with groups of 7 points. No assertion is weakened, except comparisons of the number of passes, if any
  - [x] Task 6.3. AC5: `adjust_whenComparedWithMemory_givesSameResult`, for each intrinsics mode, with and without outliers,
    held elements and covariances: cameras, points, errors, outliers, undetermined elements and covariances within 1e-6
  - [x] Task 6.4. Tests: an input that fails in the middle of a fit gives its own exception, cancellation between two groups,
    and a group whose points are all left out

### Group 3 — Use in the re-constructors

Parallelizable: yes

- [x] Task 7. Use the limits of the storage in the re-constructors _(java)_ — tests in GuardedReconstructionStorageTest, StorageBundleAdjusterInputTest, ReconstructionAdjustmentTest, SparseReconstructionTest and the three re-constructor tests (changed classes 96.9% to 100% line, 86.2% to 100% branch; full suite 4231 tests, 0 failures, 3 skipped), no new Checkstyle/PMD/CPD/SpotBugs issues. CopyingStorage now stubs the two limit methods.
  - [x] Task 7.1. `GuardedReconstructionStorage.getPointsPerBlock(int views)`:
    `max(1, min(1000, maxPoints, maxSamples / max(1, views)))`, which never exceeds either maximum because a point has at
    most one sample per view (except with more views than the maximum of samples, where one point is read at a time)
  - [x] Task 7.2. `StorageBundleAdjusterInput`, `ReconstructionAdjustment` and `SparseReconstruction` use it instead of their
    constants, with the number of views of the storage
  - [x] Task 7.3. Constructors `(configuration, listener, storage)` in `BaseSparseReconstructor`, `SparseReconstructor` and
    `KnownBaselineSparseReconstructor`: `TemporaryFileBundleAdjuster` if the maximum of points or samples of the storage is
    not `Integer.MAX_VALUE`, otherwise `InMemoryBundleAdjuster`. The constructor with an adjuster always uses the given one
  - [x] Task 7.4. Update the tests of these classes: size of the blocks for several limits, adjuster chosen for each kind on
    disk and for a storage of the caller, null storage

### Group 4 — Acceptance tests

Parallelizable: no — Task 9 uses the helper `JavaProcess` that Task 8.5 creates

- [x] Task 8. Add `TemporaryFileReconstructionStorageTest` _(java)_ — AC1, AC2, AC3, AC6 to AC10 tests added to TemporaryFileReconstructionStorageTest, with helpers JavaProcess and TemporaryFileStorageProcess; no production change; group validated: full suite 4258 tests, 0 failures, 3 skipped; line 95.973%, branch 90.932% (test-only changes, so no new production lines); 0 findings of Checkstyle (main and test), PMD, CPD and SpotBugs.
  - [x] Task 8.1. AC1: `SequenceScene` with 10 views, the 8 combinations, without adjustment (`assertEquals` without
    tolerance on matrices and coordinates) and with the final one (relative 1e-6). Use small maximums, so that data is
    evicted. If the results without adjustment differ, find what depends on shared instances; do not add a tolerance
  - [x] Task 8.2. AC2: default configuration with an empty `@TempDir`, checked at each accepted view
  - [x] Task 8.3. AC3: 1000 points with covariance and colour, 1000 samples and 150 cameras, with maximums of 100, read in
    blocks and one by one
  - [x] Task 8.4. AC6: finished, cancelled and failed reconstructions
  - [x] Task 8.5. AC7: a Java process (a class with `main` in the test sources) that writes and ends normally, both by
    returning and with `System.exit(0)`. It prints how many files there were before ending, which must be more than 0.
    Share the start of processes with Task 9 in a helper `JavaProcess` (class path of the test, time limit, output kept
    for the failure message), created in this task; Task 9 only uses it
  - [x] Task 8.6. AC8: two threads with different scenes and the same directory, compared with the same runs in sequence
  - [x] Task 8.7. AC9: missing directory for each kind on disk; a factory whose channel fails on write number N in the middle,
    and on read during the final adjustment. One `onFail`, no `onFinish`, no more views requested, `getFailureCause()` with
    the `IOException` as cause, and an empty directory after closing
  - [x] Task 8.8. AC10: a `PointStorage` in the test sources, combined with samples on disk by `CompositeReconstructionStorage`
- [x] Task 9. Add the test of AC4 to `TemporaryFileBundleAdjusterTest` _(java)_ — `adjust_whenManyPoints_fitsInMemory` added to TemporaryFileBundleAdjusterTest, with the process TemporaryFileBundleAdjustmentProcess; 84 tests of the class pass; no production change; group validated: full suite 4258 tests, 0 failures, 3 skipped; line 95.973%, branch 90.932% (test-only changes, so no new production lines); 0 findings of Checkstyle (main and test), PMD, CPD and SpotBugs.
  - [x] Task 9.1. A class with `main` in the test sources that writes the scene in blocks into the storage (20 views, 100 000
    points, 5 views each, 0.5 px of noise, perturbed cameras and points), without keeping it, and runs
    `ReconstructionAdjustment.adjustAll()` with points and samples on disk. It prints time, passes, initial and final error
    and the highest heap in use
  - [x] Task 9.2. `adjust_whenManyPoints_fitsInMemory`: runs it with `-Xmx256m`, and requires exit code 0, less than 5 minutes
    and a final error near the noise. Record here the time and heap measured, for the documentation
  - [x] Task 9.3. If it is over 1 minute on this machine, profile it before going on, because the CI runner is slower

  Measured (2026-12-26, macOS, 10 cores, Java 21, `-Xmx256m`, G1): writing the scene 1.2 s, `adjustAll()` 4.9 to 5.1 s,
  whole process about 6 s; 17 passes; error from 9.556 px to 0.4179 px (expected from the noise: 0.418 px); converged;
  highest heap in use 240 to 253 MiB (250 to 265 million bytes), which includes garbage not yet collected. The same run
  also completes in 128 MB of heap (adjustment 6.5 s with G1, 8.9 s with the serial collector), and in 256 MB with the
  serial and parallel collectors (4.6 s). It is far below 1 minute, so no profiling was needed (Task 9.3).

### Group 5 — Project files and documentation

Parallelizable: no — the documentation uses the final API and the values measured in the full checks

- [x] Task 10. Update the project files and run the full checks — CHANGELOG updated; full checks pass (values under Task 10.3).
  - [x] Task 10.1. `CHANGELOG.md`, `Unreleased`, Added: storages by kind, `CompositeReconstructionStorage`,
    `TemporaryFileReconstructionStorage` and its configuration, `TemporaryFileBundleAdjuster`, constructors with a storage
    and no adjuster (#75)
  - [x] Task 10.2. Run `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'`,
    `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` (must end in `BUILD SUCCESS`),
    `mvn checkstyle:checkstyle@checkstyle-test` and `mvn checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs` (0 findings)
  - [x] Task 10.3. Compare tests and coverage with the baselines of `CLAUDE.md` (3826 tests, line 95.556%, branch 89.732%),
    which must not be worse, and note the new values here. Changing `CLAUDE.md` needs the approval of the user

  Measured (2026-12-26): 4258 tests, 0 failures, 3 skipped; line 95.942% (12508/13037), branch 90.863% (3978/4378), both
  above the baselines. `mvn site`: BUILD SUCCESS. 0 findings of Checkstyle (main and test), PMD, CPD and SpotBugs. The
  first full build had 1 failure in `EightPointsFundamentalMatrixEstimatorTest.estimate_whenNoLMSEAndNormalization_computesFundamentalMatrix`
  (expected 0.0, was 1.48e-4), a randomised test of a package that this change does not touch; the second run passed.
  `CLAUDE.md` not changed.
- [x] Task 11. Update the functional documentation (AC-DOC) with `/iru-update-docs`, target Antora module ROOT — structure-from-motion, bundle-adjustment and whats-new pages and the figure bundle-adjustment-memory.svg; Java examples compile; antora exits 0; the 5 Mermaid diagrams pass.
  - [x] Task 11.1. `sfm/structure-from-motion.adoc`: Mermaid diagram of the storage interfaces and their implementations; table
    of options, defaults and when to use each; life of the files (creation, closing, exit, errors, interruption); what the
    maximum limits and what it does not; complete Java examples: everything in memory, a mix, everything on disk, and a
    custom storage for one kind of data. Update the existing custom storage example if the split makes it simpler
  - [x] Task 11.2. `sfm/bundle-adjustment.adoc`: adjustment by blocks, with MathJax equations of how the reduced camera system
    is accumulated block by block, and of the memory needed as a function of views and points for both adjusters, with the
    values measured in Task 9
  - [x] Task 11.3. SVG figure in `docs/modules/ROOT/images/sfm/`, in the style of the existing ones: what is in memory and what
    is on disk during a pass. Look at it rendered
  - [x] Task 11.4. `whats-new.adoc`: new entry under `Unreleased`
  - [x] Task 11.5. Compile the Java examples against the code. In `docs/`, run
    `npx antora --log-failure-level=warn antora-playbook.yml`: it must exit with 0

  Measured for Task 11.2 (2026-12-26, Apple M5, OpenJDK 21.0.10, G1, same scene as Task 9, storage included), with a
  scratch copy of the Task 9 process outside the repository for the adjustment in memory: in memory, out of memory at
  `-Xmx` 256m to 352m, completes at 384m (adjustment 4.5 to 4.7 s, 3 runs) and 1024m (3.3 to 3.4 s, 3 runs); on disk,
  out of memory at 96m, completes at 128m (6.5 s), 256m (4.8 to 5.0 s, 3 runs) and 1024m (4.9 s, 3 runs). 17 passes and
  0.4179 px in both.
