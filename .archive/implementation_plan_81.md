# Implementation Plan

## Task summary

Source: GitHub issue #81
Base branch: develop
Evidence: none

Issue #81 "Copyable entities" asks for copyable entities, like in `irurueta-geometry`: "All entities in the library
containing data should implement a Copyable interface and have copy constructors".

Decisions confirmed by the user:

- **Scope**: the mutable data entities and the `sfm` configuration classes. Read-only results (`Rectification` and its
  subclasses, `RectificationMapping` implementations, `BundleAdjusterResult`, `ReconstructionDistance`, records) are left
  out: they have no setters, so `copyFrom` cannot apply to them.
- **API break**: `PointColorData` and `Pattern2D` get abstract copy methods, so subclasses written by users must
  implement them. It is noted in the changelog.

Choices made on the user's behalf:

- `com.irurueta.geometry.Copyable` is reused instead of declaring another interface. It is in the published
  `irurueta-geometry` 1.7.0-SNAPSHOT, and `ImageOfAbsoluteConic`, `DualImageOfAbsoluteConic` and `DualAbsoluteQuadric`
  already implement it by inheritance (#34), so they need no change.
- The shallow package-private constructor `Sample2D(Sample2D)` becomes a static factory with an explicit name, because
  the public copy constructor must be deep and the reconstructors need the shallow copy.
- `MatchedSamples` and `EstimatedFundamentalMatrix` keep the sharing between their samples: samples that share a
  `ReconstructedPoint3D` in the source share a single copied point in the copy.
- `BundleAdjusterConfiguration.copy()` becomes deep: it no longer shares the initial intrinsic parameters.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "All entities in the library containing data should implement a Copyable interface" | unit tests of each class (assigned to `Copyable`, `copy`, `copyFrom`, `copyTo`) | Task 1 to Task 13 | text |
| 2 | "and have copy constructors" | unit tests `constructor_whenCopy_...` of each concrete class | Task 1 to Task 13 | text |
| 3 | "like in irurueta-geometry": derived: the contract R1 to R8 of `Copyable` holds (same concrete class, deep and exact copy, nested objects replaced, `IllegalArgumentException` on another class, `NullPointerException` on null, self copy without effect) | unit tests listed in "Tests of every class" | Task 1 to Task 13 | text |
| 4 | derived: reconstructions behave as before, as internal code keeps using the shallow copy of samples | full unit test suite | Task 11.2, Task 16.1 | text |
| 5 | derived: the site build passes and the quality baselines do not get worse | `mvn site`, Checkstyle, PMD, CPD and SpotBugs | Task 16 | text |
| 6 | derived: changelog and documentation describe the copies and the API break | manual: read `CHANGELOG.md` and the docs pages | Task 14, Task 15 | none |

## Current code state

Maven, single module, Java 21. Sources under `src/main/java/com/irurueta/ar/`, tests in the mirrored test packages.

- **Interface**: `Copyable<T extends Copyable<T>>` declares `T copy()`, `void copyFrom(T other)` and
  `void copyTo(T result)`. It is implemented once, at the root of each hierarchy; subclasses override `copy()` with a
  covariant type, and `copyFrom` calling `super.copyFrom(other)` first. Its Javadoc in the geometry sources is the
  reference for R1 to R8.
- **Nested types**: `Point2D`, `InhomogeneousPoint2D`, `Point3D`, `Rotation3D`, `Transformation2D`,
  `EuclideanTransformation3D`, `PinholeCamera`, `DistortedPinholeCamera` and `PinholeCameraIntrinsicParameters` all have a
  deep `copy()`. `com.irurueta.algebra.Matrix` is **not** `Copyable`: use `new Matrix(matrix)`. `BitSet` and arrays use
  `clone()`.
- **calibration**: `Pattern2D` (abstract, no state) → `QRPattern2D` (`codeWidth`, `codeHeight`), `CirclesPattern2D`
  (`pointSeparation`, `cols`, `rows`). `CameraCalibratorSample` has 9 mutable fields and is not `Serializable`.
- **epipolar**: `FundamentalMatrix` (`internalMatrix`, `normalized`, `leftEpipole`, `rightEpipole`, all protected) →
  `EssentialMatrix` (`rotation1`, `rotation2`, `translation1`, `translation2`,
  `possibleRotationsAndTranslationsAvailable`, all private). `estimators/HomographyDecomposition` (`transformation`,
  `planeNormal`, `planeDistance`).
- **sfm entities**: `PointColorData` (abstract; `id`, `qualityScore`), `ReconstructedPoint3D`, `Sample2D`,
  `MatchedSamples`, `EstimatedCamera`, `EstimatedFundamentalMatrix`. None is `Copyable`. References only go
  `MatchedSamples`/`EstimatedFundamentalMatrix` → `Sample2D` → `ReconstructedPoint3D` → `PointColorData`, so there are no
  cycles, but `MatchedSamples.setReconstructedPoint` sets the same point in all of its samples.
- **`Sample2D(Sample2D)`** is package-private and shallow, and leaves the reconstructed point null. It is used in
  `BaseSparseReconstructor` (2 calls), `SparseReconstruction` (2 calls), and the tests `SparseReconstructorManyViewsTest`
  (2), `StoredPointsCovarianceTest` (1), `CopyingStorage` (1) and `Sample2DTest` (1). **A call site that is not changed
  still compiles, but silently becomes a deep copy.**
- **sfm configurations**: `BundleAdjusterConfiguration` and `TemporaryFileReconstructionStorageConfiguration` (both final)
  have a `copy()` but no interface, `copyFrom`, `copyTo` or copy constructor. The first shares `initialIntrinsics`, which
  its Javadoc states and its test asserts with `assertSame`. The reconstructor configurations have no copy at all:
  - `CommonReconstructorConfiguration<T>` → `BasePairedViewsSparseReconstructorConfiguration<T>` →
    `PairedViewsSparseReconstructorConfiguration`
  - `CommonReconstructorConfiguration<T>` → `InitialCamerasReconstructorConfiguration<T>` →
    `BaseSparseReconstructorConfiguration<T>` → `SparseReconstructorConfiguration`,
    `KnownBaselineSparseReconstructorConfiguration`; and → `BaseTwoViewsSparseReconstructorConfiguration<T>` →
    `TwoViewsSparseReconstructorConfiguration`, `KnownBaselineTwoViewsSparseReconstructorConfiguration`
  - The 5 concrete classes rely on the implicit public no-argument constructor, which `make()` and many tests use.
- **Test subclasses of `PointColorData`** that stop compiling: `Sample2DTest`, `ReconstructedPoint3DTest`,
  `TemporaryFileReconstructionStorageTest` (2), `ReconstructionCodecTest`, `PointColorDataTest`,
  `BaseReconstructionStorageTest`.

### Implementation pattern

SpotBugs reports constructors that call an overridable method of their own class, so constructors and `copyFrom` share a
private method:

```java
public Foo(final Foo other) {
    copyState(other);
}

@Override
public Foo copy() {
    return new Foo(this);
}

@Override
public void copyFrom(final Foo other) {
    copyState(other);
}

@Override
public void copyTo(final Foo result) {
    result.copyFrom(this);
}

private void copyState(final Foo other) {
    if (other.getClass() != getClass()) {
        throw new IllegalArgumentException("Instances must be of the same class");
    }
    if (other == this) {
        return;
    }
    // copy every field directly: no setters, no validation; null stays null
}
```

- A subclass constructor calls `super(other)` and then its own private copy method. Its `copyFrom` calls
  `super.copyFrom(other)` (which checks the class) and then its own private copy method.
- Final classes need no class check. They still throw `NullPointerException` on null.
- Every new method has Javadoc with `@throws NullPointerException` and `@throws IllegalArgumentException` where they apply.
- Members go in the order of `class-member-ordering.md`, and existing default constructors are kept.

### Tests of every class

Named `method_whenCondition_expectedResult`, one behaviour each, in the existing `*Test` class:

- copy constructor and `copy()`: another instance, same concrete class, every field equal
- deep copy: every nested mutable object is another instance, and changing it in the copy does not change the original
- null fields stay null (instance with default values)
- `copyFrom` replaces the whole state, and replaces nested objects instead of writing into the previous ones
- `copyTo` gives the same result as `copyFrom`
- `copyFrom` with null throws `NullPointerException`; copying into itself keeps the state
- non-final classes: `copyFrom` with another concrete class throws `IllegalArgumentException` and keeps the state

## Implementation steps

### Group 1 — Entities without dependencies on other new copies (Parallelizable: yes)

- [x] Task 1. Make the calibration patterns copyable _(java)_ — tests in QRPattern2DTest, CirclesPattern2DTest, Pattern2DTest (Pattern2D, QRPattern2D, CirclesPattern2D: 100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. `calibration/Pattern2D.java`: `implements Copyable<Pattern2D>`; implement `copyTo`, and leave `copy()` and
    `copyFrom` abstract, as the class has no state. Document in the class Javadoc what a subclass must implement
  - [x] Task 1.2. `calibration/QRPattern2D.java`, `calibration/CirclesPattern2D.java`: add the public copy constructor,
    `copy()` with covariant type and `copyFrom(Pattern2D)`, following the pattern above
  - [x] Task 1.3. Add the tests to `QRPattern2DTest` and `CirclesPattern2DTest`, including `copyFrom` between both classes,
    and `copyTo` to `Pattern2DTest`
- [x] Task 2. Make `FundamentalMatrix` and `EssentialMatrix` copyable _(java)_ — tests in FundamentalMatrixTest, EssentialMatrixTest (FundamentalMatrix 91.2% line, 82.8% branch; EssentialMatrix 100%/100%). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. `epipolar/FundamentalMatrix.java`: `implements Copyable<FundamentalMatrix>`, copy constructor, `copy()`,
    `copyFrom`, `copyTo`. Copy `internalMatrix`, `normalized` and both epipoles without normalizing or recomputing
  - [x] Task 2.2. `epipolar/EssentialMatrix.java`: copy constructor calling `super(other)`, `EssentialMatrix copy()`, and
    `copyFrom(FundamentalMatrix)` calling `super.copyFrom(other)`; copy the rotations, translations and the flag
  - [x] Task 2.3. If a call with a literal `null` becomes ambiguous with the new constructors, cast it in the test
  - [x] Task 2.4. Add the tests to `FundamentalMatrixTest` and `EssentialMatrixTest`: with and without computed epipoles,
    rotations and translations, and `copyFrom` between both classes in both directions
- [x] Task 3. Make `epipolar/estimators/HomographyDecomposition.java` copyable _(java)_ — tests in HomographyDecompositionTest (100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Add the interface, copy constructor and methods. `transformation` uses `copy()`, `planeNormal` `clone()`
  - [x] Task 3.2. Add the tests to `HomographyDecompositionTest`
- [x] Task 4. Make `sfm/PointColorData.java` copyable _(java)_ — tests in PointColorDataTest, `copy()` added to the test subclasses, including the one compiled at run time in ReconstructionCodecTest, whose compiler classpath now includes geometry (100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. `implements Copyable<PointColorData>`; add `protected PointColorData(PointColorData other)`, `copyFrom`
    (class check, `id` and `qualityScore`) and `copyTo`; leave `copy()` abstract. State in the Javadoc that a subclass
    with state must override `copyFrom` and call `super.copyFrom(other)`
  - [x] Task 4.2. Implement `copy()`, and `copyFrom` where there is state, in the 7 test subclasses listed in "Current code
    state"
  - [x] Task 4.3. Add the tests to `PointColorDataTest`, using a subclass with state
- [x] Task 5. Make `sfm/EstimatedCamera.java` copyable _(java)_ — tests in EstimatedCameraTest (96.7% line, 100% branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. Add the interface, copy constructor and methods. `camera` uses `copy()`, `covariance` `new Matrix(...)`
  - [x] Task 5.2. Add the tests to `EstimatedCameraTest`
- [x] Task 6. Complete the copies of the two final configuration classes _(java)_ — tests in BundleAdjusterConfigurationTest, TemporaryFileReconstructionStorageConfigurationTest (both classes 100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 6.1. `sfm/BundleAdjusterConfiguration.java`: `implements Copyable<BundleAdjusterConfiguration>`, public copy
    constructor, `copyFrom`, `copyTo`; `copy()` delegates to the constructor. Copy `initialIntrinsics` with `copy()`, keep
    sharing the unmodifiable sets and list, and correct the Javadoc of `copy()`. If the no-argument constructor is
    implicit, declare it with the same visibility
  - [x] Task 6.2. `sfm/TemporaryFileReconstructionStorageConfiguration.java`: the same. `directory` is an immutable `File`
    and is shared
  - [x] Task 6.3. Update `BundleAdjusterConfigurationTest` (the `assertSame` of the intrinsic parameters becomes another
    instance with equal values) and `TemporaryFileReconstructionStorageConfigurationTest`, and add the missing tests
- [x] Task 7. Make the reconstructor configurations copyable _(java)_ — tests in the 5 concrete `*ConfigurationTest` classes with `ReconstructorConfigurationCopyHelper` (10 configuration classes: 100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 7.1. `sfm/CommonReconstructorConfiguration.java`: `implements Serializable, Copyable<T>`; add
    `protected CommonReconstructorConfiguration(T other)`, `copyFrom(T)` with the class check, and `copyTo(T)`. Private
    fields are not accessible through `T`, so use a supertype local:
    ```java
    final CommonReconstructorConfiguration<T> source = other;
    ```
  - [x] Task 7.2. `InitialCamerasReconstructorConfiguration`, `BaseSparseReconstructorConfiguration`,
    `BasePairedViewsSparseReconstructorConfiguration`: add the protected copy constructor and `copyFrom`, copying **every**
    field. `initialIntrinsic1`, `initialIntrinsic2`, `additionalCamerasIntrinsics` and
    `additionalCamerasSuggestedPrincipalPointValue` use `copy()`
  - [x] Task 7.3. `BaseTwoViewsSparseReconstructorConfiguration`: add only the protected copy constructor
  - [x] Task 7.4. The 5 concrete classes: declare the public no-argument constructor, add the public copy constructor and
    `copy()`; the two `KnownBaseline...` classes also override `copyFrom` for their own fields
  - [x] Task 7.5. Add the tests to the 5 concrete `*ConfigurationTest` classes. To detect a forgotten field, set every
    option to a non-default value and compare the copy with the original field by field through reflection over the class
    hierarchy, in a test helper shared by the 5 classes

### Group 2 — Entities that hold the entities of group 1 (Parallelizable: yes)

- [x] Task 8. Make `calibration/CameraCalibratorSample.java` copyable _(java)_ — tests in CameraCalibratorSampleTest (96.7% line, 96.0% branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 8.1. Add the interface, copy constructor and methods. `pattern`, `homography`, `rotation`, `cameraCenter`,
    `camera` and `distortedCamera` use `copy()`; `sampledMarkersQualityScores` `clone()`; both marker lists become new
    lists with a copy of each point, keeping null lists and null elements
  - [x] Task 8.2. Add the tests to `CameraCalibratorSampleTest`
- [x] Task 9. Make `sfm/ReconstructedPoint3D.java` copyable _(java)_ — tests in ReconstructedPoint3DTest (100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 9.1. Add the interface, copy constructor and methods. `point` and `colorData` use `copy()`, `covariance`
    `new Matrix(...)`. Keep `serialVersionUID`
  - [x] Task 9.2. Add the tests to `ReconstructedPoint3DTest`

### Group 3 — `Sample2D` (Parallelizable: no — both tasks edit `Sample2D.java`, and Task 11 needs Task 10 first)

- [x] Task 10. Rename the shallow copy of `sfm/Sample2D.java` _(java)_ — 14 call sites changed (9 main, 5 test), compiled from clean before adding the new constructor; full suite green, no new quality issues.
  - [x] Task 10.1. Replace the package-private constructor `Sample2D(Sample2D)` with the package-private static method
    `Sample2D shallowCopyWithoutPoint(Sample2D other)`, with the same behaviour and Javadoc
  - [x] Task 10.2. Before adding the new constructor, compile main and test sources, so that the compiler reports every call
    to the removed constructor. Change them all, and the existing shallow copy test of `Sample2DTest`
- [x] Task 11. Make `sfm/Sample2D.java` copyable _(java)_ (after Task 10, same file) — tests in Sample2DTest (Sample2D: 100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 11.1. Add the interface, public deep copy constructor and methods. `point`, `reconstructedPoint` and
    `colorData` use `copy()`, `covariance` `new Matrix(...)`
  - [x] Task 11.2. Check with `grep -rn "new Sample2D(." src` that only the copy tests and `copy()` use the new constructor
  - [x] Task 11.3. Add the tests to `Sample2DTest`

### Group 4 — Entities that hold several samples (Parallelizable: no — Task 13 uses the helper of Task 12)

- [x] Task 12. Make `sfm/MatchedSamples.java` copyable _(java)_ — tests in SampleCopierTest, MatchedSamplesTest (SampleCopier, MatchedSamples: 100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 12.1. Add the package-private final class `sfm/SampleCopier.java`, which copies samples and points once each by
    means of two `IdentityHashMap`, so that a copied aggregate keeps the sharing of the original:
    ```java
    Sample2D copy(final Sample2D sample);                    // null gives null
    ReconstructedPoint3D copy(final ReconstructedPoint3D point); // null gives null
    ```
    The copy of a sample is `sample.copy()` followed by `setReconstructedPoint(copy(sample.getReconstructedPoint()))`
  - [x] Task 12.2. Add the interface, copy constructor and methods to `MatchedSamples`, with one `SampleCopier` per copy.
    `viewIds` and `inliers` use `clone()`. Assign the fields directly, as `setReconstructedPoint` also changes the samples
  - [x] Task 12.3. Add `SampleCopierTest` and the tests of `MatchedSamplesTest`, including samples that share the point of
    the match, samples with different points, and null elements
- [x] Task 13. Make `sfm/EstimatedFundamentalMatrix.java` copyable _(java)_ — tests in EstimatedFundamentalMatrixTest (100% line and branch). No new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 13.1. Add the interface, copy constructor and methods. `fundamentalMatrix` uses `copy()` (an `EssentialMatrix`
    stays so), `covariance` `new Matrix(...)`, `inliers` `clone()`, and both sample lists become new lists filled by a
    single `SampleCopier`, so that a point shared by a left and a right sample is also shared in the copy
  - [x] Task 13.2. Add the tests to `EstimatedFundamentalMatrixTest`

### Group 5 — Documentation (Parallelizable: yes)

- [x] Task 14. Update `CHANGELOG.md`, section `## [Unreleased]` — `Added` and `Changed` entries, including the serialization
  break checked by comparing the `serialVersionUID` values before and after. Documentation only: no tests.
  - [x] Task 14.1. `### Added`: `Copyable` and copy constructors in the classes of this plan, and the sharing kept by
    `MatchedSamples` and `EstimatedFundamentalMatrix` (#81)
  - [x] Task 14.2. `### Changed`: subclasses of `PointColorData` and `Pattern2D` must implement the copy methods;
    `BundleAdjusterConfiguration.copy()` also copies the initial intrinsic parameters; a literal `null` passed to a
    constructor that now has a copy overload may need a cast (#81)
- [x] Task 15. Update the Antora docs with `/iru-update-docs`: an entry in `docs/modules/ROOT/pages/whats-new.adoc`
  ("Unreleased"), and a short section on copying entities in `sfm/structure-from-motion.adoc`, with an example of a
  `PointColorData` subclass that implements `copy()` and `copyFrom` — `whats-new.adoc` and `structure-from-motion.adoc`
  updated; the examples compile and run, the Antora build succeeds and the 7 Mermaid diagrams pass.

### Group 6 — Final verification (Parallelizable: yes)

- [x] Task 16. Verify the whole build _(java)_ — run on copies of the repository: 5185 tests, 0 failures, 6 skipped and
  1 intermittent error that passes alone (`DualImageOfAbsoluteConicInitialCamerasEstimatorTest.estimate_whenExactMatchedPoints_recoversCameras`);
  line 96.568% (15252/15794), branch 92.465% (5277/5707); site `BUILD SUCCESS`; 0 Checkstyle (main and test), PMD, CPD
  and SpotBugs findings.
  - [x] Task 16.1. Delegate the full unit test suite with coverage to `iru-gate-runner` (`Skill iru-java-coverage`, no
    selector). No failures, at least 4885 tests, line coverage about 96.4% and branch coverage about 92.0%
  - [x] Task 16.2. Run `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` and check that it ends in `BUILD SUCCESS`
  - [x] Task 16.3. Run `mvn checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs` and
    `mvn checkstyle:checkstyle@checkstyle-test`: 0 findings, as in the baseline. Fix any finding without adding project-wide
    exclusions
  - [x] Task 16.4. Tasks 16.1 to 16.3 share `target/`, so run them at the same time only on separate copies of the
    repository; otherwise run them one after another
