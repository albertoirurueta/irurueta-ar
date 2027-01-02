# irurueta-ar

## Javadoc must pass the site build

CI runs two Maven commands, and the second one is stricter about Javadoc than the first:

```bash
mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!extras'
mvn site -Djacoco.skip -DskipTests -P '!extras'
```

`javadoc:jar` only checks public and protected members. `mvn site` generates the Javadoc report with
`<show>private</show>` (see `<reporting>` in `pom.xml`), so it also checks private and package-private
members, and any Javadoc *error* there fails the build. Passing tests, `mvn install` or `javadoc:jar`
does not prove the Javadoc is valid.

Before committing any change that touches Javadoc or a method signature in `src/main/java`, run:

```bash
mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'
```

and make sure it ends in `BUILD SUCCESS`. Javadoc warnings (missing comments, default constructors) do not
fail the build; errors do.

### Same-named exceptions

Several irurueta libraries declare exceptions with the same simple name, for example
`com.irurueta.geometry.estimators.NotReadyException` and `com.irurueta.numerical.NotReadyException`
(likewise `LockedException`). In a `@throws` tag the simple name resolves to the *imported* class. When a
method's `throws` clause uses a fully qualified name because the simple name is already imported from
another package, the `@throws` tag must use the same fully qualified name:

```java
/**
 * @throws com.irurueta.numerical.NotReadyException if the fitter is not ready.
 */
private boolean fit(...) throws com.irurueta.numerical.NotReadyException { ... }
```

Otherwise Javadoc fails with `error: exception not thrown: ...`. More generally, every `@throws` tag must
name an exception the method actually declares, on private methods too.

## Code conventions

`src/main/java` and `src/test/java` follow the Java conventions of `.claude/skills/iru-java-code-one-task/reference/`
(`mandatory-rules.md`, `code-style.md`, `class-member-ordering.md`, `testing.md`, `javadoc.md`). In short:

- **Member order**: constants, fields, constructors, methods, nested types, each from public to private. Overloads
  stay together, at the position of the most visible one. Checkstyle does **not** check the visibility order of
  methods, so check it by hand.
- **Locals**: `final var`, with a type witness where needed (`final var progress = invocation.<Float>getArgument(1)`).
  Keep the explicit type only when there is no initialiser, the value is `null`, it is a lambda or method reference
  target, a supertype is required, or the numeric width matters. Reassigned locals are plain `var`.
- **Parameters** are `final`.
- `switch` uses the arrow form, as a `switch` expression when it yields a value.
- Use `getFirst()`/`getLast()` for the first and last element. `get(i)` stays where the access is positional.
- No `System.out`/`System.err`.

In test sources:

- Test methods are named `methodBeingTested_whenCondition_expectedResult` (`constructor_…` for constructors), with
  one behaviour per test.
- Every test type, method, field and constant has Javadoc, and magic numbers are named constants.
- Callback listeners are Mockito mocks, verified with `verify(...)`. The `*SparseReconstructorListener`
  implementations that supply the views and samples to reconstruct are test inputs and stay real classes.
- Every public non-interface type of `src/main` has its own `*Test` class. Enum tests assert `values()` and
  `valueOf(...)`; abstract classes are tested through a `CALLS_REAL_METHODS` mock.
- JUnit assertions only, never AssertJ.

### Mockito agent

Surefire loads Mockito as a Java agent, so that Mockito does not attach itself at runtime:

```xml
<argLine>@{argLine} -javaagent:${org.mockito:mockito-core:jar} -Xshare:off</argLine>
```

`${org.mockito:mockito-core:jar}` is set by the `properties` goal of `maven-dependency-plugin` at `initialize`, and
`@{argLine}` is the property that JaCoCo's `prepare-agent` fills. Keep the empty `<argLine></argLine>` property in
`pom.xml`, so that `@{argLine}` also resolves when JaCoCo does not run.

### Test Checkstyle

`checkstyle-test.xml` checks `src/test/java`. It is report-only: the build succeeds whatever it finds, so read the
findings in `target/checkstyle-test-result.xml`.

```bash
mvn checkstyle:checkstyle@checkstyle-test
```

`mvn checkstyle:checkstyle` checks `src/main/java` with `checkstyle.xml`.

### Baselines (2027-01-02)

Changes should not make these worse:

- Tests: 5584 run, 0 failures, 12 skipped (the opt-in benchmarks: 5 of `ErrorOptimizationCameraCalibratorBenchmarkTest`,
  2 of `SparseReconstructionBenchmarkTest` and 1 each of `SparseReconstructionUncertaintyBenchmarkTest`,
  `FundamentalMatrixBenchmarkTest`, `TriangulationBenchmarkTest`, `BundleAdjustmentBenchmarkTest` and
  `FileStorageBenchmarkTest`).
- Coverage: line 96.960%, branch 93.088%, the lowest value of each in the three runs made (the last one gave 97.006%
  (16102/16599) and 93.088% (5643/6062)). Randomised tests make it vary by a few tenths of a point between runs.
- Checkstyle (main and test), PMD, CPD and SpotBugs: 0 findings.

```bash
mvn clean compile checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs
```

## irurueta dependencies

This library belongs to the `com.irurueta` family, so the source code of its irurueta dependencies must be taken into
account: reuse what already exists there instead of reimplementing it.

- Before implementing an algorithm, data structure or utility, search the sources of the declared irurueta
  dependencies for an existing implementation.
- When one covers the need, reuse it (call it, extend it) instead of reimplementing it here.
- When something is missing but belongs in one of those libraries (for example a general geometry entity or a
  numerical solver), raise it with the user instead of adding it here by default.
- Adding a new irurueta dependency (or any other) is a decision to raise with the user, consistent with "no new
  runtime dependency" in `.claude/skills/iru-java-code-one-task/reference/code-style.md`.

The sources are published as `<artifactId>-<version>-sources.jar`, next to each binary, under group `com.irurueta`:
releases on Maven Central and snapshots in the snapshots repository. Download them for the exact versions declared in
`pom.xml`; they land in `~/.m2/repository/com/irurueta/<artifactId>/<version>/` and can be read without extracting them:

```bash
mvn dependency:resolve-sources -DincludeGroupIds=com.irurueta
unzip -l ~/.m2/repository/com/irurueta/<artifactId>/<version>/<artifactId>-<version>-sources.jar
unzip -p ~/.m2/repository/com/irurueta/<artifactId>/<version>/<artifactId>-<version>-sources.jar <path>
```

### Snapshot versions

`irurueta-geometry`, `irurueta-numerical`, `irurueta-algebra`, `irurueta-statistics` and `irurueta-sorting` are
snapshots, so:

- They come from the Maven Central snapshots repository configured in `pom.xml` (`central-portal-snapshots`), not from
  the release repository.
- Their content can change without a version change.
- A snapshot installed locally from another branch can contain classes that have not been published, and the command
  above resolves that local copy when it is newer than the published one. Check that a class exists in the published
  snapshot before depending on it, because otherwise CI does not compile. An empty local repository only gets
  published artifacts; run the `unzip` commands on the jars in that directory instead of `~/.m2/repository`:

  ```bash
  mvn -Dmaven.repo.local=<empty directory> dependency:resolve-sources -DincludeGroupIds=com.irurueta
  ```

`maven-enforcer-plugin` (`requireReleaseDeps` with `onlyWhenRelease`) fails the build when the project version is a
release and any dependency, direct or transitive, is a SNAPSHOT. Development (`-SNAPSHOT`) builds are not affected.
Replace the SNAPSHOT versions with their final ones before releasing.

### Current irurueta dependencies

Keep this list in sync with `pom.xml` when a dependency is added, removed, upgraded or rescoped.

- `irurueta-geometry` 1.7.0-SNAPSHOT, compile: points, lines, planes, conics and quadrics (`Point2D`, `Point3D`,
  `Line2D`, `Plane`, `Conic`, `Quadric`), transformations and rotations (`ProjectiveTransformation2D`,
  `EuclideanTransformation3D`, `Rotation3D`, `Quaternion`), cameras (`PinholeCamera`,
  `PinholeCameraIntrinsicParameters`), accuracy (`Accuracy3D`), distance and path length uncertainty
  (`DistanceUncertainty3D`), estimators and robust estimators (`estimators` package), refiners (`refiners` package)
  and lens distortion (`distortion` package: `BrownConradyDistortion`, `KannalaBrandtDistortion`)
- `irurueta-numerical` 1.9.0-SNAPSHOT, compile: robust estimation framework (`RANSACRobustEstimator`,
  `LMedSRobustEstimator`, `MSACRobustEstimator`, `PROSACRobustEstimator`, `PROMedSRobustEstimator`), fitters
  (`LevenbergMarquardtMultiDimensionFitter`, `BlockLevenbergMarquardtMultiDimensionFitter`,
  `SvdMultiDimensionLinearFitter`, `BlockLevenbergMarquardtGroupFitter`), optimizers
  (`QuasiNewtonMultiOptimizer`, `SimplexMultiOptimizer`), polynomials and root finding (`Polynomial`,
  `LaguerrePolynomialRootsEstimator`), interpolation, integration, and derivative, gradient and Jacobian estimators
  (`DerivativeEstimator`, `GradientEstimator`, `JacobianEstimator`)
- `irurueta-algebra` 1.8.0-SNAPSHOT, compile: `Matrix`, `Complex`, `Utils`/`ArrayUtils`, decompositions (`LUDecomposer`,
  `SingularValueDecomposer`, ...), linear solvers (`GaussJordanElimination`), and `MultivariateNormalDist`
- `irurueta-statistics` 1.5.0-SNAPSHOT, compile: distributions (`NormalDist`, `ChiSqDist`), `Gamma`, randomizers
  (`UniformRandomizer`, `GaussianRandomizer`)
- `irurueta-sorting` 1.5.0-SNAPSHOT, compile: `Sorter` (sorting, median and selection)
