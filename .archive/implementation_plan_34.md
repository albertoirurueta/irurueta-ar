# Implementation Plan

## Task summary

Source: GitHub issue #34
Base branch: develop
Evidence: none

Issue #34 "Update dependencies" asks to:

- Bump the five `com.irurueta` compile dependencies in `pom.xml`: `irurueta-statistics` and `irurueta-sorting` to
  1.4.2, `irurueta-algebra` to 1.7.0, `irurueta-numerical` to 1.8.0-SNAPSHOT and `irurueta-geometry` to 1.7.0-SNAPSHOT.
- Declare the Maven Central snapshots repository, because the last two are not published as releases.
- Make `copy()` work in the three classes that extend geometry conics and quadrics, because the method they inherit
  from `irurueta-geometry` 1.7.0-SNAPSHOT throws `IllegalArgumentException`.
- Record the changes in `CHANGELOG.md`.

Choices made on the user's behalf:

- Versions stay hard-coded in each `<dependency>`, as today, instead of introducing version properties.
- The copy constructors call the inherited `copyFrom(other)`, as the geometry classes do, because the three classes add
  no state of their own.
- `README.md`, `docs/antora.yml` and `whats-new.adoc` are not changed: they describe released versions and are updated
  by the release flow.
- Replacing the local distortion classes (#41) and fixing static analysis findings (#35) are out of scope.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`pom.xml` references the five target versions." | `mvn dependency:tree` output | Task 1.1, Task 6.1 | text |
| 2 | "`pom.xml` declares the snapshots repository, and `mvn -Dmaven.repo.local=<empty directory> dependency:tree` succeeds." | command run against an empty local repository | Task 1.2, Task 6.1 | text |
| 3 | "`copy()` of `ImageOfAbsoluteConic`, `DualImageOfAbsoluteConic` and `DualAbsoluteQuadric` returns the same concrete class with the same state, covered by tests." | unit tests `ImageOfAbsoluteConicTest`, `DualImageOfAbsoluteConicTest`, `DualAbsoluteQuadricTest` | Task 3, Task 4, Task 5 | text |
| 4 | "The project compiles and the full test suite passes with JDK 21." | full unit test suite | Task 6.2 | text |
| 5 | "The `Develop` workflow passes after merging." | manual: check the `Develop` run after the merge; Task 6.1 reproduces its dependency resolution beforehand | Task 6.1 | none |
| 6 | "`CHANGELOG.md` lists the changes under `[Unreleased]`." | manual: read the `[Unreleased]` section | Task 2 | none |

## Current code state

- `pom.xml`: Maven, single module, Java 21, project version `1.7.0-SNAPSHOT`. Dependencies: statistics 1.4.1, sorting
  1.4.1, algebra 1.4.1, numerical 1.7.1, geometry 1.6.2. There is no `<repositories>` section, so a clean local
  repository (CI) cannot resolve the SNAPSHOT versions.
- `src/main/java/com/irurueta/ar/calibration/`:
  - `ImageOfAbsoluteConic extends Conic`
  - `DualImageOfAbsoluteConic extends DualConic`
  - `DualAbsoluteQuadric extends DualQuadric`
  - None declares fields, a copy constructor or `copy()`.
- In `irurueta-geometry` 1.7.0-SNAPSHOT, `Conic.copy()` is `return new Conic(this)`, whose constructor calls
  `copyFrom(other)`. `copyFrom` throws `IllegalArgumentException` when the concrete classes differ, so the inherited
  `copy()` always fails for the three subclasses. `copyFrom` also copies the normalization flag.
- Tests: `src/test/java/com/irurueta/ar/calibration/{ImageOfAbsoluteConic,DualImageOfAbsoluteConic,DualAbsoluteQuadric}Test.java`,
  each with a `testSerializeDeserialize` at the end; names follow the `testXxx` style. None covers copies.
- `CHANGELOG.md` has an empty `## [Unreleased]` section.
- A trial bump on a copy of `develop` compiled with no source changes and passed the 2288 existing tests.
- Some existing tests use random data and fail intermittently also without this change. Seen on unmodified `develop`:
  `DualAbsoluteQuadricTest.testConstructor` and
  `EightPointsFundamentalMatrixEstimatorTest.testEstimateNoLMSENormalization`. Re-run a failing test before attributing
  the failure to this change, and do not loosen tolerances to hide it.

## Implementation steps

### Group 1 — Dependencies and changelog (Parallelizable: yes)

- [x] Task 1. Update the dependencies in `pom.xml` _(java)_ — pom.xml updated; compiles (no new quality issues, config-only).
  - [x] Task 1.1. Set `<version>` of `irurueta-statistics` to `1.4.2`, `irurueta-sorting` to `1.4.2`, `irurueta-algebra`
    to `1.7.0`, `irurueta-numerical` to `1.8.0-SNAPSHOT` and `irurueta-geometry` to `1.7.0-SNAPSHOT`
  - [x] Task 1.2. Add this block right after `</dependencies>`:
    ```xml
    <repositories>
        <!-- Maven Central snapshots, needed while irurueta-numerical and irurueta-geometry are consumed as SNAPSHOTs (#34) -->
        <repository>
            <id>central-portal-snapshots</id>
            <name>Central Portal Snapshots</name>
            <url>https://central.sonatype.com/repository/maven-snapshots/</url>
            <releases>
                <enabled>false</enabled>
            </releases>
            <snapshots>
                <enabled>true</enabled>
            </snapshots>
        </repository>
    </repositories>
    ```
- [x] Task 2. Update `CHANGELOG.md`, section `## [Unreleased]`
  - [x] Task 2.1. Add `### Added`: copy constructors and `copy()` in `ImageOfAbsoluteConic`, `DualImageOfAbsoluteConic`
    and `DualAbsoluteQuadric` (#34)
  - [x] Task 2.2. Add `### Changed`: the five new dependency versions, noting that numerical and geometry are resolved
    from the Maven Central snapshots repository (#34)

### Group 2 — `copy()` in the geometry subclasses (Parallelizable: yes)

Each task edits only its own class and test class. Group 1 must land first, because `copy()` and `copyFrom()` do not
exist in `irurueta-geometry` 1.6.2.

- [x] Task 3. Support copies in `ImageOfAbsoluteConic` _(java)_ — tests in ImageOfAbsoluteConicTest (new code 100% covered; class 79% line due to pre-existing unreachable AlgebraException branches), no new Checkstyle/PMD/SpotBugs issues.
  - [x] Task 3.1. In `ImageOfAbsoluteConic.java`, add a public copy constructor and override `copy()`, both with Javadoc:
    ```java
    public ImageOfAbsoluteConic(final ImageOfAbsoluteConic other) {
        super();
        copyFrom(other);
    }

    @Override
    public ImageOfAbsoluteConic copy() {
        return new ImageOfAbsoluteConic(this);
    }
    ```
  - [x] Task 3.2. In `ImageOfAbsoluteConicTest.java`, add tests for:
    - the copy constructor and `copy()`: same class, equal parameters A to F and normalization flag, different instance,
      and changing the copy does not change the original
    - `copy()` called through a `Conic` reference returns an `ImageOfAbsoluteConic`
    - `copyFrom()` and `copyTo()` between two `ImageOfAbsoluteConic` instances copy the state
    - `copyFrom()` with a plain `Conic` throws `IllegalArgumentException` and keeps the state
- [x] Task 4. Support copies in `DualImageOfAbsoluteConic` _(java)_ — tests in DualImageOfAbsoluteConicTest (92% line coverage), no new issues.
  - [x] Task 4.1. In `DualImageOfAbsoluteConic.java`, add the copy constructor and the `copy()` override as in Task 3.1,
    with Javadoc
  - [x] Task 4.2. In `DualImageOfAbsoluteConicTest.java`, add the tests of Task 3.2, using `DualConic` as the parent class
- [x] Task 5. Support copies in `DualAbsoluteQuadric` _(java)_ — tests in DualAbsoluteQuadricTest (91% line coverage), no new issues.
  - [x] Task 5.1. In `DualAbsoluteQuadric.java`, add the copy constructor and the `copy()` override as in Task 3.1, with
    Javadoc
  - [x] Task 5.2. In `DualAbsoluteQuadricTest.java`, add the tests of Task 3.2 for parameters A to J, using `DualQuadric`
    as the parent class

### Group 3 — Final verification (Parallelizable: yes)

- [x] Task 6. Verify the build with the new dependencies _(java)_
  - [x] Task 6.1. Run `mvn -B -Dmaven.repo.local=<new empty directory outside the repository> dependency:tree -P '!extras'`
    and confirm it succeeds and lists the five target versions
  - [x] Task 6.2. Delegate the full unit test suite to `iru-gate-runner` (`Skill iru-java-test`, no selector) with JDK 21
    and confirm that every test passes. Re-run individually any failure in a test that uses random data, and report it
