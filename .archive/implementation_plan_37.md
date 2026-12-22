# Implementation Plan

## Task summary

Source: GitHub issue #37
Base branch: develop
Evidence: none

Issue #37 "Update CLAUDE.md to take into account dependencies" asks for an `## irurueta dependencies` section at the
end of `CLAUDE.md`, so that Claude Code looks for existing code in the five `com.irurueta` dependencies before writing
its own. It mirrors the section that `irurueta-numerical` already has, and adds rules for missing functionality and for
snapshot versions.

Choices made on the user's behalf:

- The shared wording is copied from `irurueta-numerical`. It is changed only where this repository differs: five
  dependencies, two of them snapshots, and `MultivariateNormalDist` listed under algebra, where it is in 1.7.0.
- The snapshot rule documents how to read the *published* snapshot: run the same Maven command against an empty local
  repository. The plain command resolves a locally installed snapshot when there is one.
- `CHANGELOG.md`, `README.md` and `docs/` are not changed: this is guidance for the coding agent and does not affect
  library users.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`CLAUDE.md` has an `## irurueta dependencies` section that instructs to check the dependency sources first and to reuse existing implementations." | manual: read the section | Task 1.1 | none |
| 2 | "The section says what to do when functionality is missing or a new dependency would be needed." | manual: read the section | Task 1.1 | none |
| 3 | "The section explains how to obtain and read the sources, and the documented download command ends in `BUILD SUCCESS` and resolves the sources of the five artifacts." | run the documented commands | Task 1.2, Task 2.1 | text |
| 4 | "The section explains the precautions for snapshot versions." | manual: read the section; run the documented command | Task 1.3, Task 2.1 | none |
| 5 | "The five dependencies are listed with the version and scope declared in `pom.xml` when the issue is implemented, and every class named in the section exists in the version listed." | script comparing the section with `pom.xml` and the published sources jars | Task 1.4, Task 2.2 | text |
| 6 | "The existing sections of `CLAUDE.md` are unchanged, and no file under `src/` nor `pom.xml` is modified." | `git diff` against `develop` | Task 2.3 | text |

## Current code state

- `CLAUDE.md` ends with `### Baselines (2026-12-22)`, whose last lines are a fenced `mvn clean compile ...` command.
  It has no section about dependencies. Lines are wrapped at about 120 characters.
- `pom.xml` declares, all with `compile` scope: `irurueta-statistics` 1.4.2, `irurueta-sorting` 1.4.2,
  `irurueta-algebra` 1.7.0, `irurueta-numerical` 1.8.0-SNAPSHOT, `irurueta-geometry` 1.7.0-SNAPSHOT. The snapshots
  repository there is `central-portal-snapshots`.
- `../irurueta-numerical/CLAUDE.md` (also on its `develop` branch) has the section to mirror.
- `.claude/skills/iru-java-code-one-task/reference/code-style.md` has the "No new runtime dependency" rule.
- `mvn dependency:resolve-sources -DincludeGroupIds=com.irurueta` was tried: `BUILD SUCCESS`, five sources resolved,
  also with an empty `-Dmaven.repo.local`. It lists the binary jars as "NOT been resolved", which is harmless.
- The geometry snapshot installed locally on 2026-12-22 has classes in `com.irurueta.geometry.mesh` that the published
  snapshot lacks, so class names must be checked against the published jar, not `~/.m2`.

## Implementation steps

### Group 1 - Write the section (Parallelizable: yes)

- [x] Task 1. Append the `## irurueta dependencies` section at the end of `CLAUDE.md`, after a blank line, leaving the
  existing text untouched
  Done: appended to `CLAUDE.md` only; documentation-only, so no tests, coverage, code-quality or license headers apply.
  Commands, versions and class names are verified in group 2.
  - [x] Task 1.1. Add the introduction and the reuse, missing functionality and new dependency rules:

    ```markdown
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
    ```
  - [x] Task 1.2. Add the paragraph on where the sources are, with the three commands of the issue
    (`mvn dependency:resolve-sources`, `unzip -l`, `unzip -p`), worded as in `irurueta-numerical`, but saying that
    snapshots come from the snapshots repository
  - [x] Task 1.3. Add a `### Snapshot versions` subsection:

    ```markdown
    ### Snapshot versions

    `irurueta-geometry` and `irurueta-numerical` are snapshots, so:

    - They come from the Maven Central snapshots repository configured in `pom.xml` (`central-portal-snapshots`), not from
      the release repository.
    - Their content can change without a version change.
    - A snapshot installed locally from another branch can contain classes that have not been published, and the command
      above resolves that local copy. Check that a class exists in the published snapshot before depending on it, because
      otherwise CI does not compile. An empty local repository only gets published artifacts:

      ```bash
      mvn -Dmaven.repo.local=<empty directory> dependency:resolve-sources -DincludeGroupIds=com.irurueta
      ```
    ```
  - [x] Task 1.4. Add a `### Current irurueta dependencies` subsection with the sentence "Keep this list in sync with
    `pom.xml` when a dependency is added, removed, upgraded or rescoped." and one bullet per dependency:
    - `irurueta-geometry` 1.7.0-SNAPSHOT, compile: points, lines, planes, conics and quadrics (`Point2D`, `Point3D`,
      `Line2D`, `Plane`, `Conic`, `Quadric`), transformations and rotations (`ProjectiveTransformation2D`,
      `EuclideanTransformation3D`, `Rotation3D`, `Quaternion`), cameras (`PinholeCamera`,
      `PinholeCameraIntrinsicParameters`), estimators and robust estimators (`estimators` package), refiners
      (`refiners` package) and lens distortion (`distortion` package: `BrownConradyDistortion`,
      `KannalaBrandtDistortion`)
    - `irurueta-numerical` 1.8.0-SNAPSHOT, compile: robust estimation framework (`RANSACRobustEstimator`,
      `LMedSRobustEstimator`, `MSACRobustEstimator`, `PROSACRobustEstimator`, `PROMedSRobustEstimator`), fitters
      (`LevenbergMarquardtMultiDimensionFitter`, `SvdMultiDimensionLinearFitter`), optimizers
      (`QuasiNewtonMultiOptimizer`, `SimplexMultiOptimizer`), polynomials and root finding (`Polynomial`,
      `LaguerrePolynomialRootsEstimator`), interpolation, integration, and derivative, gradient and Jacobian estimators
      (`DerivativeEstimator`, `GradientEstimator`, `JacobianEstimator`)
    - `irurueta-algebra` 1.7.0, compile: `Matrix`, `Complex`, `Utils`/`ArrayUtils`, decompositions (`LUDecomposer`,
      `SingularValueDecomposer`, ...), linear solvers (`GaussJordanElimination`), and `MultivariateNormalDist`
    - `irurueta-statistics` 1.4.2, compile: distributions (`NormalDist`, `ChiSqDist`), `Gamma`, randomizers
      (`UniformRandomizer`, `GaussianRandomizer`)
    - `irurueta-sorting` 1.4.2, compile: `Sorter` (sorting, median and selection)

### Group 2 - Verify (Parallelizable: yes)

- [x] Task 2. Verify the section against the build and the published artifacts
  - [x] Task 2.1. Run the documented commands: `resolve-sources` with the default local repository and with an empty
    `-Dmaven.repo.local` in a temporary directory outside the repository. Both end in `BUILD SUCCESS` and list five
    `sources` artifacts. Run `unzip -l` and `unzip -p` on one of the jars
  - [x] Task 2.2. Check that each version and scope in the section matches `pom.xml`, and that every class and package
    named exists in the published sources jar (the ones in the temporary repository) of the dependency it is listed
    under. Fix the section if one does not
  - [x] Task 2.3. Check that `git diff develop -- CLAUDE.md` only adds lines, and that
    `git diff --stat develop -- src pom.xml` is empty. No Java changes, so tests, coverage and the site build are not
    affected

  Done: verification only, no change needed to `CLAUDE.md`. Both `resolve-sources` runs ended in `BUILD SUCCESS` with
  five `sources` artifacts; 5 versions and scopes match `pom.xml`; 45 class and package names found in the published
  sources jars; the diff against `develop` is 60 added lines, 0 removed, with nothing under `src/` or in `pom.xml`.
