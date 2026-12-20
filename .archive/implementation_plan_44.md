# Remove classes attempting to estimate motion from IMU measurements

## Task summary

Remove the `slam` package and every structure-from-motion class that depends on it. Their position and velocity
estimates are wrong by design: accelerometer samples are integrated without removing gravity and without rotating them
to the reference frame. A device at rest is reported as having moved 490 m after 10 s. Correct inertial navigation is
provided by `irurueta-navigation-inertial` and `irurueta-android-navigation-inertial`.

Source: GitHub issue #44
Base branch: develop
Evidence: none

Choices made, open to change during review:

- **Own pull request against `develop`**, on branch `feature/44-remove-imu-motion-estimation-classes`. Pull request 45
  is already merged into `develop`.
- **All vision-only reconstructors stay**, also those with no known baseline. The issue first says that only classes with
  a known baseline should be preserved, but then says that geometry up to scale is valid. `SparseReconstructor` and
  `TwoViewsSparseReconstructor` provide exactly that. `PairedViewsSparseReconstructor` asks its listener for the scale.
- **Direct removal, with no deprecation period**, because the results cannot be used.
- **The version is not changed here.** This removes public API, so under Semantic Versioning the next release should be
  2.0.0. `/iru-release` asks for the version when releasing.
- **`hasAbsoluteOrientation` is removed too.** Once the inertial subclasses are gone it always returns `false`, and the
  parameter it feeds is never read. This is a small additional API break (Task 2).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Many (if not all) classes in slam package are wrong and should be removed" | `slam` directories do not exist; build compiles | Task 1 | text |
| 2 | "many classes in sfm package are also wrong, because inertial navigation is not well implemented" | no `Slam` reference left in `src` | Task 1, Task 2, Task 3 | text |
| 3 | "Only classes where real baseline is known should be preserved", and geometry up to scale remains valid | unit tests of the seven reconstructor families listed in Task 1.4 | Task 1.4, Task 6 | text |
| 4 | derived: remaining behaviour does not change | unmodified remaining tests pass | Task 6 | text |
| 5 | derived: Checkstyle, PMD, CPD and SpotBugs stay at zero findings with no new exclusions | reports | Task 6 | text |
| 6 | derived: documentation no longer offers inertial features and explains how scale is obtained | `/iru-update-docs`, Antora build | Task 4, Task 5 | none |

## Current code state

- **To remove, main (82 files, about 13,300 lines):** 31 files in `src/main/java/com/irurueta/ar/slam`, and 51 files in
  `src/main/java/com/irurueta/ar/sfm` with `Slam` in their name. These include the shared helpers `SlamSupport`,
  `SlamConfigurationData` and `SlamReconstructorListener`.
- **To remove, tests (42 files, about 93,600 lines):** 18 in `src/test/java/com/irurueta/ar/slam` and 24 in
  `src/test/java/com/irurueta/ar/sfm`.
- **Nothing else depends on them.** In a scratch copy with only these files deleted, main and test code compile with no
  other edit, the 1,291 remaining tests pass, and all four tools report zero findings.
- **Coverage of the classes that stay barely changes:** lines 93.18% to 93.14%, branches 82.60% to 82.02%. The largest
  loss is in `BasePairedViewsSparseReconstructor` (6 lines, 9 branches).
- **Leftovers outside those files:**
  - `BasePairedViewsSparseReconstructor#hasAbsoluteOrientation` and the `hasAbsoluteOrientation` parameter of
    `transformPairOfCamerasAndPoints`, also in `PairedViewsSparseReconstructor`.
  - Javadoc of `BaseSparseReconstructorListener` and `BasePairedViewsSparseReconstructorListener` mentions SLAM.
  - `README.md`, `docs/modules/ROOT/pages/index.adoc`, `docs/modules/ROOT/pages/sfm/structure-from-motion.adoc` and the
    unreleased section of `CHANGELOG.md`.
- **No dependency can be dropped** from `pom.xml`: `irurueta-statistics`, `irurueta-sorting` and `irurueta-numerical`
  are still used by the remaining main code.
- `spotbugs-exclude.xml` and `checkstyle.xml` have no entry for the removed classes. The `CPD-OFF` regions drop from
  seven to three.

## Implementation steps

### Group 1 — Remove the inertial classes

Parallelizable: yes

- [x] **Task 1. Delete the inertial classes and their tests** _(java)_
  - [x] Task 1.1. Delete `src/main/java/com/irurueta/ar/slam` and `src/test/java/com/irurueta/ar/slam` with `git rm -r`.
  - [x] Task 1.2. Delete the 51 main and 24 test files of the `sfm` package matching `*Slam*.java` with `git rm`. Check the
    list against the counts above before committing.
  - [x] Task 1.3. Compile main and test code. No other file should need a change. If one does, stop and report it.
  - [x] Task 1.4. Confirm that these classes and their tests are still present: `SparseReconstructor`,
    `TwoViewsSparseReconstructor`, `PairedViewsSparseReconstructor`, `KnownBaselineSparseReconstructor`,
    `KnownBaselineTwoViewsSparseReconstructor`, `PlanarBestFundamentalMatrixEstimatorAndReconstructor`, and the
    `Base*SparseReconstructor` classes.

### Group 2 — Clean up what only the inertial classes needed

Parallelizable: yes

- [x] **Task 2. Remove the unused absolute orientation hook** _(java)_
  - [x] Task 2.1. In `BasePairedViewsSparseReconstructor`, remove `hasAbsoluteOrientation()` and the parameter with the same
    name:
    ```java
    protected boolean transformPairOfCamerasAndPoints(final boolean isInitialPairOfViews)
    ```
    Update both internal calls and the Javadoc.
  - [x] Task 2.2. Apply the same change to the overrides in `PairedViewsSparseReconstructor`.
  - [x] Task 2.3. Run `PairedViewsSparseReconstructorTest` unchanged. Delegate it to `iru-gate-runner`. PairedViewsSparseReconstructorTest: 12 tests, 0 failures, test file unchanged.
- [x] **Task 3. Correct the listener Javadoc** _(java)_
  - [x] Task 3.1. In `BaseSparseReconstructorListener`, replace the two paragraphs that mention SLAM and sensors. State that
    scale is only known when the baseline between cameras is known, and that otherwise it is arbitrary.
  - [x] Task 3.2. In `BasePairedViewsSparseReconstructorListener`, remove the SLAM paragraph and the two
    "When using SLAM" notes. State that scale is derived from the value supplied by the listener.

### Group 3 — Documentation and changelog

Parallelizable: yes

- [x] **Task 4. Update the changelog**
  - [x] Task 4.1. In `CHANGELOG.md`, add a `### Removed` section under `[Unreleased]` naming the `slam` package, the `*Slam*`
    reconstructors with their configurations and listeners, and `hasAbsoluteOrientation`. Give the reason and point to
    `irurueta-navigation-inertial` and `irurueta-android-navigation-inertial` (#44).
  - [x] Task 4.2. Correct the unreleased entries of #35 that describe SLAM classes, since those classes will never be
    released in that form. Do not edit entries of released versions.
- [x] **Task 5. Update the documentation**
  - [x] Task 5.1. `README.md`: remove the sentence about SLAM-fused reconstructors.
  - [x] Task 5.2. `index.adoc`: remove SLAM from the keywords, introduction, core concepts and pipeline diagram.
  - [x] Task 5.3. `structure-from-motion.adoc`: remove the `Slam*` table row and add rows for the known-baseline
    reconstructors. Add a short note: images alone give geometry up to scale, and a known baseline gives exact scale with
    arbitrary position and orientation.
  - [x] Task 5.4. Leave the history in `whats-new.adoc` as it is.
  - [x] Task 5.5. Run `/iru-update-docs` and build the Antora site to check links and the diagram.

### Group 4 — Final validation

Parallelizable: no — it validates the result of all the previous groups

- [x] **Task 6. Validate the whole change**
  - [x] Task 6.1. Run `mvn clean install -P '!extras'` through `iru-gate-runner`. Expect 1,291 tests and no failures.
  - [x] Task 6.2. Run `mvn checkstyle:checkstyle pmd:pmd pmd:cpd spotbugs:spotbugs` after compiling. Expect zero findings
    and no new suppression or exclusion.
  - [x] Task 6.3. Check that this prints nothing:
    ```bash
    git grep -niE 'slam|inertial|acceleromet|gyroscope' -- src README.md docs/modules/ROOT/pages ':!docs/modules/ROOT/pages/whats-new.adoc'
    ```
  - [x] Task 6.4. Check that `git diff` against the base branch shows no edit to any remaining test.
  - [x] Task 6.5. Run `/iru-check-security`.
