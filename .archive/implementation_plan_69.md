# Implementation Plan

## Task summary

Source: GitHub issue #69
Base branch: develop
Evidence: none

Issue #69 "Fail release builds that depend on SNAPSHOT versions" asks for a build rule: when the project version is a
release and any dependency is a SNAPSHOT, the Maven build must fail. Development (`-SNAPSHOT`) builds must keep working
with SNAPSHOT dependencies.

Choices made on the user's behalf:

- The plugin configuration is the one proposed in the issue (`maven-enforcer-plugin` 3.7.0, the latest release), already
  used by `irurueta-numerical` (irurueta-numerical#74). It goes first in `<build><plugins>`.
- No workflow changes: the rule runs in the `validate` phase, so the release workflow (`master.yml`) fails in its
  "Run tests" step, before deploying.
- The SNAPSHOT dependencies are not replaced here: their final versions are not in Maven Central yet (checked on
  2026-12-24). That is part of releasing 1.7.0.
- `README.md` and `docs/` are not changed: the rule affects maintainers, not library users, and the issue only names
  `CHANGELOG.md` and `CLAUDE.md`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "With the current `-SNAPSHOT` project version, the build passes, even with a SNAPSHOT dependency." | the two Maven commands of CI end in `BUILD SUCCESS` | Task 1, Task 3.1, Task 3.4 | cli |
| 2 | "With the project version set to `1.7.0` and a SNAPSHOT dependency, the build fails and names that dependency." | `mvn validate` on a temporary copy of `pom.xml` | Task 1, Task 3.2 | cli |
| 3 | "With the project version set to `1.7.0` and only released dependencies, the build passes." | `mvn validate` on a temporary copy of `pom.xml` | Task 1, Task 3.3 | cli |
| 4 | "`CHANGELOG.md` and `CLAUDE.md` mention the rule." | `grep` for `maven-enforcer-plugin` in both files | Task 2 | none |

## Current code state

- `pom.xml`: version `1.7.0-SNAPSHOT`; depends on `irurueta-numerical` 1.8.0-SNAPSHOT and `irurueta-geometry`
  1.7.0-SNAPSHOT. `<build><plugins>` starts with the comments `<!-- unit tests plugins -->` and "exposes the path of each
  dependency as a property...", followed by `maven-dependency-plugin`. There is no enforcer plugin.
- `CHANGELOG.md`: `## [Unreleased]` has a `### Changed` section whose last entry is "Applied the code conventions to
  `src/main/java`..." (#36), right before `### Fixed`.
- `CLAUDE.md`: `### Snapshot versions` (under `## irurueta dependencies`) has a bullet list that ends with the fenced
  `mvn -Dmaven.repo.local=...` command, right before `### Current irurueta dependencies`.
- The proposed configuration was tried with `mvn validate` on scratch copies of `pom.xml`: it passes with 1.7.0-SNAPSHOT,
  fails with 1.7.0 naming both SNAPSHOT dependencies, and passes with 1.7.0, numerical 1.7.0 and geometry 1.6.0.
- Every build generates `src/main/resources/com/irurueta/ar/build-info.properties`, which is untracked.
- Untracked files that existed before this work must stay out of the commit: the `.DS_Store` files,
  `.archive/implementation_plan_35.md`, `.secrets.baseline` and `src/main/resources/`.

## Implementation steps

### Group 1 - Add and document the rule (Parallelizable: yes)

- [x] Task 1. Add `maven-enforcer-plugin` to `pom.xml` — implemented in `pom.xml` (XML well-formed, `mvn validate` passes on 1.7.0-SNAPSHOT); no Java changes, so no tests, coverage or quality checks apply. Maven verification in group 2.
  - [x] Task 1.1. Insert it as the first plugin of `<build><plugins>`, before `<!-- unit tests plugins -->`:

    ```xml
            <!-- fails the build of a release version that depends on SNAPSHOT versions -->
            <plugin>
                <groupId>org.apache.maven.plugins</groupId>
                <artifactId>maven-enforcer-plugin</artifactId>
                <version>3.7.0</version>
                <executions>
                    <execution>
                        <id>enforce-release-dependencies</id>
                        <goals>
                            <goal>enforce</goal>
                        </goals>
                        <configuration>
                            <rules>
                                <requireReleaseDeps>
                                    <onlyWhenRelease>true</onlyWhenRelease>
                                    <message>A release version must not depend on SNAPSHOT versions.</message>
                                </requireReleaseDeps>
                            </rules>
                        </configuration>
                    </execution>
                </executions>
            </plugin>
    ```
- [x] Task 2. Document the rule — `CHANGELOG.md`, `CLAUDE.md` updated; documentation only, no tests, coverage or quality checks apply.
  - [x] Task 2.1. `CHANGELOG.md`: add as the last entry of `### Changed` in `## [Unreleased]`:

    ```markdown
    - The build of a release version now fails if it depends on SNAPSHOT versions (`maven-enforcer-plugin`) (#69).
    ```
  - [x] Task 2.2. `CLAUDE.md`: add at the end of `### Snapshot versions`, after the fenced command and a blank line:

    ```markdown
    `maven-enforcer-plugin` (`requireReleaseDeps` with `onlyWhenRelease`) fails the build when the project version is a
    release and any dependency, direct or transitive, is a SNAPSHOT. Development (`-SNAPSHOT`) builds are not affected.
    Replace the SNAPSHOT versions with their final ones before releasing.
    ```

### Group 2 - Verify (Parallelizable: no - checks the result of group 1)

- [x] Task 3. Verify the acceptance criteria — all checks passed: 3004 tests, 0 failures, 0 errors, 3 skipped; coverage line 93.84% (8669/9238), branch 84.90% (2232/2629).
  - [x] Task 3.1. Run the build and tests of CI, with `verify` instead of `install` so that the local Maven repository is
    not changed. Delegate it to the `iru-gate-runner` agent. Expect `BUILD SUCCESS`, 3004 tests, 0 failures, 3 skipped:

    ```bash
    mvn -ntp clean jacoco:prepare-agent verify jacoco:report javadoc:jar source:jar -P '!extras'
    ```

    Passed: `BUILD SUCCESS`, run directly.
  - [x] Task 3.2. In a temporary directory outside the repository, copy `pom.xml` and set only the project version to
    `1.7.0`. Run `mvn -ntp validate` there: expect `BUILD FAILURE` naming `irurueta-numerical:jar:1.8.0-SNAPSHOT` and
    `irurueta-geometry:jar:1.7.0-SNAPSHOT` — passed: `BUILD FAILURE`, both dependencies named.
  - [x] Task 3.3. In another temporary copy with project version `1.7.0`, set `irurueta-numerical` to 1.7.0 and
    `irurueta-geometry` to 1.6.0 (published releases). Run `mvn -ntp validate`: expect `BUILD SUCCESS`. Only `validate`
    is run, because the current sources need the SNAPSHOT versions to compile — passed: rule passed, `BUILD SUCCESS`.
  - [x] Task 3.4. Run `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'` in the repository: expect `BUILD SUCCESS` — passed.
  - [x] Task 3.5. Check `git diff --stat develop`: only `pom.xml`, `CHANGELOG.md` and `CLAUDE.md` change, plus the plan
    files; the project version in `pom.xml` is still `1.7.0-SNAPSHOT` — passed; both files mention `maven-enforcer-plugin`.
