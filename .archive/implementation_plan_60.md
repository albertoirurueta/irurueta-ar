# Implementation Plan

## Task summary

Source: GitHub issue #60
Base branch: develop
Evidence: none

Issue #60 "Compute rectifying mappings of an image pair from its epipolar geometry" asks for the geometric side of
stereo rectification: from a fundamental matrix, an essential matrix with intrinsic parameters, or two cameras, compute
the mappings that put corresponding points of two images on the same row, in both directions, and the size of the
rectified images. Three methods: planar uncalibrated (Hartley), planar calibrated, and polar (Pollefeys), plus an
automatic choice. No image is read or resampled here.

Choices made on the user's behalf (challenge them in review):

- **New package `com.irurueta.ar.epipolar.rectification`**, following `Corrector`/`CorrectorType`: abstract `Rectifier`
  with `create(...)` factory methods and the enum `RectifierMethod` (`HARTLEY`, `CALIBRATED`, `POLAR`, `AUTOMATIC`).
- **No listener and no locking**, unlike the iterative estimators: every method is a short closed-form computation.
- **Planar rectification can be impossible even with both epipoles outside the images**: the two lines sent to infinity
  are a pair of corresponding epipolar lines, and both must miss their image. When there is no such pair, the planar
  methods throw `RectificationException` (not the epipole-specific one) and `AUTOMATIC` falls back to polar.
- **Both rectified images share one size and one pair of offsets**, so a match has the same row in both and its disparity
  is `xLeft - xRight` without further corrections.
- **Uncalibrated geometry does not fix which half of an epipolar line matches which** when the epipoles are finite. It is
  taken from the cameras if given, else from the matched points if given, else by assuming a relative roll below 90
  degrees. This is documented in the Javadoc and in the documentation page.
- **`CALIBRATED` needs two cameras.** From an essential matrix there are four possible camera pairs, so for that input use
  `HARTLEY`, `POLAR` or `AUTOMATIC`.
- **Test names follow `CLAUDE.md`** (`method_whenCondition_expectedResult`) instead of the names in the issue. The table
  below maps them.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC1 (R2). For a fundamental matrix built from two random cameras with both epipoles outside 640×480 images and 100 exact matches of random 3D points, after applying the two transformations the vertical coordinates of every match differ by at most 1e-6 pixels, and the fundamental matrix of the rectified pair is proportional to that of a pure horizontal translation" | unit tests `HartleyRectifierTest#rectify_whenEpipolesOutsideImages_matchesShareRow` and `#rectify_whenEpipolesOutsideImages_rectifiedFundamentalMatrixIsHorizontalTranslation` | Task 5 | text |
| 2 | "AC2 (R3). For two known cameras with a baseline of 0.1 and a relative rotation of 5 degrees, the rectified cameras have equal rotation and intrinsic parameters, the same centres as the input cameras, and a point at depth 5 gives a disparity that converts back to depth 5 (tolerance 1e-9)" | unit tests `CalibratedRectifierTest#rectify_whenCamerasKnown_rectifiedCamerasShareRotationAndIntrinsics` and `CalibratedRectificationTest#disparityToDepth_whenPointAtKnownDepth_returnsDepth` | Task 3, Task 6 | text |
| 3 | "AC3 (R4). For a forward-moving camera pair (epipole at the centre of both 640×480 images) and 100 exact matches, polar rectification maps every match to the same row within 0.5 pixels" | unit test `PolarRectifierTest#rectify_whenEpipoleInsideImage_matchesShareRow` | Task 7 | text |
| 4 | "AC4 (R5). For each method, mapping 100 random pixels from original to rectified and back returns the original pixel within 1e-6 (planar) or 0.5 pixels (polar), and the reported rectified size contains the mapped corners of the original image" | unit tests `RectifierTest#rectify_whenAnyMethod_mappingsAreInvertible` and `#rectify_whenAnyMethod_sizeContainsMappedCorners` | Task 8 | text |
| 5 | "AC5 (R6). The pair of AC3 given to the planar method throws the specific exception; the automatic method returns a polar result for it and a planar result for the pair of AC1" | unit tests `HartleyRectifierTest#rectify_whenEpipoleInsideImage_throwsEpipoleInsideImageException`, the same in `CalibratedRectifierTest`, `AutomaticRectifierTest#rectify_whenEpipoleInsideImage_returnsPolar` and `#rectify_whenEpipolesOutsideImages_returnsPlanar` | Task 5, Task 6, Task 8 | text |
| 6 | "AC6 (R7). A 3×3 matrix of rank 3 given as epipolar geometry, an image size of 0×480 and two cameras with the same centre each fail with an exception" | unit tests `RectifierTest#setFundamentalMatrix_whenRankIsThree_throwsInvalidFundamentalMatrixException`, `#setLeftImageSize_whenWidthIsZero_throwsIllegalArgumentException`, `#setCameras_whenCentersAreEqual_throwsInvalidPairOfCamerasException` | Task 4, Task 8 | text |
| 7 | "AC7 (R8). `pom.xml` has no new dependency after this change" | manual: `git diff develop -- pom.xml` is empty | Task 10.4 | none |
| 8 | "AC-DOC. Functional documentation: Antora module ROOT (`docs/modules/ROOT/pages/`); pages: `epipolar/rectification.adoc` (new, added to `nav.adoc`), `whats-new.adoc` (update); content: equations, figures, api, workflow; formats: Mermaid for diagrams, SVG for figures, MathJax for equations" | `/iru-update-docs`; the Antora build reports no warnings and `nav.adoc` has the page | Task 9 | none |
| 9 | "R1. ... input is either a `FundamentalMatrix`, an `EssentialMatrix` with the intrinsic parameters of both views, or a pair of `PinholeCamera`" | unit test `RectifierTest#rectify_whenAnyInput_matchesShareRow` | Task 4, Task 8 | text |

## Current code state

- `src/main/java/com/irurueta/ar/epipolar/`: `FundamentalMatrix` (`getInternalMatrix`, `computeEpipoles`,
  `isValidInternalMatrix`, constructor from two cameras), `EssentialMatrix`
  (`toFundamentalMatrix(leftIntrinsics, rightIntrinsics)`), `Corrector` with its `create(...)` factories, and the
  exceptions extending `EpipolarException`. The convention is `x'^T F x = 0`, `x` in the left image and `x'` in the right.
- **These classes modify what they are given.** `FundamentalMatrix.computeEpipoles()` normalizes its own matrix, and
  building one from two cameras normalizes, sign-fixes and decomposes both cameras. Always work on copies
  (`new PinholeCamera(camera)`, `new FundamentalMatrix(f.getInternalMatrix())`).
- `irurueta-geometry` 1.7.0-SNAPSHOT provides `ProjectiveTransformation2D` (constructor from a 3x3 `Matrix`,
  `transform`, `inverseAndReturnNew`, `asMatrix`), `PinholeCamera` (`decompose`, `fixCameraSign`, `getCameraRotation`,
  `getIntrinsicParameters`, `getCameraCenter`, `project`, `getDepth`), `Rotation3D`, `PinholeCameraIntrinsicParameters`.
  `irurueta-algebra` provides `Matrix`, `Utils` (`skewMatrix`, `inverse`, `solve`) and `SingularValueDecomposer`. Neither
  has any rectification code.
- Docs: `docs/modules/ROOT/pages/epipolar/*.adoc` (pattern: `point-correction.adoc`), figures as SVG in
  `docs/modules/ROOT/images/epipolar/`, `nav.adoc`, `whats-new.adoc` (`== Unreleased`), references in `reference.adoc`.
- Consumers: #61 (dense reconstruction) and the future `irurueta-image` library, which resamples whole images, so the
  mappings need variants that write into an existing point instead of allocating.
- The formulas below were checked with a throwaway prototype on 20 camera pairs with 640×480 images (epipole at the
  centre, off-centre, just outside an edge or a corner, almost and exactly at infinity; forward, backward, sideways,
  vertical, verging and rolled motion) and with both signs of F: rows of exact matches agree to about 1e-11 px and the
  polar round trip to about 1e-12 px.

### Mathematics

Use homogeneous 3-vectors. The image covers `[0, width] × [0, height]`, borders included.

**Normalization.** For each image `N = [s 0 -s·w/2; 0 s -s·h/2; 0 0 1]`, `s = 2 / hypot(w, h)`. Compute with
`f = N'^-T F N^-1`, scaled to unit Frobenius norm. `e`, `e'` are the unit right and left null vectors of `f`, with the
sign that makes their third coordinate `>= 0`.

**Pencil.** `a, b` are orthonormal with `b = e × a`, `a = unit(e × u)`, `u` the coordinate axis where `|e|` is smallest.
A line through `e` is `l(φ) = cos φ · a + sin φ · b`. The corresponding right line is `l' = f [e]x l`. Nothing divides by
the third coordinate of `e`, so epipoles at infinity need no special case.

**Hartley.** (normalized coordinates, `o = (0, 0, 1)` is the image centre)

1. If an epipole is inside its image, throw `EpipoleInsideImageException`.
2. Line sent to infinity: collect the angles `φ` in `[0, π)` at which `l(φ)` or its right line passes through one of the
   four corners of its image (8 angles: `atan2(-a·c, b·c) mod π`, and the same with `f [e]x a`, `f [e]x b`). Between two
   consecutive angles (cyclic, period π) the lines either hit or miss the images: test the midpoint. Discard intervals
   narrower than 1e-9. If none is free, throw `RectificationException`. Preferred angle: that of the line perpendicular to
   the direction from the centre to the epipole, `(ex·ez, ey·ez, -(ex² + ey²))` (Hartley's choice, least distortion at
   the centre). If it is in a free interval, clamp it to the interval shrunk by 10% at each end; if not, take the middle of
   the widest free interval.
3. Left rows: `h3 = l(φ)` scaled so that `h3·o = 1`; `h2 = e × o` scaled so that `(h2x, h2y)` is a unit vector, with
   `h2y >= 0`; `h1 = (h2y, -h2x, 0)`. This is a rotation near the centre.
4. Right rows: with `P = [h2 h3]` (3x2), `[h3' , -h2'] = f P (P^T P)^-1`; scale both by the same factor so that
   `h3'·o = 1`. This makes rows equal exactly, without using matches.
   `g = (h2'x - h2'z·h3'x, h2'y - h2'z·h3'y)`, `h1' = (gy, -gx, 0)`.
5. With at least 3 matches: least squares `a·x' + b·y' + c ≈ x` over the rectified coordinates, then
   `h1' ← a·h1' + b·h2' + c·h3'`. If the system is singular or `a <= 0`, keep `h1'` and only add the mean of `x - x'` as `c`.
6. `H = diag(1/s, 1/s, 1) [h1; h2; h3] N`, and the right one with the same `s` (left) and `N'`.

**Calibrated.** On decomposed copies: `x = ±unit(C' - C)`, with the sign that gives a positive dot product with the first
row of the left rotation; `y = unit(z × x)`, `z` the mean of the third rows of both rotations; `z_r = x × y`.
`R = [x; y; z_r]`. `K` = mean of both intrinsic matrices with zero skewness. `H = K R (M)^-1`, `M` the left 3x3 block of the
original camera matrix. Epipole inside an image: `EpipoleInsideImageException`. A line at infinity (`third row of H`)
hitting its image, or `z × x` null: `RectificationException`. The rectified cameras are `(K, R, C)` and `(K, R, C')`.
Depth in the rectified cameras: `K(0,0) · B / (xLeft - xRight)`, `B = x·(C' - C)` signed.

**Common offsets (both planar methods).** Bounding box of the 8 mapped corners; translate both transformations by
`(-minX, -minY)` (calibrated: by moving the principal point of `K`, so the cameras stay consistent). Size:
`ceil(maxX - minX)`, `ceil(maxY - minY)`.

**Polar.** (normalized coordinates)

1. Oriented half-lines: a point `x` gives `l = e × x = p1·a + p2·b` and `φ = atan2(p2, p1)`, now over 2π. The same with
   `e'`, `a'`, `b'` in the right image. `p' = M p`, `M_ij = -(basis'_i)·(f [e]x basis_j)` (2x2), up to a sign.
2. `flip = sign(det M)`. The sign of `M`:
   - from cameras: for the left centre `x0`, the true right half-line is
     `sign(e'·N'P'C) · (N'P'C × N'M'M^-1 N^-1 o)` with sign-fixed cameras (determinant of the 3x3 block > 0). Choose the
     sign of `M` that gives a positive dot product with it;
   - else from matches: majority of the signs of `(e' × x')·(M-mapped line of x)`;
   - else the sign that makes `Σ flip · d(l)·d'(l')` positive over the four corners and the centre.
   Here `d(l) = (ly, -lx) / hypot(lx, ly)` is the direction of the half-line, away from the epipole.
3. Row range: an image that contains its epipole covers 2π. Otherwise its arc is given by the angles of its corners,
   unwrapped around the angle of its centre. Right angles are brought to the left pencil with `M^-1`. Start `φ0` after the
   largest gap that neither arc covers; the range is 2π minus that gap (all 2π if there is none).
4. Row table: `t_0 = 0`, `t_(k+1) = t_k + 1 / v`, `v = max(1, v_left, v_right)`, up to the range (last step cut).
   `v_i(φ) = max over corners c of |dl⊥·c| / (|n| s_i)`, `n = (lx, ly)`, `dl` the derivative of `l(φ)` (for the right image
   of `M l(φ)`) and `dl⊥ = dl - ((dlx·lx + dly·ly)/|n|²) l`; `v_i = 0` outside the arc of image `i`. So no image loses
   pixels. The row of `φ` is a linear interpolation in the table (`Arrays.binarySearch`); both images use the same table,
   so rows of exact matches are equal.
5. Column, with `E = (ex, ey)`, `w = ez`: `q = x·(w x - 2E) / ((|w x - E| + |E|) s)`, the distance to the epipole minus the
   distance from the epipole to the centre, valid also for `w = 0`. The right one is multiplied by `flip`.
6. Inverse: `φ` from the table, `l`, `d = d(l)`, foot point `p = -lz (lx, ly)/|n|²`,
   `off = -|p|² w / (|E| - E·d)` if `E·d < 0`, else `-(E·d + |E|)/w`; `x = p + (q s - off) d`. A column that is behind the
   epipole (`w > 0` and distance `(q s + |E|/w) < 0`) has no original point.
7. Column range: over both images, the values at the corners and at the point of the image closest to the epipole. Same
   offset for both images.
8. Upright result: if the epipole is outside the left image and the half-line through its centre points left
   (`dx < 0`), reverse both rows and columns of both images.

## Implementation steps

### Group 1 - Independent types (Parallelizable: yes)

- [x] Task 1. Add the exceptions and the method enum _(java)_ — tests in RectificationExceptionTest, EpipoleInsideImageExceptionTest, RectifierMethodTest (100% line coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. `RectificationException extends EpipolarException`, and `EpipoleInsideImageException extends
    RectificationException`, each with the four constructors of `InvalidPairOfCamerasException`
  - [x] Task 1.2. Enum `RectifierMethod`: `HARTLEY`, `CALIBRATED`, `POLAR`, `AUTOMATIC`
  - [x] Task 1.3. `package-info.java` of `com.irurueta.ar.epipolar.rectification`, and one test class per type
- [x] Task 2. Add the mappings _(java)_ — tests in HomographyRectificationMappingTest (100% line and branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Interface `RectificationMapping`:

    ```java
    /** Returns false, leaving result unchanged, when the point has no counterpart. */
    boolean toRectified(Point2D original, Point2D result);
    boolean toOriginal(Point2D rectified, Point2D result);
    ```

    State in the Javadoc that a point outside the image is still mapped when it has a counterpart, so callers check bounds
  - [x] Task 2.2. `HomographyRectificationMapping` from a `ProjectiveTransformation2D`: keeps both directions, exposes
    `getTransformation()` as a copy, returns false for points on the line at infinity
  - [x] Task 2.3. `HomographyRectificationMappingTest`: round trip, point at infinity, non-invertible transformation

### Group 2 - Results and base class (Parallelizable: yes)

- [x] Task 3. Add the results _(java)_ — tests in RectificationTest, PlanarRectificationTest, CalibratedRectificationTest (100% line coverage for Rectification and PlanarRectification, 15/17 for CalibratedRectification), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. `Rectification`: `getMethod()`, `getLeftMapping()`, `getRightMapping()`, `getWidth()`, `getHeight()`
  - [x] Task 3.2. `PlanarRectification extends Rectification`: `getLeftTransformation()`, `getRightTransformation()`
  - [x] Task 3.3. `CalibratedRectification extends PlanarRectification`: `getLeftCamera()`, `getRightCamera()`,
    `getBaseline()` (signed), `disparityToDepth(double)`. A disparity of 0 gives an infinite depth: document it
  - [x] Task 3.4. One test class per result, including
    `CalibratedRectificationTest#disparityToDepth_whenPointAtKnownDepth_returnsDepth`
- [x] Task 4. Add the abstract `Rectifier` and the shared helper _(java)_ — tests in RectifierTest, EpipolarPencilTest (Rectifier 103/109 lines, 41/42 branches; EpipolarPencil 100%), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. `Rectifier`, inputs: `setFundamentalMatrix(FundamentalMatrix)`,
    `setEssentialMatrix(EssentialMatrix, PinholeCameraIntrinsicParameters, PinholeCameraIntrinsicParameters)`,
    `setCameras(PinholeCamera, PinholeCamera)` (each replaces the previous one), `setLeftImageSize(int, int)`,
    `setRightImageSize(int, int)`, `setMatchedPoints(List<Point2D>, List<Point2D>)` (optional), with getters.
    `isReady()`, `abstract RectifierMethod getMethod()`, and
    `abstract Rectification rectify() throws NotReadyException, EpipolarException`. The factory is added in Task 8
  - [x] Task 4.2. Validation in the setters: sizes not positive, or match lists of different size, throw
    `IllegalArgumentException`; a matrix that is missing or not of rank 2 throws `InvalidFundamentalMatrixException`; cameras
    whose centres are at infinity or closer than 1e-12 times `max(1, |C|)` throw `InvalidPairOfCamerasException`
  - [x] Task 4.3. Package-private `EpipolarPencil`: normalization, null vectors, basis, `f [e]x`, corners, and "epipole
    inside the image", as defined in "Mathematics". Used by the Hartley, calibrated and polar methods, so that CPD stays at 0
  - [x] Task 4.4. `RectifierTest` (validation, with a `CALLS_REAL_METHODS` mock) and `EpipolarPencilTest`. Check that the
    input matrices and cameras are not modified

### Group 3 - The three methods (Parallelizable: yes)

- [x] Task 5. Add `HartleyRectifier` _(java)_ — tests in HartleyRectifierTest (98.6% line, 97.0% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues. The smaller disparity range with matches is tested on a thin scene: an affine least-squares fit does not guarantee it in general.
  - [x] Task 5.1. Implement it as in "Mathematics", split into small private methods
  - [x] Task 5.2. `HartleyRectifierTest`: the tests of rows 1 and 5; matches reduce the disparity range against the result
    without matches; fewer than 3 or collinear matches; epipole at infinity; epipoles outside but no free pair of lines
    (`RectificationException`)
- [x] Task 6. Add `CalibratedRectifier` _(java)_ — tests in CalibratedRectifierTest (97.2% line, 100% branch coverage) and PlanarFrameTest (PlanarFrame, shared by both planar methods: 96.2% line, 100% branch), no new Checkstyle/PMD/CPD/SpotBugs issues. Also throws `RectificationException` when an image would lie behind the rectified camera.
  - [x] Task 6.1. Implement it as in "Mathematics". Without cameras, `isReady()` is false
  - [x] Task 6.2. `CalibratedRectifierTest`: the tests of rows 2 and 5; matches share the row within 1e-6; the
    transformations agree with projecting through the rectified cameras; right camera at the left of the left one
    (negative baseline, positive depth); cameras with different intrinsic parameters
- [x] Task 7. Add `PolarRectifier` _(java)_ — tests in PolarRectifierTest and PolarRectificationMappingTest (Polar classes 98.5% line, 95.2% branch coverage), no new Checkstyle/PMD/CPD/SpotBugs issues. Deviations: the sign of M from cameras is scored over the centre and corners; row steps stop at arc starts; the last two row steps are split; with one epipole inside, the turn starts opposite the other arc; the table is capped at 4,194,304 rows.
  - [x] Task 7.1. Package-private `PolarRectificationMapping implements RectificationMapping`: one image, sharing the row
    table with the other one. The epipole itself and columns behind it have no counterpart (return false)
  - [x] Task 7.2. `PolarRectifier`: orientation, arcs, row table, ranges and size, as in "Mathematics"
  - [x] Task 7.3. `PolarRectifierTest` and `PolarRectificationMappingTest`: the test of row 3; matches share the row for
    epipoles outside, exactly at infinity, and inside only one image; backward motion; a relative roll of 180 degrees
    gives the right rows with cameras and with matches; F and -F give the same rows for matches; rotated and swapped views
    are not mirrored

### Group 4 - Factory and automatic method (Parallelizable: yes)

- [x] Task 8. Add `AutomaticRectifier` and `Rectifier.create` _(java)_ — tests in AutomaticRectifierTest and RectifierTest (AutomaticRectifier 100% line and branch coverage, Rectifier 96.5% line, 100% branch), full suite 3203 tests with 0 failures and 3 skipped, no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 8.1. `AutomaticRectifier`: tries the planar method (`CalibratedRectifier` with cameras, else
    `HartleyRectifier`) and uses `PolarRectifier` when it throws `RectificationException`. `getMethod()` of the rectifier is
    `AUTOMATIC`; the result reports the method used
  - [x] Task 8.2. `Rectifier.create(RectifierMethod)` and `Rectifier.create()` (`AUTOMATIC`), with a `switch` expression
  - [x] Task 8.3. `AutomaticRectifierTest` (row 5, and the fallback when no planar rectification exists), and in
    `RectifierTest` the factory tests and rows 4, 6 and 9 for every method

### Group 5 - Documentation (Parallelizable: yes)

- [x] Task 9. Document rectification — CHANGELOG, new epipolar/rectification.adoc with 2 SVG figures, nav, whats-new and reference; Java examples compile against target/classes; Antora build without warnings; Mermaid check passed. Pollefeys 1999 was already in reference.adoc, so only Hartley 1999 and Fusiello 2000 were added.
  - [x] Task 9.1. `CHANGELOG.md`, `### Added` of `## [Unreleased]`: one entry with the new package and its classes (#60)
  - [x] Task 9.2. Run `/iru-update-docs` with target Antora: new `epipolar/rectification.adoc`, with the structure of
    `point-correction.adoc`:
    - equations: mapping the epipole to infinity, matching transformation, polar parametrization, disparity to depth
    - figures (SVG in `images/epipolar/`): epipolar lines before and after; planar against polar
    - api: examples from a fundamental matrix, from two cameras, and converting a rectified match back to the originals
    - workflow (Mermaid): the automatic choice, with the fallback to polar
    - limits: large planar images when the epipole is near the border, orientation without cameras or matches
  - [x] Task 9.3. Add the page to `nav.adoc` after `point-correction.adoc`, an entry to `== Unreleased` of
    `whats-new.adoc`, and Hartley 1999, Pollefeys 1999 and Fusiello 2000 to `reference.adoc`
  - [x] Task 9.4. In `docs/`: `npm ci` if `node_modules` is missing, then `npx antora antora-playbook.yml` without warnings.
    `git status` must not show build output

### Group 6 - Verify (Parallelizable: no - checks the result of the previous groups)

- [x] Task 10. Verify the whole change — 3203 tests, 0 failures, 3 skipped; line 94.219%, branch 86.250%; site BUILD SUCCESS; 0 quality findings; no pom.xml diff; 20/20 runs of 199 tests passed
  - [x] Task 10.1. Through the `iru-gate-runner` agent, the full suite:
    `mvn -ntp clean jacoco:prepare-agent verify jacoco:report javadoc:jar source:jar -P '!extras'`. Expect no failures, more
    than 3004 tests, 3 skipped, and coverage not below the baselines of `CLAUDE.md`
  - [x] Task 10.2. `mvn -ntp site -Djacoco.skip -DskipTests -P '!extras'`: `BUILD SUCCESS`
  - [x] Task 10.3. Checkstyle (main and test), PMD, CPD and SpotBugs: 0 findings
  - [x] Task 10.4. `git diff develop -- pom.xml` is empty (AC7)
  - [x] Task 10.5. Run the tests of the new package 20 times, to find randomised tests that fail intermittently. Limit the
    random cameras to ranges where the condition under test holds, or use fixed seeds, instead of retrying or loosening
    tolerances
