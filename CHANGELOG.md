# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Added detection of bad views to `SparseReconstructor` and `KnownBaselineSparseReconstructor`: `ViewStatistics` of every
  accepted or rejected view (listener method `onViewProcessed`), a quality score for the cameras of additional views,
  settings for the minimum inliers, inlier ratio and points and the maximum median reprojection error of additional
  views, a minimum triangulation angle of the initial pair, and the reasons `QUALITY_BELOW_MINIMUM`, `PARALLAX_TOO_LOW`
  and `ADJUSTMENT_FAILED` (#104).
- Added recovery to the same re-constructors: `onTrackingLost` after `maxConsecutiveRejectedViews`, and
  `startNewReconstruction()`, which keeps the previous reconstructions, readable with `getPreviousReconstructions()`
  (`PreviousReconstruction`) (#104).
- Added guards of the bundle adjustments: discarding results that did not converge, separate time budgets for local and
  final adjustments, and withdrawing the last view after a number of failed local adjustments (#104).
- Added `CameraStorage.removeCamera` and `SampleStorage.removeViewSamples` (#104).

- Added `ReconstructionFailureReason`, the reason why a sparse re-constructor fails or rejects a view, and
  `ReconstructionStepException`, which wraps a checked exception so that it can be given as the cause. The three base
  listeners have new overloads of `onFail` and `onSamplesRejected` that receive the reason and the cause, which do
  nothing by default; the sequence listeners also have `onReconstructionAdjustmentResult`, with the
  `BundleAdjusterResult` of every adjustment that gives one, and an overload of `onReconstructionAdjustmentFailed` with
  the cause. All sparse re-constructors have `getFailureReason()`, and the paired-views and two-views ones now also have
  `getFailureCause()` (#103).
- Added opt-in benchmarks of the sparse reconstruction (with Java Flight Recorder profiles), the robust estimation of the
  fundamental matrix, triangulation, bundle adjustment and the temporary file storage, and a documentation page with how
  to run them and the recorded performance baseline (#102).
- Added `com.irurueta.geometry.Copyable` (`copy()`, `copyFrom` and `copyTo`) and public copy constructors to the
  entities containing data: `QRPattern2D` and `CirclesPattern2D` (through `Pattern2D`), `CameraCalibratorSample`,
  `FundamentalMatrix`, `EssentialMatrix`, `HomographyDecomposition`, `ReconstructedPoint3D`, `Sample2D`,
  `MatchedSamples`, `EstimatedCamera`, `EstimatedFundamentalMatrix`, `BundleAdjusterConfiguration`,
  `TemporaryFileReconstructionStorageConfiguration` and the configurations of the sparse re-constructors.
  `PointColorData` also implements the interface and has a `protected` copy constructor for its subclasses. Copies are
  deep, and instances can only be copied from instances of the same concrete class, otherwise an
  `IllegalArgumentException` is thrown (so `new FundamentalMatrix(essentialMatrix)` fails). A copy of
  `MatchedSamples` or `EstimatedFundamentalMatrix` keeps the sharing of the original: samples sharing a reconstructed
  point share a single copied point (#81).
- Added `CameraCalibrator.getEstimatedDistortedCamera()` and `CameraCalibratorSample.getDistortedCamera()`, which give
  the calibrated device and each view as a `DistortedPinholeCamera`, with the radial distortion in normalised
  coordinates (all coefficients zero when distortion is not estimated). The camera of the device has an identity rotation
  and is centred at the origin. Both are null until a calibration succeeds, the camera of a view is also null when its
  pose cannot be computed, and each call returns a new independent instance (#51).
- Added `ReconstructionDistanceEstimator`, which gives the distance between two reconstructed points, or the length of a
  path through several of them, with its variance and standard deviation (`ReconstructionDistance`), treating the points
  as independent, correlated or whichever is possible (`ReconstructionDistanceCorrelationMode`), optionally with the
  relative error of the scale; `getPointsJointCovariance(List<String>)` in `SparseReconstructor` and
  `KnownBaselineSparseReconstructor`; `BundleAdjusterConfiguration.setJointCovariancePointIds(List<String>)`, and
  `BundleAdjusterResult.getJointCovariance()` with a new constructor taking it (#91).
- Added `ReconstructedPoint3D.getAccuracy(confidence)` and `getAccuracy(confidence, relativeScaleError)`, and
  `EstimatedCamera.getCenterAccuracy(confidence)` and `getCenterAccuracy(confidence, relativeScaleError)`, which give
  the error ellipsoid (`Accuracy3D`) of a point or camera centre from its covariance, optionally including the relative
  error of the scale; and `EstimatedCamera.getRotationStandardDeviations()` and
  `getIntrinsicParametersStandardDeviations()` (#90).
- Added the covariance of the estimated intrinsic and radial distortion parameters to `AlternatingCameraCalibrator` and
  `ErrorOptimizationCameraCalibrator`, from the residuals of the markers: `CameraCalibrator.getCovariance()`,
  `isCovarianceKept()` and `setCovarianceKept(boolean)` (enabled by default). `AlternatingCameraCalibrator` also has
  `getMaxPolishingIterations()`, `setMaxPolishingIterations(int)` (1000 by default) and `isPolishingConverged()` (#89).
- Added `setCovariances(List<Matrix>)`, `getCovariances()` and `getIntrinsicParametersCovariance()` to the image of the
  absolute conic, dual absolute quadric and Kruppa estimators, and `setResultRefined(boolean)` (disabled by default),
  `isResultRefined()` and `getInliers()` to the robust image of the absolute conic estimators. With the rank-3
  constraint enforced (the default) the quadric estimators return no covariance, because the estimation cannot then be
  differentiated reliably; call `setSingularityEnforced(false)` to get it (#89).
- Added a covariance for every inlier point and every camera of `SparseReconstructor` and
  `KnownBaselineSparseReconstructor`, with or without bundle adjustment, propagated from the noise of the 2D samples;
  `setPointsCovarianceKept(boolean)` and `setInitialCamerasCovarianceKept(boolean)` (both enabled by default) in their
  configurations; `setBaselineStandardDeviation(double)` in `KnownBaselineSparseReconstructorConfiguration` (0 by
  default); and `KnownBaselineSparseReconstructor.getRelativeScaleError()` (#88).
- Added bundle adjustment of cameras and 3D points to `com.irurueta.ar.sfm`, which refines all of them together by
  minimizing the squared distances between the 2D samples and the projections of the points, keeping position,
  orientation and scale: `BundleAdjuster` and `InMemoryBundleAdjuster`; the input `BundleAdjusterInput`, readable by
  groups of points, `InMemoryBundleAdjusterInput` and `BundleAdjusterPointGroup`; `BundleAdjusterConfiguration` and
  `BundleAdjusterIntrinsicsMode` (fixed, shared or per view intrinsic parameters, held cameras and points, quality
  scores, outliers and covariances); `BundleAdjusterResult` (errors, passes, covariances, outliers and undetermined
  elements); and `BundleAdjusterListener` (progress). The adjustment can be cancelled, and the input is not modified
  (#73).
- Added the package `com.irurueta.ar.epipolar.rectification`, which computes the mappings that put corresponding points
  of two images on the same row, and the size of the rectified images, from a fundamental matrix, an essential matrix
  with intrinsic parameters or two cameras: `Rectifier` and `RectifierMethod`, `HartleyRectifier` (planar,
  uncalibrated), `CalibratedRectifier` (planar, with disparity to depth conversion), `PolarRectifier` (any camera
  motion) and `AutomaticRectifier`; `RectificationMapping` and `HomographyRectificationMapping`; the results
  `Rectification`, `PlanarRectification` and `CalibratedRectification`; and `RectificationException` and
  `EpipoleInsideImageException` (#60).
- Added copy constructors and `copy()` to `ImageOfAbsoluteConic`, `DualImageOfAbsoluteConic` and
  `DualAbsoluteQuadric` (#34).
- Added `ErrorOptimizationCameraCalibrator.isFitConverged()` and a non-convergence fallback: when the fit does not
  converge (too many iterations or a singular matrix) or yields non-finite parameters, the state with the lower error
  is kept and `isFitConverged()` returns false (#47).
- Added the opt-in benchmark `ErrorOptimizationCameraCalibratorBenchmarkTest`, which measures time, accuracy and
  non-convergence rate of `ErrorOptimizationCameraCalibrator` for 20, 100 and 500 views and a grid of Levenberg-Marquardt
  settings. It is skipped unless run with `-Dbenchmark=true` and writes Markdown tables to
  `target/benchmark/error-optimization-calibrator.md` (#55).
- Added `getSeed()` and `setSeed(Long)` (`null` by default, meaning unseeded sampling) to the robust estimators of
  image of the absolute conic, dual absolute quadric, fundamental matrix and single point triangulation, and to
  `CameraCalibrator`, which passes the seed to its homography, image of the absolute conic and radial distortion
  estimators. A seeded calibration repeated on the same data gives the same result. The benchmark and the tests of
  `ErrorOptimizationCameraCalibrator` now use fixed seeds instead of retrying (#59).
- Added `getSeed()` and `setSeed(Long)` (`null` by default, meaning unseeded sampling) to the configuration of all the
  sparse re-constructors. The seed is passed to the robust estimators they create: fundamental matrix, planar
  homography, additional cameras (EPnP, UPnP and DLT) and point triangulation. A seeded reconstruction repeated with the
  same configuration and data gives the same result.
- Added the ability to keep the whole reconstruction of `SparseReconstructor` and `KnownBaselineSparseReconstructor`
  while views are added, and after the process finishes, is cancelled or fails: cameras, points and samples are kept in
  a `ReconstructionStorage` (`InMemoryReconstructionStorage` by default, failures reported with
  `ReconstructionStorageException`), and are read with `getMetricCameras()`, `getEuclideanCameras()`,
  `getMetricCamera(int)`, `getEuclideanCamera(int)`, `getPointIds()`, `getMetricPoints()`, `getEuclideanPoints()` (both
  also by ids) and `getPointSamples(String)`. A storage and a `BundleAdjuster` of the caller can be given to new
  constructors, and `getStorage()` and `getBundleAdjuster()` return them (#74).
- Added optional local and final bundle adjustments to those re-constructors, both disabled by default:
  `setLocalAdjustmentEnabled(boolean)`, `setLocalAdjustmentViews(int)` (5 views by default, at least 2) and
  `setFinalAdjustmentEnabled(boolean)` in their configurations, and the `default` listener methods
  `onReconstructionAdjusted`, called when an adjustment changes something, and `onReconstructionAdjustmentFailed`,
  called when an adjustment cannot be run or gives a result that cannot be used (#74).
- Added `Sample2D.getPointId()`/`setPointId(String)` and `Sample2D.isInlier()`/`setInlier(boolean)` (#74).
- Added `BundleAdjusterConfiguration.copy()` and a public constructor of `BundleAdjusterResult`, so that callers can
  write their own adjuster (#74).
- Added `CameraStorage`, `PointStorage` and `SampleStorage`, which `ReconstructionStorage` now extends, one for each
  kind of data, so that a caller can implement only one of them, and `CompositeReconstructionStorage`, which builds a
  `ReconstructionStorage` out of one of each. `PointStorage.getMaxPointsInMemory()` and
  `SampleStorage.getMaxSamplesInMemory()` (`Integer.MAX_VALUE` by default) tell how much data a storage keeps in
  memory (#75).
- Added `TemporaryFileReconstructionStorage` and `TemporaryFileReconstructionStorageConfiguration`, which keep cameras,
  points and samples, each on its own choice, in temporary files that are deleted when the storage is closed, or when
  the virtual machine ends normally. All data is kept in memory by default (#75).
- Added `TemporaryFileBundleAdjuster`, a `BundleAdjuster` that reads points and samples in blocks (#75).
- Added constructors with a storage and no adjuster to `SparseReconstructor` and `KnownBaselineSparseReconstructor`,
  which use `TemporaryFileBundleAdjuster` when the storage limits the points or samples kept in memory, and
  `InMemoryBundleAdjuster` otherwise (#75).

### Changed

- **Breaking:** in `SparseReconstructor` and `KnownBaselineSparseReconstructor` a second view without usable initial
  cameras, or whose median triangulation angle is below 0.0001 degrees (or below `minInitialTriangulationAngle`), is
  rejected instead of ending the process with `onFail`, and the next view is tried. A configuration that can never
  estimate initial cameras now ends with `onFinish` and no cameras. With the DAQ methods,
  `onFundamentalMatrixEstimated` receives the matrix already corrected for the principal points (#104).
- **Breaking:** `KnownBaselineSparseReconstructor` and `KnownBaselineTwoViewsSparseReconstructor` fail with
  `INVALID_SCALE_OR_BASELINE` when the configured baseline, the estimated one or the scale is not finite and greater than
  0. The first gives no Euclidean camera or point; the second has already delivered them unscaled (#104).
- **Breaking:** custom implementations of `CameraStorage`, `SampleStorage` or `ReconstructionStorage` must implement
  `removeCamera` or `removeViewSamples` (#104).
- `TwoViewsSparseReconstructor` and `KnownBaselineTwoViewsSparseReconstructor` also call `onSamplesRejected` when a
  view has too few samples or matches (#103).
- The paired-views and two-views re-constructors end with `onFail` when their listener, or a step of the process, throws
  a `RuntimeException`, instead of propagating it or rejecting the pair. Calls to `processOneViewPair()` or
  `processOneView()` made from a listener callback while a view is processed return true and do nothing (#103).
- Subclasses of `BaseTwoViewsSparseReconstructor` must not notify failures in `postProcessOne`, and subclasses of
  `PairedViewsSparseReconstructor` must not do it in `transformPairOfCamerasAndPoints`: returning false is enough,
  because the re-constructor notifies the failure (#103).
- **Breaking:** subclasses of `PointColorData` must implement `copy()`, and override `copyFrom`, calling
  `super.copyFrom(other)`, when they have state of their own. Subclasses of `Pattern2D` must implement `copy()` and
  `copyFrom` (#81).
- `BundleAdjusterConfiguration.copy()` now also copies the initial intrinsic parameters, instead of sharing them with
  the original (#81).
- **Breaking:** a literal `null` passed to a constructor of `CameraCalibratorSample`, `FundamentalMatrix` or
  `EssentialMatrix`, which now also have a copy constructor, is ambiguous and needs a cast, for example
  `new FundamentalMatrix((Matrix) null)` (#81).
- A subclass of `PointColorData` that does not declare a `serialVersionUID` can no longer read objects serialized
  before it added `copy()`. The classes of this library keep the `serialVersionUID` they had, so objects serialized by
  earlier versions can still be read (#81).
- Both camera calibrators now also estimate the pose of each view (`CameraCalibratorSample.getCamera()`,
  `getRotation()` and `getCameraCenter()`) when radial distortion estimation is disabled (#51).
- `AlternatingCameraCalibrator`: when distortion is estimated and the polishing does not converge or is not run, the
  homography and pose of each view are now computed again, and `getEstimatedImageOfAbsoluteConic()` now gives the conic
  of the returned intrinsic parameters, so that all of them match the final intrinsic and distortion parameters. A view
  whose homography or pose cannot be computed is left without them (#51).
- **Breaking:** the results of both camera calibrators differ from those of earlier versions. Each homography of a
  pattern with more than 4 markers is now fitted by least squares to its inlier markers, the image of the absolute conic
  is fitted to all inlier homographies instead of being that of a minimal subset, and `AlternatingCameraCalibrator`
  polishes its result when distortion is estimated. On distant noiseless circle views the median focal length error of
  `ErrorOptimizationCameraCalibrator` went from 3.4% to 10.4%, and it converged in 11 instead of 36 of 100 simulations,
  which is fixed by #94 (see "Fixed") (#89).
- Breaking: additional cameras of `SparseReconstructor` and `KnownBaselineSparseReconstructor` have the covariance
  layout of `BundleAdjusterResult`, 6 x 6 with EPnP and no suggested values and 11 x 11 otherwise, instead of the one of
  their robust estimator. `additionalCamerasCovarianceKept` now applies to every additional camera, refined or not, and
  also after an adjustment. With `covariancesKept`, adjustments with fixed intrinsic parameters give 6 x 6 covariances,
  which replace the 11 x 11 ones of UPnP cameras and of the second camera of the first pair. The first pair has
  covariances in this layout too (#88).
- Breaking: with refinement of additional cameras enabled, cameras estimated with UPnP, DLT, or EPnP with suggested
  values are fitted to their inlier samples. With refinement disabled, the robust estimator is no longer asked to keep
  its covariance, which also refined the camera, so unrefined cameras can differ from earlier versions (#88).
- Breaking: when a scale is applied, only the camera centre rows and columns of a camera covariance are multiplied by
  the scale, instead of the whole matrix by the squared scale (#88).
- `ErrorOptimizationCameraCalibrator` now fits with `BlockLevenbergMarquardtMultiDimensionFitter` of
  `irurueta-numerical`, which eliminates the views with the Schur complement, so the cost of each pass grows linearly
  with the number of views and no dense matrix of all the parameters is built. With a circles pattern, 0.5 px of noise,
  the default settings and one seed on one machine, 100 and 500 views calibrations converged in 1.9 s and 9.4 s, at
  24 ms and 111 ms per pass (the dense solver took 1.40 s and 513 s per pass when measured earlier). With 20 views and
  seeds 0-99, accuracy is the same as with the dense solver, and 1 of 100 fits does not converge (2 with the dense
  solver). Each coordinate of a marker is now a separate sample, and the fit is not run when there are not more
  coordinates than parameters (e.g. a QR pattern seen in 2 views with the default settings) (#58).
- `ErrorOptimizationCameraCalibrator`: calibrations with few markers per view, such as QR patterns, are now fitted with
  positive degrees of freedom. They often do not converge, about as often as with the dense solver: with seeds 1-100,
  20 views, 0.5 px of noise and a QR code 0.4 m wide, 56 of 100 fits converged, against 55 (#58).
- `ErrorOptimizationCameraCalibrator`: views with fewer than 3 usable markers, which do not determine their own pose, are
  now left out of the fit and keep their initial pose (#58).
- `ErrorOptimizationCameraCalibrator`: the fallback used when the fit does not converge now compares the sum of squared
  distances (the metric minimized by the solver) instead of the average re-projection error, to decide between the
  initial and the best-fitted parameters (#55).
- `ErrorOptimizationCameraCalibrator`: fitting progress now follows the convergence of the fit instead of the maximum
  number of iterations, so it advances visibly when the fit converges early, and it is reset for the outlier re-fit
  (#55).
- `ErrorOptimizationCameraCalibrator`: outliers are now also searched before the first fit, using the initial
  parameters. The selection is provisional: it is made again from scratch with the fitted parameters, so a marker
  rejected because of a poor initial estimate is used again, and the fit is only repeated when the selection changes
  (#55).
- `ErrorOptimizationCameraCalibrator`: the default tolerance (`DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE`) changed from
  1e-12 to 1e-4, because the benchmark shows the same accuracy with about a quarter fewer passes. Call
  `setLevenbergMarquardtTolerance(1e-12)` to get the previous behaviour. The default maximum number of iterations
  (`DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS` = 1000) is unchanged, because fewer iterations leave more fits not converged
  (#55).
- Updated `irurueta-statistics` and `irurueta-sorting` dependencies to 1.5.0-SNAPSHOT, `irurueta-algebra` to
  1.8.0-SNAPSHOT, `irurueta-numerical` to 1.9.0-SNAPSHOT and `irurueta-geometry` to 1.7.0-SNAPSHOT. All of them are
  snapshots, resolved from the Maven Central snapshots repository (#34, #58).
- Objects serialized with previous versions that contain `irurueta-geometry` entities, including `ImageOfAbsoluteConic`,
  `DualImageOfAbsoluteConic` and `DualAbsoluteQuadric`, can no longer be read, because their default `serialVersionUID`
  has changed (#34).
- Fixed all Checkstyle, PMD, CPD and SpotBugs findings of `src/main` (#35). `mvn checkstyle:checkstyle`,
  `mvn pmd:pmd` (also with `minimumTokens=100` for CPD) and `mvn spotbugs:spotbugs` now use the project configuration
  (`checkstyle.xml`, `spotbugs-exclude.xml`) from the command line, the same one used by the site reports. Numerical
  results and the source-level public API are unchanged.
- Duplicated code of the robust estimators, camera calibrators, estimators, reconstructors and their configurations was
  moved to new package-private base classes and helpers. Public and protected members keep their source signature, so
  callers compile unchanged, but classes compiled against earlier versions must be recompiled (for example the erased
  types of the fluent setters of the reconstructor configurations, of `getListener()`/`setListener()` of the robust
  estimators and of `getListener()` of the reconstructors changed).
- Serialized objects of earlier versions can no longer be read for `BaseSparseReconstructorConfiguration`,
  `BaseTwoViewsSparseReconstructorConfiguration` and `BasePairedViewsSparseReconstructorConfiguration` and their
  subclasses, because their fields moved to new base classes.
- New protected members are visible to subclasses: `distortionMethod`, `distortionEstimator`,
  `distortionEstimatorListener`, `radialDistortionProgress` and `previousNotifiedProgress` in
  `AlternatingCameraCalibrator` and `ErrorOptimizationCameraCalibrator`, and `focalDistanceAspectRatioKnown`,
  `focalDistanceAspectRatio` and `locked` in `KruppaDualImageOfAbsoluteConicEstimator`. The `locked` field of the robust
  estimators is now `volatile`.
- The camera calibrators use the radial distortion model and estimators of `irurueta-geometry` (#41).
  `getDistortion()`, `CameraCalibratorListener.onRadialDistortionEstimationEnds` and the protected fields
  `distortion`, `distortionEstimator` and `distortionEstimatorListener` now use the types of
  `com.irurueta.geometry.distortion` and `com.irurueta.geometry.distortion.estimators`.
- The distortion estimated by the camera calibrators is now refined over the inliers by default, so calibration results
  may change (#41).
- `DistortionException` and `RadialDistortionEstimatorException` no longer extend `ARException`, and `distort` and
  `undistort` declare `DistortionException` (#41).
- `distort` and `undistort` fail for points that are not finite, instead of returning `NaN`. The camera calibrators still
  ignore sampled markers that are not finite, and the pattern markers that an inaccurate homography or camera transforms
  into points at infinity (#41).
- Intrinsic parameters that cannot be inverted now make the robust distortion estimation fail instead of being ignored
  (#41).
- The least mean squared error radial distortion estimator of `irurueta-geometry` no longer normalizes the rows of its
  system of equations, so results with noisy data differ, and are closer to the true distortion. Its weighted variant
  fixes the weights it applies, and points aligned with the distortion center no longer produce `NaN` (#41).
- Applied the code conventions to `src/main/java` and `src/test/java` (member order, `final var`, `switch` form, test
  names, Javadoc on test sources and one test class per public non-interface type), replaced the hand-written callback
  listeners of the tests with Mockito mocks (a new test-scoped dependency, loaded as a Java agent) and added a
  report-only Checkstyle configuration for the test sources, `mvn checkstyle:checkstyle@checkstyle-test`. The public
  API and numerical results are unchanged (#36).
- The build of a release version now fails if it depends on SNAPSHOT versions (`maven-enforcer-plugin`) (#69).
- Breaking: the sparse multiple view re-constructors require an id on every sample given in `onRequestSamples`, unique
  in its view. A view with a missing or repeated id is rejected (`onSamplesRejected`) (#74).
- Breaking: matches given in `onRequestMatches` identify samples by view id and `Sample2D.getId()`, and points by the id
  of their reconstructed point. For the first two views a match names one sample of each view. For later views it has the
  sample of the current view and names a point (`setReconstructedPoint`), earlier samples, or both, and earlier samples
  only need their id. A match naming two points joins them into the oldest one. A match is ignored if it names an unknown
  sample or point, a sample without coordinates, no sample or several samples of the current view, or if what it would
  join has two different samples of one view. `allPreviousViewSamples` are the stored samples of the last accepted view,
  with their point ids and, from the third view on, their points (#74).
- Breaking: points get ids that are unique in the whole reconstruction and do not change, instead of starting at "0" on
  each view (#74).
- Breaking: samples whose reprojection error exceeds `getPointTriangulatorThreshold()` are marked as outliers, and so are
  points with fewer than 2 inlier samples or behind a camera that sees them. Outlier points are not used to estimate the
  next camera. The points of the first pair keep the validity marks of the initial cameras estimator, and are marked by
  reprojection error only once a later view extends them or an adjustment marks them again. With noisy data the marks are
  only reliable with the local adjustment enabled: in test sequences of 10 views with 0.5 px of noise, 5% of displaced samples and a threshold of
  3 px (seeds 0 to 19), between 28% and 73% of the correct samples were marked without it (#74).
- Breaking: the `previousViewId` given to `onRequestSamples` is the id of the last accepted view (#74).
- Breaking: points are triangulated with `getRobustPointTriangulatorMethod()` (PROMedS by default, `null` for the
  non-robust triangulator) instead of the robust method of the additional cameras. The non-robust triangulator leaves
  out the samples already marked as outliers when 2 or more inliers remain (#74).
- Breaking: finished, cancelled and failed are final states. `processOneView()` returns false and notifies nothing until
  `reset()` is called, and exactly one of `onFinish`, `onCancel` and `onFail` is called for each process. `reset()` also
  empties the storage. A runtime exception of a listener, of the storage or of a step of the process makes it fail, and
  `getFailureCause()` returns it (#74).
- Breaking: with EPnP and no intrinsic parameters for the additional cameras, the view is rejected (#74).
- A point that cannot be triangulated is skipped instead of stopping the process, and a view whose camera cannot be
  estimated is rejected, so that the next one can be processed (#74).

### Fixed

- `PairedViewsSparseReconstructor`, `TwoViewsSparseReconstructor` and `KnownBaselineTwoViewsSparseReconstructor` kept
  processing views after a failure, so that `start()` could loop or notify more than once. A failure is now terminal until
  `reset()` is called. The paired-views re-constructor also notified missing intrinsic parameters twice (#103).
- Fixed the low convergence rate of `ErrorOptimizationCameraCalibrator` with harder data (#94). The accurate
  homographies of #89 absorb a slight distortion, so the initial distortion coefficients are almost zero, which exposed
  two defects of the calibrator. The derivatives were estimated with a step relative to the value of each parameter
  only, so those of almost null parameters were exactly zero and the first system of the fit was singular; a minimum
  step is now used. And a converged fit was reported as failed when only the system solved to obtain its covariance was
  singular; the fit is now continued without covariance, so `isFitConverged()` is true and `getCovariance()` is null. In
  100 simulations of each kind, convergence went from 11 to 99 on distant noiseless circle views (61 of them without
  covariance) and from 66 to 97 with a noisy QR pattern. The median focal length error of the distant views stays at
  10.4%: it comes from the refinement of the image of the absolute conic, not from the fit. Fits that used to stop at
  their first system now run, so calibrations of this kind of data with many views take noticeably longer.
- Fixed `KruppaDualImageOfAbsoluteConicEstimator` with a known aspect ratio (the default), which returned a wrong focal
  length for about half of the scenes, and failed or returned a wrong one for most of them with focal lengths of
  hundreds of pixels or more. It took the first valid root of a single equation; it now takes the one that best
  satisfies the others too, and solves the equations at a suitable scale. This affects
  `DualImageOfAbsoluteConicInitialCamerasEstimator` and the re-constructors when they use the dual image of the absolute
  conic, whose results differ from those of earlier versions.
- Fixed `KruppaDualImageOfAbsoluteConicEstimator` with an unknown aspect ratio, which failed or returned wrong focal
  lengths for about 98% of the scenes with focal lengths of 50 pixels, and for all of them with 1000 pixels, even with an
  exact fundamental matrix. It now finds every pair of focal lengths that satisfies the equations. There can be up to
  three, which the fundamental matrix cannot tell apart, and the one with the squarest pixels is returned: the actual
  one if pixels are square, and in about 95% of the scenes with aspect ratios of 0.7 or 1.2.
- Fixed the single point triangulators (`LMSEHomogeneousSinglePoint3DTriangulator`,
  `LMSEInhomogeneousSinglePoint3DTriangulator`, `WeightedHomogeneousSinglePoint3DTriangulator` and
  `WeightedInhomogeneousSinglePoint3DTriangulator`), which only used the vertical coordinate of the sample of the last
  view: the first equation of each view overwrote the second one of the previous view. Points triangulated from noisy
  samples change. When an LMSE solution is not allowed, the first 2 views are used, instead of 3.
  The re-constructors now allow it, so that their points are fitted to all their inlier samples (#88).
- The relative pose of the first pair of cameras obtained from an essential matrix is now fitted to the matched points,
  so that its reprojection error is close to that of the fundamental matrix instead of several pixels (#83). This affects
  `EssentialMatrixInitialCamerasEstimator` and the initial methods and re-constructors that use it, whose results differ
  from those of earlier versions.
- In `SparseReconstructor` and `KnownBaselineSparseReconstructor`, cameras estimated with EPnP are refined when the
  refinement of additional cameras is enabled (their covariance is then the 6 x 6 one of the refined pose), points
  triangulated with a robust method are fitted again to their inlier
  samples, and the samples of the first pair are marked as outliers by their reprojection errors (#83).
- `FundamentalMatrixRefiner` now refines the matrix, keeping its rank 2. Its fit had no effect (#83).
- Fixed visibility across threads of the state of the sparse reconstructors (`finished` flag and view counter), which
  can be read from a thread other than the one running the reconstruction (#35).
- Fixed the sample assigned to each point in `ErrorOptimizationCameraCalibrator`. All points were assigned to the first
  sample unless the distortion method was PROSAC or PROMedS, and samples without homography shifted the following ones.
  The fitting step that uses this assignment now runs (#47).
- Fixed `ErrorOptimizationCameraCalibrator`, whose Levenberg-Marquardt fit was never executed. It now runs, so
  calibration results change when radial distortion is estimated (#47).
- Fixed the rotation parametrization of the cost function of `ErrorOptimizationCameraCalibrator`, so the fit optimizes
  the rotations consistently (#47).
- Fixed the consistency of the intrinsic parameters used with the distortion in `ErrorOptimizationCameraCalibrator`
  during the fit (#47).
- The fit of `ErrorOptimizationCameraCalibrator` leaves out sampled markers that are not finite and markers that
  cannot be evaluated for the initial estimate, rejects parameters for which the remaining markers cannot be
  evaluated, and is repeated without outliers (markers whose re-projection error is above 3 robust standard
  deviations after the first fit). The re-projection errors it compares are computed over the markers it uses (#47).
- Fixed `DualAbsoluteQuadric.getPlaneAtInfinity()`, which rejected some valid quadrics with an
  `InvalidPlaneAtInfinityException` when the plane at infinity was close to the origin.
- Fixed `DualAbsoluteQuadric.getPlaneAtInfinity()`, which returned a wrong plane instead of throwing
  `InvalidPlaneAtInfinityException` for some quadrics with large or non-finite parameters.
- Fixed `onRequestSamples` of the sparse multiple view re-constructors receiving 0 as the previous view id when the
  third view was requested (#74).
- Fixed their points being triangulated with the robust method configured for the additional cameras, and point ids
  being repeated between views (#74).
- Fixed a failed sparse multiple view reconstruction continuing to request views after `onFail`, and
  `KnownBaselineSparseReconstructor` calling `onFail` twice (#74).
- Fixed a sparse multiple view reconstruction that could not go on after its first view was rejected (#74).
- Fixed `cancel()` not ending a sparse multiple view reconstruction, so that `start()` kept processing views (#74).

### Removed

- Removed the `com.irurueta.ar.slam` package (`BaseSlamEstimator`, `SlamEstimator`, `ConstantVelocityModelSlamEstimator`,
  `AbsoluteOrientationSlamEstimator`, `AbsoluteOrientationConstantVelocityModelSlamEstimator`, the SLAM calibrators and
  their related classes) and the `*Slam*` sparse reconstructors of the `sfm` package (`Slam*SparseReconstructor`,
  `AbsoluteOrientationSlam*SparseReconstructor` and their constant-velocity-model variants, including the
  `BaseSlam*` base classes, their configurations and listeners), together with `hasAbsoluteOrientation`. Motion
  estimated from IMU measurements by these classes was wrong by design. Correct inertial navigation is provided by
  `irurueta-navigation-inertial` and `irurueta-android-navigation-inertial`. Use `KnownBaselineSparseReconstructor` or
  `KnownBaselineTwoViewsSparseReconstructor` to obtain metric scale (#44).
- Removed the radial distortion classes of `com.irurueta.ar.calibration`: `Distortion`, `DistortionException`,
  `DistortionKind`, `RadialDistortion` and `RadialDistortionException`. Use the classes of the same name of
  `com.irurueta.geometry.distortion` of `irurueta-geometry` instead (#41).
- Removed the radial distortion estimators of `com.irurueta.ar.calibration.estimators`:
  `RadialDistortionEstimator`, `LMSERadialDistortionEstimator`, `WeightedRadialDistortionEstimator`,
  `RadialDistortionEstimatorException`, `RadialDistortionEstimatorListener`, `RadialDistortionEstimatorType`,
  `RadialDistortionRobustEstimator`, `RadialDistortionRobustEstimatorListener` and the `RANSAC`, `LMedS`, `MSAC`,
  `PROSAC` and `PROMedS` `RadialDistortionRobustEstimator` classes. Use the classes of the same name of
  `com.irurueta.geometry.distortion.estimators` of `irurueta-geometry` instead (#41).
- Breaking: removed `MatchedSamples.getCameras()` and `setCameras()`. The re-constructors keep the cameras themselves
  (#74).

## [1.6.2] - 2026-11-25

### Changed

- Updated `irurueta-numerical` dependency to 1.7.1 and `irurueta-geometry` dependency to 1.6.2.

## [1.6.1] - 2026-11-15

### Changed

- Updated `irurueta-numerical` and `irurueta-geometry` dependencies to 1.6.1, and `irurueta-statistics`,
  `irurueta-sorting`, and `irurueta-algebra` dependencies to 1.4.1.
- Rewrote documentation pages and figures (calibration, self-calibration, epipolar geometry, robust estimation,
  structure from motion, reference), adding page descriptions, keywords, and links to source and Javadoc.

### Fixed

- Documentation vector/matrix notation, epipolar and calibration figures, and unreachable bibliography links.

## [1.6.0] - 2026-07-25

### Added

- Published new project documentation as an Antora site (`docs/`), covering camera calibration, self-calibration,
  epipolar geometry (essential/fundamental matrices, point correction), robust vs. non-robust estimation, and
  structure-from-motion/SLAM reconstruction, plus an expanded `README.md` with a usage example and updated
  project/documentation links.

### Changed

- Raised the minimum Java version from 17 to 21 (compiler source/target, CI workflows, and SonarCloud analysis).
- Updated `irurueta-numerical` and `irurueta-geometry` dependencies to 1.6.0, and `irurueta-statistics`,
  `irurueta-sorting`, and `irurueta-algebra` dependencies to 1.4.0.

## [1.5.0] - 2026-03-04

### Changed

- Updated `irurueta-numerical` and `irurueta-geometry` dependencies to 1.5.0.

## [1.4.0] - 2025-12-18

### Changed

- Updated `irurueta-numerical` and `irurueta-geometry` dependencies to 1.4.0.

## [1.3.2] - 2025-09-22

### Changed

- Updated `irurueta-algebra`, `irurueta-numerical`, and `irurueta-geometry` dependencies to 1.3.2.

## [1.3.1] - 2025-09-20

### Changed

- Migrated Maven Central publishing from the legacy OSSRH/Nexus staging plugin (`nexus-staging-maven-plugin`) to
  the `central-publishing-maven-plugin`; `mvnsettings.xml`'s server/profile id was renamed from `ossrh` to
  `central`.
- Bumped build/quality plugin versions (`maven-gpg-plugin`, `maven-source-plugin`, `maven-javadoc-plugin`,
  `maven-surefire`/`maven-failsafe-plugin`, `jacoco`, `spotbugs`, `maven-site-plugin`, `maven-checkstyle-plugin`,
  `maven-pmd-plugin`, `maven-jxr-plugin`) and dependency versions (`junit-jupiter` 5.13.4, `irurueta-statistics`
  1.3.4, `irurueta-sorting` 1.3.2, `irurueta-algebra`/`irurueta-numerical`/`irurueta-geometry` 1.3.1).
- Added a manual-trigger CI workflow and general test-suite improvements.

## [1.3.0] - 2025-01-03

### Changed

- Raised the minimum Java version from 1.7 to 17.
- Migrated the entire test suite from JUnit 4 to JUnit 5 (Jupiter).
- Bumped dependency versions: `irurueta-statistics` to 1.3.2, `irurueta-sorting` to 1.3.1, `irurueta-algebra` and
  `irurueta-numerical` to 1.3.0, `irurueta-geometry` to 1.3.0.
- Replaced `findbugs-maven-plugin` with `spotbugs-maven-plugin` and updated other build/quality plugin versions;
  raised the Checkstyle line-length limit to 120.
- Internal, non-functional source refactor across the `calibration`, `epipolar`, `sfm`, and `slam` packages
  (removed Hungarian-notation field prefixes, adopted `var`/diamond operators and lambdas, reformatted code) —
  verified to carry no public API or behavior changes.

## [1.2.0] - 2023-12-17

### Changed

- Updated dependencies to `irurueta-statistics`, `irurueta-sorting`, `irurueta-algebra`, `irurueta-geometry` 1.2.0
  and `irurueta-numerical` 1.2.1. As a consequence, the `RobustEstimatorMethod` enum constants used throughout the
  calibration/epipolar/sfm APIs are now named `LMEDS` and `PROMEDS` (previously `LMedS`/`PROMedS`) — a breaking
  rename for code that references these constants by name.

## [1.1.0] - 2021-12-11

Initial release.

### Added

- Camera calibration from planar patterns (circles grid, QR pattern) via `AlternatingCameraCalibrator` and
  `ErrorOptimizationCameraCalibrator`.
- Radial lens distortion estimation with LMSE, weighted, and robust (RANSAC/LMedS/MSAC/PROSAC/PROMedS) estimators.
- Image/Dual Image/Dual Absolute Quadric of the Absolute Conic estimation (linear, weighted, Kruppa's equations,
  and robust variants) for self-calibration of intrinsic camera parameters.
- Fundamental matrix estimation (8-point, 7-point, affine, planar) with RANSAC/LMedS/MSAC/PROSAC/PROMedS robust
  estimators and refiners.
- Fundamental matrix comparators (algebraic and epipolar-distance based) and homography decomposition into camera
  pose candidates.
- Essential matrix support and epipolar geometry correctors (Sampson and gold-standard, single-point and full).
- Initial pair-of-cameras estimation from the essential matrix, DIAC, or dual absolute quadric.
- Robust single 3D point triangulation from multiple views (homogeneous/inhomogeneous, weighted,
  RANSAC/LMedS/MSAC/PROSAC/PROMedS).
- Sparse 3D reconstruction pipelines for two views, paired views, and general multi-view sequences, with optional
  known-baseline scale resolution.
- SLAM-assisted sparse reconstructors combining visual structure-from-motion with inertial/positional state
  estimation, including constant-velocity-model and absolute-orientation variants.
- Standalone SLAM estimators and calibrators (position/orientation/velocity state prediction and calibration data)
  for fusing accelerometer/gyroscope samples with camera-based motion estimates.

[Unreleased]: https://github.com/albertoirurueta/irurueta-ar/compare/1.6.2...HEAD
[1.6.2]: https://github.com/albertoirurueta/irurueta-ar/compare/1.6.1...1.6.2
[1.6.1]: https://github.com/albertoirurueta/irurueta-ar/compare/1.6.0...1.6.1
[1.6.0]: https://github.com/albertoirurueta/irurueta-ar/compare/1.5.0...1.6.0
[1.5.0]: https://github.com/albertoirurueta/irurueta-ar/compare/1.4.0...1.5.0
[1.4.0]: https://github.com/albertoirurueta/irurueta-ar/compare/1.3.2...1.4.0
[1.3.2]: https://github.com/albertoirurueta/irurueta-ar/compare/1.3.1...1.3.2
[1.3.1]: https://github.com/albertoirurueta/irurueta-ar/compare/1.3.0...1.3.1
[1.3.0]: https://github.com/albertoirurueta/irurueta-ar/compare/1.2.0...1.3.0
[1.2.0]: https://github.com/albertoirurueta/irurueta-ar/compare/1.1.0...1.2.0
[1.1.0]: https://github.com/albertoirurueta/irurueta-ar/releases/tag/1.1.0
