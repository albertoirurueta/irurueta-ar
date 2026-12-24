/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.ar.epipolar.rectification;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.NotReadyException;

/**
 * Planar rectification of a pair of calibrated views.
 * <p>
 * Both cameras are replaced by rectified cameras which keep their centers and share their intrinsic parameters and
 * rotation. The horizontal axis of the rectified cameras is parallel to the baseline, pointing as close as possible to
 * the horizontal axis of the original left camera. Their optical axis is the component orthogonal to the baseline of the
 * mean of the original optical axes. Their intrinsic parameters are the mean of the original ones, with zero skewness and
 * a principal point shifted so that both rectified images start at the origin.
 * <p>
 * The epipolar geometry must be provided with {@link #setCameras(PinholeCamera, PinholeCamera)}. With any other kind of
 * input this rectifier is never ready.
 */
public class CalibratedRectifier extends Rectifier {

    /**
     * Number of coordinates of a 3D direction and of homogeneous coordinates of a 2D point.
     */
    private static final int SIZE = 3;

    /**
     * Factor to obtain the mean of two values, or half of a length.
     */
    private static final double HALF = 0.5;

    /**
     * The mean optical axis is considered to be parallel to the baseline when the norm of its cross product with the unit
     * baseline direction is not larger than this value.
     */
    private static final double PARALLEL_THRESHOLD = 1e-10;

    /**
     * Constructor.
     */
    public CalibratedRectifier() {
        super();
    }

    /**
     * Indicates whether enough data has been provided to compute a rectification, which requires a pair of cameras and
     * the sizes of both images.
     *
     * @return true if ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && getLeftCamera() != null;
    }

    /**
     * Gets the method of this rectifier.
     *
     * @return {@link RectifierMethod#CALIBRATED}.
     */
    @Override
    public RectifierMethod getMethod() {
        return RectifierMethod.CALIBRATED;
    }

    /**
     * Computes the rectification of the pair of images.
     *
     * @return the rectification, containing the rectified cameras.
     * @throws NotReadyException            if cameras or image sizes have not been provided.
     * @throws EpipoleInsideImageException  if any epipole is inside its image.
     * @throws RectificationException       if no planar rectification exists because part of an image would be sent to
     *                                      infinity or behind the rectified cameras, the mean optical axis is parallel
     *                                      to the baseline, or the computation fails for numerical reasons.
     */
    @Override
    public CalibratedRectification rectify() throws NotReadyException, RectificationException {
        final var pencil = createPencil();
        PlanarFrame.requireEpipolesOutside(pencil);

        try {
            // getters return copies, hence the cameras can be modified
            final var left = decompose(getLeftCamera());
            final var right = decompose(getRightCamera());
            final var leftCenter = cameraCenter(left);
            final var rightCenter = cameraCenter(right);

            final var baselineVector = difference(rightCenter, leftCenter);
            final var leftRotation = left.getCameraRotation().asInhomogeneousMatrix();
            final var rightRotation = right.getCameraRotation().asInhomogeneousMatrix();
            final var rotation = rectifiedRotation(baselineVector, leftRotation, rightRotation);
            final var baseline = Utils.dotProduct(rotation.getSubmatrixAsArray(0, 0, 0, SIZE - 1),
                    baselineVector);

            final var intrinsic = meanIntrinsicParameters(left.getIntrinsicParameters(),
                    right.getIntrinsicParameters());
            final var rectifiedMatrix = intrinsic.getInternalMatrix().multiplyAndReturnNew(rotation);
            final var leftHomography = homography(rectifiedMatrix, left, getLeftWidth(), getLeftHeight());
            final var rightHomography = homography(rectifiedMatrix, right, getRightWidth(), getRightHeight());

            final var frame = new PlanarFrame(leftHomography, rightHomography, pencil);

            // the offsets of the frame are applied to the principal point, so that cameras remain consistent
            intrinsic.setHorizontalPrincipalPoint(intrinsic.getHorizontalPrincipalPoint() + frame.getOffsetX());
            intrinsic.setVerticalPrincipalPoint(intrinsic.getVerticalPrincipalPoint() + frame.getOffsetY());
            final var cameraRotation = new MatrixRotation3D(rotation);

            return new CalibratedRectification(frame.createLeftMapping(), frame.createRightMapping(),
                    frame.getWidth(), frame.getHeight(), new PinholeCamera(intrinsic, cameraRotation, leftCenter),
                    new PinholeCamera(intrinsic, cameraRotation, rightCenter), baseline);
        } catch (final AlgebraException | CameraException | NotAvailableException | InvalidRotationMatrixException
                       | InvalidPairOfCamerasException e) {
            throw new RectificationException(e);
        }
    }

    /**
     * Fixes the sign of a camera and obtains its intrinsic parameters and rotation.
     *
     * @param camera camera, which is modified.
     * @return the provided camera.
     * @throws CameraException if the camera cannot be decomposed.
     */
    private static PinholeCamera decompose(final PinholeCamera camera) throws CameraException {
        camera.fixCameraSign();
        camera.decompose(true, false);
        return camera;
    }

    /**
     * Computes the vector from one point to another.
     *
     * @param end   end point.
     * @param start start point.
     * @return the inhomogeneous coordinates of end minus start.
     */
    private static double[] difference(final Point3D end, final Point3D start) {
        return new double[]{
                end.getInhomX() - start.getInhomX(),
                end.getInhomY() - start.getInhomY(),
                end.getInhomZ() - start.getInhomZ()
        };
    }

    /**
     * Computes the rotation shared by both rectified cameras.
     *
     * @param baselineVector vector from the left center to the right center.
     * @param leftRotation   rotation matrix of the left camera.
     * @param rightRotation  rotation matrix of the right camera.
     * @return a rotation matrix whose rows are the axes of the rectified cameras.
     * @throws AlgebraException       never thrown.
     * @throws RectificationException if the mean optical axis is parallel to the baseline.
     */
    private static Matrix rectifiedRotation(final double[] baselineVector, final Matrix leftRotation,
                                            final Matrix rightRotation)
            throws AlgebraException, RectificationException {
        final var x = normalize(baselineVector);
        final var meanAxis = new double[SIZE];
        var alignment = 0.0;
        for (var i = 0; i < SIZE; i++) {
            alignment += x[i] * leftRotation.getElementAt(0, i);
            meanAxis[i] = HALF * (leftRotation.getElementAt(2, i) + rightRotation.getElementAt(2, i));
        }
        if (alignment < 0.0) {
            for (var i = 0; i < SIZE; i++) {
                x[i] = -x[i];
            }
        }

        final var cross = Utils.crossProduct(meanAxis, x);
        if (Utils.normF(cross) <= PARALLEL_THRESHOLD) {
            throw new RectificationException("The mean optical axis is parallel to the baseline");
        }
        final var y = normalize(cross);
        final var z = Utils.crossProduct(x, y);

        final var result = new Matrix(SIZE, SIZE);
        for (var i = 0; i < SIZE; i++) {
            result.setElementAt(0, i, x[i]);
            result.setElementAt(1, i, y[i]);
            result.setElementAt(2, i, z[i]);
        }
        return result;
    }

    /**
     * Scales a vector to unit norm.
     *
     * @param vector a non-null vector, which is not modified.
     * @return the unit vector.
     */
    private static double[] normalize(final double[] vector) {
        final var norm = Utils.normF(vector);
        final var result = new double[SIZE];
        for (var i = 0; i < SIZE; i++) {
            result[i] = vector[i] / norm;
        }
        return result;
    }

    /**
     * Computes the mean of two sets of intrinsic parameters, with zero skewness.
     *
     * @param left  intrinsic parameters of the left camera.
     * @param right intrinsic parameters of the right camera.
     * @return new intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters meanIntrinsicParameters(
            final PinholeCameraIntrinsicParameters left, final PinholeCameraIntrinsicParameters right) {
        return new PinholeCameraIntrinsicParameters(
                HALF * (left.getHorizontalFocalLength() + right.getHorizontalFocalLength()),
                HALF * (left.getVerticalFocalLength() + right.getVerticalFocalLength()),
                HALF * (left.getHorizontalPrincipalPoint() + right.getHorizontalPrincipalPoint()),
                HALF * (left.getVerticalPrincipalPoint() + right.getVerticalPrincipalPoint()),
                0.0);
    }

    /**
     * Computes the homography K R M^-1 of an image, where M is the left 3x3 block of its camera matrix.
     *
     * @param rectifiedMatrix product K R of the rectified cameras.
     * @param camera          original camera, with its sign fixed.
     * @param width           width of the image, in pixels.
     * @param height          height of the image, in pixels.
     * @return the homography from original pixels to rectified pixels.
     * @throws AlgebraException       if M cannot be inverted.
     * @throws RectificationException if the center of the image would be behind the rectified camera.
     */
    private static Matrix homography(final Matrix rectifiedMatrix, final PinholeCamera camera, final int width,
                                     final int height) throws AlgebraException, RectificationException {
        final var m = camera.getInternalMatrix().getSubmatrix(0, 0, SIZE - 1, SIZE - 1);
        final var result = rectifiedMatrix.multiplyAndReturnNew(Utils.inverse(m));

        // PlanarFrame checks that w has the same sign on the whole image, hence checking the center is enough
        final var w = result.getElementAt(2, 0) * HALF * width + result.getElementAt(2, 1) * HALF * height
                + result.getElementAt(2, 2);
        if (w <= 0.0) {
            throw new RectificationException("An image would be behind its rectified camera");
        }
        return result;
    }
}
