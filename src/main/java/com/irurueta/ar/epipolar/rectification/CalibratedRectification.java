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

import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;

/**
 * Result of the planar rectification of a pair of calibrated views.
 * <p>
 * The rectified cameras share their intrinsic parameters and rotation, and keep the centers of the original cameras.
 * The horizontal axis of both cameras is parallel to the baseline, hence depth can be obtained from disparity.
 */
public final class CalibratedRectification extends PlanarRectification {

    /**
     * Rectified left camera.
     */
    private final PinholeCamera leftCamera;

    /**
     * Rectified right camera.
     */
    private final PinholeCamera rightCamera;

    /**
     * Horizontal focal length of the rectified cameras, in pixels.
     */
    private final double focalLength;

    /**
     * Signed distance between both camera centers along the horizontal axis of the rectified cameras.
     */
    private final double baseline;

    /**
     * Constructor.
     *
     * @param leftMapping  mapping of the left image.
     * @param rightMapping mapping of the right image.
     * @param width        width of both rectified images, in pixels.
     * @param height       height of both rectified images, in pixels.
     * @param leftCamera   rectified left camera. It is copied.
     * @param rightCamera  rectified right camera. It is copied.
     * @param baseline     signed distance from the left center to the right center along the horizontal axis of the
     *                     rectified cameras.
     * @throws CameraException if the focal length cannot be obtained from the left camera.
     */
    CalibratedRectification(final HomographyRectificationMapping leftMapping,
                            final HomographyRectificationMapping rightMapping, final int width, final int height,
                            final PinholeCamera leftCamera, final PinholeCamera rightCamera,
                            final double baseline) throws CameraException {
        super(RectifierMethod.CALIBRATED, leftMapping, rightMapping, width, height);
        this.leftCamera = new PinholeCamera(leftCamera);
        this.rightCamera = new PinholeCamera(rightCamera);
        focalLength = horizontalFocalLength(leftCamera);
        this.baseline = baseline;
    }

    /**
     * Gets the rectified left camera.
     *
     * @return a new copy of the rectified left camera.
     */
    public PinholeCamera getLeftCamera() {
        return new PinholeCamera(leftCamera);
    }

    /**
     * Gets the rectified right camera.
     *
     * @return a new copy of the rectified right camera.
     */
    public PinholeCamera getRightCamera() {
        return new PinholeCamera(rightCamera);
    }

    /**
     * Gets the signed baseline, which is the distance from the left camera center to the right camera center measured
     * along the horizontal axis of the rectified cameras. It is negative when the right camera is at the left of the
     * left camera.
     *
     * @return the signed baseline, in the units of the camera centers.
     */
    public double getBaseline() {
        return baseline;
    }

    /**
     * Converts a disparity into the depth of the corresponding point in the rectified cameras.
     * <p>
     * Depth is computed as f * B / disparity, where f is the horizontal focal length of the rectified cameras and B is
     * the signed baseline. A disparity of 0 corresponds to a point at infinity, hence
     * {@link Double#POSITIVE_INFINITY} is returned. A negative depth means that the disparity does not correspond to
     * any point in front of the cameras.
     *
     * @param disparity horizontal coordinate in the rectified left image minus horizontal coordinate in the rectified
     *                  right image, in pixels.
     * @return the depth, in the units of the camera centers.
     */
    public double disparityToDepth(final double disparity) {
        if (disparity == 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        return focalLength * baseline / disparity;
    }

    /**
     * Obtains the horizontal focal length of a camera by decomposing a copy of it.
     *
     * @param camera camera, which is not modified.
     * @return the horizontal focal length, in pixels.
     * @throws CameraException if the camera cannot be decomposed.
     */
    private static double horizontalFocalLength(final PinholeCamera camera) throws CameraException {
        final var copy = new PinholeCamera(camera);
        copy.decompose(true, false);
        try {
            return copy.getIntrinsicParameters().getHorizontalFocalLength();
        } catch (final NotAvailableException e) {
            throw new CameraException(e);
        }
    }
}
