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

import com.irurueta.geometry.ProjectiveTransformation2D;

/**
 * Result of a planar rectification, where each image is rectified with a homography.
 */
public class PlanarRectification extends Rectification {

    /**
     * Mapping of the left image.
     */
    private final HomographyRectificationMapping leftHomography;

    /**
     * Mapping of the right image.
     */
    private final HomographyRectificationMapping rightHomography;

    /**
     * Constructor.
     *
     * @param method       method used to compute the rectification.
     * @param leftMapping  mapping of the left image.
     * @param rightMapping mapping of the right image.
     * @param width        width of both rectified images, in pixels.
     * @param height       height of both rectified images, in pixels.
     */
    PlanarRectification(final RectifierMethod method, final HomographyRectificationMapping leftMapping,
                        final HomographyRectificationMapping rightMapping, final int width, final int height) {
        super(method, leftMapping, rightMapping, width, height);
        leftHomography = leftMapping;
        rightHomography = rightMapping;
    }

    /**
     * Gets the homography from the original left image to the rectified left image.
     *
     * @return a new copy of the homography.
     */
    public ProjectiveTransformation2D getLeftTransformation() {
        return leftHomography.getTransformation();
    }

    /**
     * Gets the homography from the original right image to the rectified right image.
     *
     * @return a new copy of the homography.
     */
    public ProjectiveTransformation2D getRightTransformation() {
        return rightHomography.getTransformation();
    }
}
