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

/**
 * Result of the rectification of a pair of images.
 * <p>
 * Once rectified, corresponding points of both images lie on the same row. Both rectified images have the same size.
 * No image is read or resampled; the mappings convert points between original and rectified coordinates.
 */
public class Rectification {

    /**
     * Method used to compute this rectification.
     */
    private final RectifierMethod method;

    /**
     * Mapping of the left image.
     */
    private final RectificationMapping leftMapping;

    /**
     * Mapping of the right image.
     */
    private final RectificationMapping rightMapping;

    /**
     * Width of both rectified images, in pixels.
     */
    private final int width;

    /**
     * Height of both rectified images, in pixels.
     */
    private final int height;

    /**
     * Constructor.
     *
     * @param method       method used to compute the rectification.
     * @param leftMapping  mapping of the left image.
     * @param rightMapping mapping of the right image.
     * @param width        width of both rectified images, in pixels.
     * @param height       height of both rectified images, in pixels.
     */
    Rectification(final RectifierMethod method, final RectificationMapping leftMapping,
                  final RectificationMapping rightMapping, final int width, final int height) {
        this.method = method;
        this.leftMapping = leftMapping;
        this.rightMapping = rightMapping;
        this.width = width;
        this.height = height;
    }

    /**
     * Gets the method used to compute this rectification.
     *
     * @return the method used to compute this rectification.
     */
    public RectifierMethod getMethod() {
        return method;
    }

    /**
     * Gets the mapping of the left image.
     *
     * @return the mapping of the left image.
     */
    public RectificationMapping getLeftMapping() {
        return leftMapping;
    }

    /**
     * Gets the mapping of the right image.
     *
     * @return the mapping of the right image.
     */
    public RectificationMapping getRightMapping() {
        return rightMapping;
    }

    /**
     * Gets the width of both rectified images.
     *
     * @return the width, in pixels.
     */
    public int getWidth() {
        return width;
    }

    /**
     * Gets the height of both rectified images.
     *
     * @return the height, in pixels.
     */
    public int getHeight() {
        return height;
    }
}
