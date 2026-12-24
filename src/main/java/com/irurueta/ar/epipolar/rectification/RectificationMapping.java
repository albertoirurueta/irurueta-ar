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

import com.irurueta.geometry.Point2D;

/**
 * Mapping between the pixels of one original image and the pixels of its rectified image, in both directions.
 * <p>
 * Both methods write into an existing point, so that a caller going through many pixels does not need to allocate one
 * instance for each of them.
 * <p>
 * Mappings know nothing about image bounds: a point outside the image is still mapped when it has a counterpart, so
 * callers that need the result to lie within an image must check the bounds themselves. A point has no counterpart
 * when the mapping sends it to infinity or is not defined for it.
 */
public interface RectificationMapping {

    /**
     * Maps a point of the original image to the rectified image.
     *
     * @param original point of the original image. It may lie outside the image.
     * @param result   instance where the point of the rectified image is stored. It may be the same instance as
     *                 {@code original}.
     * @return true if the point has a counterpart, false otherwise, in which case {@code result} is left unchanged.
     */
    boolean toRectified(Point2D original, Point2D result);

    /**
     * Maps a point of the rectified image back to the original image.
     *
     * @param rectified point of the rectified image. It may lie outside the image.
     * @param result    instance where the point of the original image is stored. It may be the same instance as
     *                  {@code rectified}.
     * @return true if the point has a counterpart, false otherwise, in which case {@code result} is left unchanged.
     */
    boolean toOriginal(Point2D rectified, Point2D result);
}
