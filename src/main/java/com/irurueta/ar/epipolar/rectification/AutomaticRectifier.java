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

import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.geometry.estimators.NotReadyException;

/**
 * Rectification of a pair of images which chooses the method automatically.
 * <p>
 * A planar rectification is computed when it is possible: with {@link CalibratedRectifier} if the epipolar geometry was
 * provided as a pair of cameras, and with {@link HartleyRectifier} otherwise. When the planar method fails with a
 * {@link RectificationException}, for instance because an epipole is inside its image, {@link PolarRectifier} is used.
 * <p>
 * The method actually used is reported by {@link Rectification#getMethod()} of the result, which is also a
 * {@link PlanarRectification} or a {@link CalibratedRectification} when a planar method was used.
 */
public class AutomaticRectifier extends Rectifier {

    /**
     * Constructor.
     */
    public AutomaticRectifier() {
        super();
    }

    /**
     * Gets the method of this rectifier.
     *
     * @return {@link RectifierMethod#AUTOMATIC}.
     */
    @Override
    public RectifierMethod getMethod() {
        return RectifierMethod.AUTOMATIC;
    }

    /**
     * Computes the rectification of the pair of images.
     *
     * @return the rectification.
     * @throws com.irurueta.geometry.estimators.NotReadyException if not enough data has been provided.
     * @throws EpipolarException                                  if no rectification can be computed.
     */
    @Override
    public Rectification rectify() throws NotReadyException, EpipolarException {
        if (!isReady()) {
            throw new NotReadyException();
        }

        final var planar = getLeftCamera() != null ? new CalibratedRectifier() : new HartleyRectifier();
        copyInputs(planar);
        try {
            return planar.rectify();
        } catch (final RectificationException e) {
            final var polar = new PolarRectifier();
            copyInputs(polar);
            return polar.rectify();
        }
    }

    /**
     * Copies the data of this instance into another rectifier.
     *
     * @param target rectifier receiving the data.
     * @throws EpipolarException never thrown, because the data was already validated.
     */
    private void copyInputs(final Rectifier target) throws EpipolarException {
        final var leftCamera = getLeftCamera();
        if (leftCamera != null) {
            target.setCameras(leftCamera, getRightCamera());
        } else {
            // the other kinds of epipolar geometry are fully described by their fundamental matrix
            target.setFundamentalMatrix(getFundamentalMatrix());
        }
        target.setLeftImageSize(getLeftWidth(), getLeftHeight());
        target.setRightImageSize(getRightWidth(), getRightHeight());
        target.setMatchedPoints(getLeftPoints(), getRightPoints());
    }
}
