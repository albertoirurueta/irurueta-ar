/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.slam;

import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;

/**
 * Accumulates orientation samples as an average of normalized quaternions.
 * Shared by {@link AbsoluteOrientationBaseSlamEstimator} and
 * {@link AbsoluteOrientationBaseSlamCalibrator}, which extend unrelated
 * classes and cannot share this code through inheritance.
 */
final class OrientationAccumulation {

    /**
     * Constructor.
     */
    private OrientationAccumulation() {
    }

    /**
     * Accumulates an orientation sample.
     *
     * @param accumulated        quaternion containing the orientation accumulated
     *                           so far, which is updated with the result.
     * @param accumulatedSamples number of samples accumulated so far.
     * @param accumulationEnabled true to average the new sample with the
     *                            accumulated ones, false to replace them.
     * @param orientation        new orientation sample.
     */
    static void accumulate(
            final Quaternion accumulated, final int accumulatedSamples, final boolean accumulationEnabled,
            final Rotation3D orientation) {
        if (accumulationEnabled && accumulatedSamples > 0) {
            // accumulation enabled
            final var nextSamples = accumulatedSamples + 1;

            var accumA = accumulated.getA();
            var accumB = accumulated.getB();
            var accumC = accumulated.getC();
            var accumD = accumulated.getD();

            final var tempQ = new Quaternion();
            tempQ.fromRotation(orientation);
            tempQ.normalize();
            final var a = tempQ.getA();
            final var b = tempQ.getB();
            final var c = tempQ.getC();
            final var d = tempQ.getD();

            accumA = (accumA * accumulatedSamples + a) / nextSamples;
            accumB = (accumB * accumulatedSamples + b) / nextSamples;
            accumC = (accumC * accumulatedSamples + c) / nextSamples;
            accumD = (accumD * accumulatedSamples + d) / nextSamples;

            accumulated.setA(accumA);
            accumulated.setB(accumB);
            accumulated.setC(accumC);
            accumulated.setD(accumD);
        } else {
            // accumulation disabled
            accumulated.fromRotation(orientation);
        }
    }
}
