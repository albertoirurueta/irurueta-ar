/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.calibration.RadialDistortion;
import com.irurueta.ar.calibration.RadialDistortionException;
import com.irurueta.geometry.Point2D;

/**
 * Fills the equations of the linear system used to estimate a radial distortion from pairs of distorted and
 * undistorted points, and solves it.
 * It is shared by the LMSE and weighted radial distortion estimators, which only differ in whether each pair of
 * points is weighted.
 */
final class RadialDistortionEquations {

    /**
     * Estimator whose settings are used.
     */
    private final RadialDistortionEstimator estimator;

    /**
     * System of equations to be filled.
     */
    private final Matrix aMatrix;

    /**
     * Independent terms to be filled.
     */
    private final double[] b;

    /**
     * Horizontal coordinate of the radial distortion center.
     */
    private final double centerX;

    /**
     * Vertical coordinate of the radial distortion center.
     */
    private final double centerY;

    /**
     * Constructor.
     *
     * @param estimator estimator whose settings are used.
     * @param aMatrix   system of equations to be filled.
     * @param b         independent terms to be filled.
     */
    RadialDistortionEquations(final RadialDistortionEstimator estimator, final Matrix aMatrix, final double[] b) {
        this.estimator = estimator;
        this.aMatrix = aMatrix;
        this.b = b;

        // radial distortion center
        var x = 0.0;
        var y = 0.0;
        if (estimator.distortionCenter != null) {
            x = estimator.distortionCenter.getInhomX();
            y = estimator.distortionCenter.getInhomY();
        }
        centerX = x;
        centerY = y;
    }

    /**
     * Fills the two equations (one for each coordinate) of a pair of points.
     *
     * @param distorted   distorted point.
     * @param undistorted undistorted point.
     * @param counter     index of the pair of points.
     */
    void fill(final Point2D distorted, final Point2D undistorted, final int counter) {
        fillRows(distorted, undistorted, counter, false, 1.0);
    }

    /**
     * Fills the two weighted equations (one for each coordinate) of a pair of points.
     *
     * @param distorted   distorted point.
     * @param undistorted undistorted point.
     * @param counter     index of the pair of points.
     * @param weight      weight of the pair of points.
     */
    void fillWeighted(final Point2D distorted, final Point2D undistorted, final int counter, final double weight) {
        fillRows(distorted, undistorted, counter, true, weight);
    }

    /**
     * Solves the system of equations.
     *
     * @return estimated radial distortion.
     * @throws AlgebraException          if the system cannot be solved.
     * @throws RadialDistortionException if estimated parameters are not valid.
     */
    RadialDistortion solve() throws AlgebraException, RadialDistortionException {
        final var params = Utils.solve(aMatrix, b);

        return new RadialDistortion(params, estimator.distortionCenter, estimator.horizontalFocalLength,
                estimator.verticalFocalLength, estimator.skew);
    }

    private void fillRows(final Point2D distorted, final Point2D undistorted, final int counter,
                          final boolean weighted, final double weight) {
        final var kInv = estimator.kInv;
        final var numKParams = estimator.numKParams;

        undistorted.normalize();

        // undistorted denormalized homogeneous coordinates
        final var uDenormHomX = undistorted.getHomX();
        final var uDenormHomY = undistorted.getHomY();
        final var uDenormHomW = undistorted.getHomW();

        // undistorted denormalized inhomogeneous coordinates
        final var uDenormInhomX = uDenormHomX / uDenormHomW;
        final var uDenormInhomY = uDenormHomY / uDenormHomW;

        // multiply intrinsic parameters by undistorted point
        // undistorted normalized homogeneous coordinates
        final var uNormHomX = kInv.getElementAt(0, 0) * uDenormHomX
                + kInv.getElementAt(0, 1) * uDenormHomY
                + kInv.getElementAt(0, 2) * uDenormHomW;
        final var uNormHomY = kInv.getElementAt(1, 0) * uDenormHomX
                + kInv.getElementAt(1, 1) * uDenormHomY
                + kInv.getElementAt(1, 2) * uDenormHomW;
        final var uNormHomW = kInv.getElementAt(2, 0) * uDenormHomX
                + kInv.getElementAt(2, 1) * uDenormHomY
                + kInv.getElementAt(2, 2) * uDenormHomW;

        // undistorted normalized inhomogeneous coordinates
        final var uNormInhomX = uNormHomX / uNormHomW;
        final var uNormInhomY = uNormHomY / uNormHomW;

        // radial distance of undistorted normalized (calibration independent) coordinates
        final var r2 = uNormInhomX * uNormInhomX + uNormInhomY * uNormInhomY;

        // distorted inhomogeneous coordinates
        final var dInhomX = distorted.getInhomX();
        final var dInhomY = distorted.getInhomY();

        final var rowX = 2 * counter;
        final var rowY = rowX + 1;

        var a = 1.0;
        var rowNormX = 0.0;
        var rowNormY = 0.0;
        for (var i = 0; i < numKParams; i++) {
            a *= r2;

            // x and y coordinates generate linear dependent equations, for that reason we need more than one point

            // x coordinates
            var value = (uDenormInhomX - centerX) * a;
            if (weighted) {
                value *= weight;
            }
            aMatrix.setElementAt(rowX, i, value);

            rowNormX += Math.pow(value, 2.0);

            // y coordinates
            value = (uDenormInhomY - centerY) * a;
            if (weighted) {
                value *= weight;
            }
            aMatrix.setElementAt(rowY, i, value);

            rowNormY += Math.pow(value, 2.0);
        }

        // x coordinates
        var value = dInhomX - uDenormInhomX;
        if (weighted) {
            value *= weight;
        }
        b[rowX] = value;

        rowNormX += Math.pow(value, 2.0);

        // y coordinates
        value = dInhomY - uDenormInhomY;
        if (weighted) {
            value *= weight;
        }
        b[rowY] = value;

        rowNormY += Math.pow(value, 2.0);

        // normalize rows to increase accuracy
        for (var i = 0; i < numKParams; i++) {
            aMatrix.setElementAt(rowX, i, aMatrix.getElementAt(rowX, i) / rowNormX);
            aMatrix.setElementAt(rowY, i, aMatrix.getElementAt(rowY, i) / rowNormY);
        }

        b[rowX] /= rowNormX;
        b[rowY] /= rowNormY;
    }
}
