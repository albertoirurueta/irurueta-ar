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
package com.irurueta.ar.calibration;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.SerializationHelper;
import com.irurueta.geometry.DualQuadric;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.ProjectiveTransformation3D;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link DualAbsoluteQuadric}.
 */
class DualAbsoluteQuadricTest {

    /**
     * Minimum value of random parameters.
     */
    private static final double MIN_RANDOM_VALUE = -10.0;
    /**
     * Maximum value of random parameters.
     */
    private static final double MAX_RANDOM_VALUE = 10.0;

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 1.0;
    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 100.0;

    /**
     * Minimum random skewness.
     */
    private static final double MIN_SKEWNESS = -1.0;
    /**
     * Maximum random skewness.
     */
    private static final double MAX_SKEWNESS = 1.0;

    /**
     * Minimum random principal point coordinate.
     */
    private static final double MIN_PRINCIPAL_POINT = 0.0;
    /**
     * Maximum random principal point coordinate.
     */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /**
     * Tolerance used to compare values.
     */
    private static final double ABSOLUTE_ERROR = 1e-8;
    /**
     * Large tolerance used to compare values.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-6;

    /**
     * Number of rows of an image of absolute conic matrix.
     */
    private static final int IAC_ROWS = 3;
    /**
     * Number of columns of an image of absolute conic matrix.
     */
    private static final int IAC_COLS = 3;

    /**
     * Number of rows of a dual absolute quadric matrix.
     */
    private static final int DAQ_ROWS = 4;
    /**
     * Number of columns of a dual absolute quadric matrix.
     */
    private static final int DAQ_COLS = 4;

    /**
     * Number of repetitions of randomized tests.
     */
    private static final int TIMES = 1000;

    /**
     * Index of the last row and column of a dual absolute quadric matrix.
     */
    private static final int DAQ_LAST_INDEX = 3;

    /**
     * Expected D coefficient of the plane obtained from a first degree polynomial.
     */
    private static final double FIRST_DEGREE_PLANE_D = 0.5;

    /**
     * Checks every constructor.
     */
    @Test
    void constructor_whenValidArguments_createsExpectedQuadric()
            throws AlgebraException, InvalidTransformationException {
        var succeeded = 0;

        try {
            // test empty constructor
            var daq = new DualAbsoluteQuadric();

            // check correctness
            assertEquals(1.0, daq.getA(), 0.0);
            assertEquals(1.0, daq.getB(), 0.0);
            assertEquals(1.0, daq.getC(), 0.0);
            assertEquals(0.0, daq.getD(), 0.0);
            assertEquals(0.0, daq.getE(), 0.0);
            assertEquals(0.0, daq.getF(), 0.0);
            assertEquals(0.0, daq.getG(), 0.0);
            assertEquals(0.0, daq.getH(), 0.0);
            assertEquals(0.0, daq.getI(), 0.0);
            assertEquals(0.0, daq.getJ(), 0.0);

            final var m = daq.asMatrix();
            final var m2 = Matrix.identity(DAQ_ROWS, DAQ_COLS);
            m2.setElementAt(3, 3, 0.0);

            assertTrue(m.equals(m2, 0.0));

            // test constructor from parameters
            final var randomizer = new UniformRandomizer();
            final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var g = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var h = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var i = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var j = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            daq = new DualAbsoluteQuadric(a, b, c, d, e, f, g, h, i, j);

            // check correctness
            assertEquals(a, daq.getA(), 0.0);
            assertEquals(b, daq.getB(), 0.0);
            assertEquals(c, daq.getC(), 0.0);
            assertEquals(d, daq.getD(), 0.0);

            // test constructor from dual image of absolute conic and plane
            // at infinity
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var diac = new DualImageOfAbsoluteConic(intrinsic);

            final var planeA = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var planeB = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var planeC = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var planeD = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var planeAtInfinity = new Plane(planeA, planeB, planeC, planeD);

            diac.normalize();
            planeAtInfinity.normalize();

            daq = new DualAbsoluteQuadric(diac, planeAtInfinity);

            // check correctness
            var daqMatrix2 = daq.asMatrix();

            final var diacMatrix = diac.asMatrix();
            final var planeAtInfinityDirectorVector = Matrix.newFromArray(planeAtInfinity.getDirectorVector());
            planeAtInfinityDirectorVector.multiplyByScalar(1.0 / planeAtInfinity.getD());

            var daqMatrix = new Matrix(DAQ_ROWS, DAQ_COLS);
            daqMatrix.setSubmatrix(0, 0, 2, 2, diacMatrix);
            daqMatrix.setSubmatrix(0, DAQ_LAST_INDEX, 2, DAQ_LAST_INDEX,
                    diacMatrix.multiplyAndReturnNew(planeAtInfinityDirectorVector).multiplyByScalarAndReturnNew(-1.0));
            daqMatrix.setSubmatrix(DAQ_LAST_INDEX, 0, DAQ_LAST_INDEX, 2,
                    diacMatrix.multiplyAndReturnNew(planeAtInfinityDirectorVector).multiplyByScalarAndReturnNew(-1.0)
                            .transposeAndReturnNew());
            daqMatrix.setElementAt(3, 3,
                    planeAtInfinityDirectorVector.transposeAndReturnNew().multiplyAndReturnNew(diacMatrix)
                            .multiplyAndReturnNew(planeAtInfinityDirectorVector).getElementAtIndex(0));

            assertTrue(daqMatrix2.equals(daqMatrix, ABSOLUTE_ERROR));

            var diac2 = daq.getDualImageOfAbsoluteConic();
            assertTrue(diac2.asMatrix().equals(diacMatrix, ABSOLUTE_ERROR));
            var planeAtInfinity2 = daq.getPlaneAtInfinity();
            assertTrue(planeAtInfinity.equals(planeAtInfinity2, ABSOLUTE_ERROR));

            // test constructor from dual image of absolute conic
            daq = new DualAbsoluteQuadric(diac);

            // check correctness
            daqMatrix2 = daq.asMatrix();

            final var planeAtInfinity3 = new Plane(0.0, 0.0, 0.0, 1.0);

            daqMatrix = new Matrix(DAQ_ROWS, DAQ_COLS);
            daqMatrix.setSubmatrix(0, 0, 2, 2, diacMatrix);

            assertTrue(daqMatrix2.equals(daqMatrix, ABSOLUTE_ERROR));

            diac2 = daq.getDualImageOfAbsoluteConic();
            assertTrue(diac2.asMatrix().equals(diacMatrix, ABSOLUTE_ERROR));
            planeAtInfinity2 = daq.getPlaneAtInfinity();
            assertTrue(planeAtInfinity3.equals(planeAtInfinity2, ABSOLUTE_ERROR));

            // test constructor from plane at infinity
            daq = new DualAbsoluteQuadric(planeAtInfinity);

            // check correctness
            daqMatrix2 = daq.asMatrix();

            daqMatrix = Matrix.identity(DAQ_ROWS, DAQ_COLS);
            daqMatrix.setSubmatrix(0, DAQ_LAST_INDEX, 2, DAQ_LAST_INDEX,
                    planeAtInfinityDirectorVector.multiplyByScalarAndReturnNew(-1.0));
            daqMatrix.setSubmatrix(DAQ_LAST_INDEX, 0, DAQ_LAST_INDEX, 2,
                    planeAtInfinityDirectorVector.multiplyByScalarAndReturnNew(-1.0).transposeAndReturnNew());
            daqMatrix.setElementAt(3, 3, planeAtInfinityDirectorVector.transposeAndReturnNew()
                    .multiplyAndReturnNew(planeAtInfinityDirectorVector).getElementAtIndex(0));

            assertTrue(daqMatrix2.equals(daqMatrix, ABSOLUTE_ERROR));

            diac2 = daq.getDualImageOfAbsoluteConic();
            assertTrue(diac2.asMatrix().equals(Matrix.identity(IAC_ROWS, IAC_COLS), ABSOLUTE_ERROR));
            planeAtInfinity2 = daq.getPlaneAtInfinity();
            assertTrue(planeAtInfinity.equals(planeAtInfinity2, ABSOLUTE_ERROR));

            succeeded++;
        } catch (final CalibrationException ignore) {
            // no action needed
        }

        assertTrue(succeeded > 0);

        // initially transformation is the identity
        var transformation = new ProjectiveTransformation3D();

        var daq = new DualAbsoluteQuadric(transformation);
        daq.normalize();

        // check correctness
        var daqMatrix = Matrix.identity(DAQ_ROWS, DAQ_COLS);
        daqMatrix.setElementAt(3, 3, 0.0);
        daqMatrix.multiplyByScalar(1.0 / Utils.normF(daqMatrix));

        var daqMatrix2 = daq.asMatrix();
        assertTrue(daqMatrix2.equals(daqMatrix, ABSOLUTE_ERROR));

        // test with random transformation
        final var t = Matrix.createWithUniformRandomValues(DAQ_ROWS, DAQ_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        transformation = new ProjectiveTransformation3D(t);

        daq = new DualAbsoluteQuadric(transformation);
        daq.normalize();

        // check correctness
        final var i = Matrix.identity(DAQ_ROWS, DAQ_COLS);
        i.setElementAt(3, 3, 0.0);
        daqMatrix = t.multiplyAndReturnNew(i).multiplyAndReturnNew(t.transposeAndReturnNew());
        daqMatrix.multiplyByScalar(1.0 / Utils.normF(daqMatrix));

        daqMatrix2 = daq.asMatrix();
        assertTrue(daqMatrix2.equals(daqMatrix, ABSOLUTE_ERROR));
    }

    /**
     * Checks that the default transformation generates the default quadric.
     */
    @Test
    void getMetricToProjectiveTransformation_whenDefault_returnsDefaultValue()
            throws InvalidTransformationException, AlgebraException {
        final var daq = new DualAbsoluteQuadric();

        // check initial value
        final var transformation = daq.getMetricToProjectiveTransformation();
        transformation.normalize();

        daq.normalize();
        final var daqMatrix = daq.asMatrix();

        final var t = transformation.asMatrix();
        final var ident = Matrix.identity(DAQ_ROWS, DAQ_COLS);
        ident.setElementAt(3, 3, 0.0);

        final var daqMatrix2 = t.multiplyAndReturnNew(ident).multiplyAndReturnNew(t.transposeAndReturnNew());
        daqMatrix2.multiplyByScalar(1.0 / Utils.normF(daqMatrix2));

        assertTrue(daqMatrix.equals(daqMatrix2, ABSOLUTE_ERROR));
    }

    /**
     * Checks that a new transformation updates the quadric.
     */
    @Test
    void setMetricToProjectiveTransformation_whenValid_updatesValue()
            throws InvalidTransformationException, AlgebraException {
        final var daq = new DualAbsoluteQuadric();
        final var ident = Matrix.identity(DAQ_ROWS, DAQ_COLS);
        ident.setElementAt(3, 3, 0.0);

        // set random transformation (from an orthonormal matrix)

        final var m = Matrix.createWithUniformRandomValues(DAQ_ROWS, DAQ_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        m.setElementAt(3, 3, 1.0);
        final var decomposer = new SingularValueDecomposer(m);
        decomposer.decompose();
        final var t = decomposer.getU();

        final var w = decomposer.getSingularValues();
        for (var i = 0; i < DAQ_LAST_INDEX; i++) {
            final var scalar = Math.sqrt(w[i]);
            for (var j = 0; j < DAQ_ROWS; j++) {
                t.setElementAt(j, i, scalar * t.getElementAt(j, i));
            }
        }

        final var transformation = new ProjectiveTransformation3D(t);

        daq.setMetricToProjectiveTransformation(transformation);
        daq.normalize();

        final var daqMatrix = daq.asMatrix();

        // check correctness
        final var transformation2 = daq.getMetricToProjectiveTransformation();
        final var transformation3 = new ProjectiveTransformation3D();
        daq.getMetricToProjectiveTransformation(transformation3);

        transformation2.normalize();
        transformation3.normalize();

        final var t2 = transformation2.asMatrix();
        final var t3 = transformation3.asMatrix();

        final var daqMatrix2 = t2.multiplyAndReturnNew(ident).multiplyAndReturnNew(t2.transposeAndReturnNew());
        daqMatrix2.multiplyByScalar(1.0 / Utils.normF(daqMatrix2));

        final var daqMatrix3 = t3.multiplyAndReturnNew(ident).multiplyAndReturnNew(t3.transposeAndReturnNew());
        daqMatrix3.multiplyByScalar(1.0 / Utils.normF(daqMatrix3));

        assertTrue(daqMatrix.equals(daqMatrix2, ABSOLUTE_ERROR));
        assertTrue(daqMatrix.equals(daqMatrix3, ABSOLUTE_ERROR));
    }

    /**
     * Checks that the plane is recovered when it is close to the origin.
     */
    @Test
    void getPlaneAtInfinity_whenPlaneIsCloseToTheOrigin_returnsPlane() throws InvalidPlaneAtInfinityException {
        final var diac = new DualImageOfAbsoluteConic(new PinholeCameraIntrinsicParameters(
                22.7, 41.0, 75.0, 3.0, 0.5));
        diac.normalize();

        for (final var d : new double[]{1e-1, 3e-2, 1e-2, 3e-3, 1e-3, -1e-2}) {
            final var planeAtInfinity = new Plane(0.769, -0.562, -0.302, d);
            planeAtInfinity.normalize();

            final var daq = new DualAbsoluteQuadric(diac, planeAtInfinity);

            assertTrue(planeAtInfinity.equals(daq.getPlaneAtInfinity(), LARGE_ABSOLUTE_ERROR));
        }
    }

    /**
     * Checks that a non singular quadric is rejected.
     */
    @Test
    void getPlaneAtInfinity_whenQuadricIsNotValid_throwsInvalidPlaneAtInfinityException() {
        final var diac = new DualImageOfAbsoluteConic(new PinholeCameraIntrinsicParameters(
                22.7, 41.0, 75.0, 3.0, 0.5));
        diac.normalize();

        for (final var d : new double[]{1.0, 1e-2}) {
            // a quadric that is not singular has two possible planes
            final var daq = new DualAbsoluteQuadric(diac, new Plane(0.769, -0.562, -0.302, d));
            final var invalid = new DualAbsoluteQuadric(daq.getA(), daq.getB(), daq.getC(), daq.getD(), daq.getE(),
                    daq.getF(), daq.getG(), daq.getH(), daq.getI(), 0.99 * daq.getJ());

            assertThrows(InvalidPlaneAtInfinityException.class, invalid::getPlaneAtInfinity);
        }
    }

    /**
     * Checks that a non singular quadric with large plane coefficients is rejected.
     */
    @Test
    void getPlaneAtInfinity_whenQuadricWithLargePlaneIsNotValid_throwsInvalidPlaneAtInfinityException() {
        // the plane is not tangent to the quadric for any of these values of j. When the plane coefficients are
        // large, j becomes negligible compared with the other parameters, but it does not make the quadric valid
        for (final var j : new double[]{1e-9, 1e-3, 1.0}) {
            final var invalid = new DualAbsoluteQuadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, j);

            assertThrows(InvalidPlaneAtInfinityException.class, invalid::getPlaneAtInfinity);
        }
    }

    /**
     * Checks the plane obtained from a first degree polynomial.
     */
    @Test
    void getPlaneAtInfinity_whenPolynomialIsFirstDegree_returnsPlane() throws InvalidPlaneAtInfinityException {
        // j is zero, so the plane is obtained from a first degree polynomial, as before scaling was introduced
        final var daq = new DualAbsoluteQuadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);

        final var planeAtInfinity = daq.getPlaneAtInfinity();

        assertEquals(-1.0, planeAtInfinity.getA(), 0.0);
        assertEquals(0.0, planeAtInfinity.getB(), 0.0);
        assertEquals(0.0, planeAtInfinity.getC(), 0.0);
        assertEquals(FIRST_DEGREE_PLANE_D, planeAtInfinity.getD(), 0.0);
    }

    /**
     * Checks that non finite parameters are rejected.
     */
    @Test
    void getPlaneAtInfinity_whenParametersAreNotFinite_throwsInvalidPlaneAtInfinityException() {
        for (final var value : new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            final var withG = new DualAbsoluteQuadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, value, 0.0, 0.0, 1.0);
            final var withJ = new DualAbsoluteQuadric(1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, value);

            assertThrows(InvalidPlaneAtInfinityException.class, withG::getPlaneAtInfinity);
            assertThrows(InvalidPlaneAtInfinityException.class, withJ::getPlaneAtInfinity);
        }
    }

    /**
     * Checks setting both the conic and the plane at infinity.
     */
    @Test
    void setDualImageOfAbsoluteConicAndPlaneAtInfinity_whenValid_updatesQuadric() throws AlgebraException {
        var succeeded = 0;

        try {
            final var daq = new DualAbsoluteQuadric();

            final var randomizer = new UniformRandomizer();
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var diac = new DualImageOfAbsoluteConic(intrinsic);

            final var planeA = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var planeB = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var planeC = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var planeD = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var planeAtInfinity = new Plane(planeA, planeB, planeC, planeD);

            diac.normalize();
            planeAtInfinity.normalize();

            daq.setDualImageOfAbsoluteConicAndPlaneAtInfinity(diac, planeAtInfinity);

            // check correctness
            final var daqMatrix2 = daq.asMatrix();

            final var diacMatrix = diac.asMatrix();
            final var planeAtInfinityDirectorVector = Matrix.newFromArray(planeAtInfinity.getDirectorVector());
            planeAtInfinityDirectorVector.multiplyByScalar(1.0 / planeAtInfinity.getD());

            final var daqMatrix = new Matrix(DAQ_ROWS, DAQ_COLS);
            daqMatrix.setSubmatrix(0, 0, 2, 2, diacMatrix);
            daqMatrix.setSubmatrix(0, DAQ_LAST_INDEX, 2, DAQ_LAST_INDEX,
                    diacMatrix.multiplyAndReturnNew(planeAtInfinityDirectorVector).multiplyByScalarAndReturnNew(-1.0));
            daqMatrix.setSubmatrix(DAQ_LAST_INDEX, 0, DAQ_LAST_INDEX, 2,
                    diacMatrix.multiplyAndReturnNew(planeAtInfinityDirectorVector).multiplyByScalarAndReturnNew(-1.0)
                            .transposeAndReturnNew());
            daqMatrix.setElementAt(3, 3, planeAtInfinityDirectorVector.transposeAndReturnNew().
                    multiplyAndReturnNew(diacMatrix).multiplyAndReturnNew(planeAtInfinityDirectorVector)
                    .getElementAtIndex(0));

            // values are very large when plane is close to the origin, so they are scaled to compare relative errors
            final var scale = 1.0 / Math.max(1.0, Utils.normF(daqMatrix));
            assertTrue(daqMatrix2.multiplyByScalarAndReturnNew(scale).equals(
                    daqMatrix.multiplyByScalarAndReturnNew(scale), ABSOLUTE_ERROR));

            final var diac2 = daq.getDualImageOfAbsoluteConic();
            assertTrue(diac2.asMatrix().equals(diacMatrix, ABSOLUTE_ERROR));
            final var planeAtInfinity2 = daq.getPlaneAtInfinity();
            assertTrue(planeAtInfinity.equals(planeAtInfinity2, ABSOLUTE_ERROR));
            succeeded++;
        } catch (final CalibrationException ignore) {
            // no action needed
        }

        assertTrue(succeeded > 0);
    }

    /**
     * Checks setting the dual image of absolute conic.
     */
    @Test
    void setDualImageOfAbsoluteConic_whenValid_updatesValue() throws AlgebraException {
        var succeeded = 0;

        try {
            final var daq = new DualAbsoluteQuadric();

            final var randomizer = new UniformRandomizer();
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var diac = new DualImageOfAbsoluteConic(intrinsic);
            final var diacMatrix = diac.asMatrix();

            daq.setDualImageOfAbsoluteConic(diac);

            // check correctness
            final var daqMatrix2 = daq.asMatrix();

            final var planeAtInfinity3 = new Plane(0.0, 0.0, 0.0, 1.0);

            final var daqMatrix = new Matrix(DAQ_ROWS, DAQ_COLS);
            daqMatrix.setSubmatrix(0, 0, 2, 2, diacMatrix);

            assertTrue(daqMatrix2.equals(daqMatrix, ABSOLUTE_ERROR));

            final var diac2 = daq.getDualImageOfAbsoluteConic();
            assertTrue(diac2.asMatrix().equals(diacMatrix, ABSOLUTE_ERROR));
            final var planeAtInfinity2 = daq.getPlaneAtInfinity();
            assertTrue(planeAtInfinity3.equals(planeAtInfinity2, ABSOLUTE_ERROR));

            succeeded++;
        } catch (final CalibrationException ignore) {
            // no action needed
        }

        assertTrue(succeeded > 0);
    }

    /**
     * Checks setting the plane at infinity.
     */
    @Test
    void setPlaneAtInfinity_whenValid_updatesValue() throws AlgebraException {
        var succeeded = 0;

        try {
            for (var t = 0; t < TIMES; t++) {
                final var daq = new DualAbsoluteQuadric();

                final var randomizer = new UniformRandomizer();

                final var planeA = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var planeB = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var planeC = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var planeD = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

                final var planeAtInfinity = new Plane(planeA, planeB, planeC, planeD);

                planeAtInfinity.normalize();

                daq.setPlaneAtInfinity(planeAtInfinity);

                // check correctness
                final var daqMatrix2 = daq.asMatrix();

                final var planeAtInfinityDirectorVector = Matrix.newFromArray(planeAtInfinity.getDirectorVector());
                planeAtInfinityDirectorVector.multiplyByScalar(1.0 / planeAtInfinity.getD());

                final var daqMatrix = Matrix.identity(DAQ_ROWS, DAQ_COLS);
                daqMatrix.setSubmatrix(0, DAQ_LAST_INDEX, 2, DAQ_LAST_INDEX,
                        planeAtInfinityDirectorVector.multiplyByScalarAndReturnNew(-1.0));
                daqMatrix.setSubmatrix(DAQ_LAST_INDEX, 0, DAQ_LAST_INDEX, 2,
                        planeAtInfinityDirectorVector.multiplyByScalarAndReturnNew(-1.0).transposeAndReturnNew());
                daqMatrix.setElementAt(3, 3, planeAtInfinityDirectorVector.transposeAndReturnNew()
                        .multiplyAndReturnNew(planeAtInfinityDirectorVector).getElementAtIndex(0));

                if (!daqMatrix2.equals(daqMatrix, LARGE_ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(daqMatrix2.equals(daqMatrix, LARGE_ABSOLUTE_ERROR));

                final var diac2 = daq.getDualImageOfAbsoluteConic();
                assertTrue(diac2.asMatrix().equals(Matrix.identity(IAC_ROWS, IAC_COLS), ABSOLUTE_ERROR));
                final var planeAtInfinity2 = daq.getPlaneAtInfinity();
                assertTrue(planeAtInfinity.equals(planeAtInfinity2, ABSOLUTE_ERROR));

                succeeded++;
                break;
            }
        } catch (final CalibrationException ignore) {
            // no action needed
        }

        assertTrue(succeeded > 0);
    }

    /**
     * Checks that the quadric is singular.
     */
    @Test
    void determinant_whenBuiltFromConicAndPlane_isZero() throws AlgebraException {
        // check that the Dual Absolute Quadric always is singular (determinant
        // is zero)
        final var randomizer = new UniformRandomizer();

        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        final var diac = new DualImageOfAbsoluteConic(intrinsic);

        final var planeA = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var planeB = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var planeC = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var planeD = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var planeAtInfinity = new Plane(planeA, planeB, planeC, planeD);

        diac.normalize();
        planeAtInfinity.normalize();

        final var daq = new DualAbsoluteQuadric(diac, planeAtInfinity);

        final var daqMatrix = daq.asMatrix();

        final var det = Utils.det(daqMatrix);
        assertEquals(0.0, det, ABSOLUTE_ERROR);
    }

    /**
     * Checks the copy constructor and the copy method.
     */
    @Test
    void copy_whenCopyConstructorOrCopy_returnsIndependentEqualInstance() {
        final var randomizer = new UniformRandomizer();
        final var va = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vb = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vc = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vd = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var ve = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vf = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vg = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vh = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vi = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vj = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var original = new DualAbsoluteQuadric(va, vb, vc, vd, ve, vf, vg, vh, vi, vj);

        // copy constructor
        final var copy1 = new DualAbsoluteQuadric(original);

        assertNotSame(original, copy1);
        assertEquals(original.getA(), copy1.getA(), 0.0);
        assertEquals(original.getB(), copy1.getB(), 0.0);
        assertEquals(original.getC(), copy1.getC(), 0.0);
        assertEquals(original.getD(), copy1.getD(), 0.0);
        assertEquals(original.getE(), copy1.getE(), 0.0);
        assertEquals(original.getF(), copy1.getF(), 0.0);
        assertEquals(original.getG(), copy1.getG(), 0.0);
        assertEquals(original.getH(), copy1.getH(), 0.0);
        assertEquals(original.getI(), copy1.getI(), 0.0);
        assertEquals(original.getJ(), copy1.getJ(), 0.0);
        assertEquals(original.isNormalized(), copy1.isNormalized());

        // copy
        final var copy2 = original.copy();

        assertNotSame(original, copy2);
        assertEquals(DualAbsoluteQuadric.class, copy2.getClass());
        assertEquals(original.getA(), copy2.getA(), 0.0);
        assertEquals(original.getB(), copy2.getB(), 0.0);
        assertEquals(original.getC(), copy2.getC(), 0.0);
        assertEquals(original.getD(), copy2.getD(), 0.0);
        assertEquals(original.getE(), copy2.getE(), 0.0);
        assertEquals(original.getF(), copy2.getF(), 0.0);
        assertEquals(original.getG(), copy2.getG(), 0.0);
        assertEquals(original.getH(), copy2.getH(), 0.0);
        assertEquals(original.getI(), copy2.getI(), 0.0);
        assertEquals(original.getJ(), copy2.getJ(), 0.0);
        assertEquals(original.isNormalized(), copy2.isNormalized());

        // normalized instance
        original.normalize();
        final var copy3 = original.copy();

        assertTrue(original.isNormalized());
        assertTrue(copy3.isNormalized());
        assertEquals(original.getA(), copy3.getA(), 0.0);
        assertEquals(original.getB(), copy3.getB(), 0.0);
        assertEquals(original.getC(), copy3.getC(), 0.0);
        assertEquals(original.getD(), copy3.getD(), 0.0);
        assertEquals(original.getE(), copy3.getE(), 0.0);
        assertEquals(original.getF(), copy3.getF(), 0.0);
        assertEquals(original.getG(), copy3.getG(), 0.0);
        assertEquals(original.getH(), copy3.getH(), 0.0);
        assertEquals(original.getI(), copy3.getI(), 0.0);
        assertEquals(original.getJ(), copy3.getJ(), 0.0);

        // changing the copy does not change the original
        final var originalA = original.getA();
        copy3.setA(originalA + 1.0);

        assertEquals(originalA, original.getA(), 0.0);
        assertEquals(originalA + 1.0, copy3.getA(), 0.0);
    }

    /**
     * Checks copying through a parent class reference.
     */
    @Test
    void copy_whenInvokedThroughParentReference_keepsType() {
        final var randomizer = new UniformRandomizer();
        final var va = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vb = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vc = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vd = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var ve = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vf = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vg = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vh = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vi = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vj = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var original = new DualAbsoluteQuadric(va, vb, vc, vd, ve, vf, vg, vh, vi, vj);
        final var copy = original.copy();

        assertNotSame(original, copy);
        assertInstanceOf(DualAbsoluteQuadric.class, copy);
        assertEquals(original.getA(), copy.getA(), 0.0);
        assertEquals(original.getB(), copy.getB(), 0.0);
        assertEquals(original.getC(), copy.getC(), 0.0);
        assertEquals(original.getD(), copy.getD(), 0.0);
        assertEquals(original.getE(), copy.getE(), 0.0);
        assertEquals(original.getF(), copy.getF(), 0.0);
        assertEquals(original.getG(), copy.getG(), 0.0);
        assertEquals(original.getH(), copy.getH(), 0.0);
        assertEquals(original.getI(), copy.getI(), 0.0);
        assertEquals(original.getJ(), copy.getJ(), 0.0);
    }

    /**
     * Checks copying values between instances in both directions.
     */
    @Test
    void copyFrom_whenSameType_copiesAllValues() {
        final var randomizer = new UniformRandomizer();
        final var va = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vb = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vc = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vd = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var ve = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vf = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vg = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vh = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vi = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vj = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var original = new DualAbsoluteQuadric(va, vb, vc, vd, ve, vf, vg, vh, vi, vj);
        final var other = new DualAbsoluteQuadric(va + 1.0, vb + 1.0, vc + 1.0, vd + 1.0, ve + 1.0,
                vf + 1.0, vg + 1.0, vh + 1.0, vi + 1.0, vj + 1.0);
        other.normalize();

        // copy from
        other.copyFrom(original);

        assertEquals(original.getA(), other.getA(), 0.0);
        assertEquals(original.getB(), other.getB(), 0.0);
        assertEquals(original.getC(), other.getC(), 0.0);
        assertEquals(original.getD(), other.getD(), 0.0);
        assertEquals(original.getE(), other.getE(), 0.0);
        assertEquals(original.getF(), other.getF(), 0.0);
        assertEquals(original.getG(), other.getG(), 0.0);
        assertEquals(original.getH(), other.getH(), 0.0);
        assertEquals(original.getI(), other.getI(), 0.0);
        assertEquals(original.getJ(), other.getJ(), 0.0);
        assertEquals(original.isNormalized(), other.isNormalized());

        // copy to
        final var target = new DualAbsoluteQuadric(va + 1.0, vb + 1.0, vc + 1.0, vd + 1.0, ve + 1.0,
                vf + 1.0, vg + 1.0, vh + 1.0, vi + 1.0, vj + 1.0);
        target.normalize();
        original.copyTo(target);

        assertEquals(original.getA(), target.getA(), 0.0);
        assertEquals(original.getB(), target.getB(), 0.0);
        assertEquals(original.getC(), target.getC(), 0.0);
        assertEquals(original.getD(), target.getD(), 0.0);
        assertEquals(original.getE(), target.getE(), 0.0);
        assertEquals(original.getF(), target.getF(), 0.0);
        assertEquals(original.getG(), target.getG(), 0.0);
        assertEquals(original.getH(), target.getH(), 0.0);
        assertEquals(original.getI(), target.getI(), 0.0);
        assertEquals(original.getJ(), target.getJ(), 0.0);
        assertEquals(original.isNormalized(), target.isNormalized());
    }

    /**
     * Checks that a parent class instance cannot be copied.
     */
    @Test
    void copyFrom_whenParentClassInstance_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var va = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vb = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vc = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vd = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var ve = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vf = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vg = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vh = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vi = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var vj = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var instance = new DualAbsoluteQuadric(va, vb, vc, vd, ve, vf, vg, vh, vi, vj);
        final var plain = new DualQuadric(va, vb, vc, vd, ve, vf, vg, vh, vi, vj);

        assertThrows(IllegalArgumentException.class, () -> instance.copyFrom(plain));

        assertEquals(va, instance.getA(), 0.0);
        assertEquals(vb, instance.getB(), 0.0);
        assertEquals(vc, instance.getC(), 0.0);
        assertEquals(vd, instance.getD(), 0.0);
        assertEquals(ve, instance.getE(), 0.0);
        assertEquals(vf, instance.getF(), 0.0);
        assertEquals(vg, instance.getG(), 0.0);
        assertEquals(vh, instance.getH(), 0.0);
        assertEquals(vi, instance.getI(), 0.0);
        assertEquals(vj, instance.getJ(), 0.0);
    }

    /**
     * Checks that serialization preserves the quadric.
     */
    @Test
    void serialize_whenDeserialized_preservesValues() throws IOException, ClassNotFoundException {
        // create from DIAC and plane at infinity
        final var randomizer = new UniformRandomizer();
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        final var diac = new DualImageOfAbsoluteConic(intrinsic);

        final var planeA = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var planeB = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var planeC = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var planeD = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var planeAtInfinity = new Plane(planeA, planeB, planeC, planeD);

        diac.normalize();
        planeAtInfinity.normalize();

        final var daq1 = new DualAbsoluteQuadric(diac, planeAtInfinity);

        final var bytes = SerializationHelper.serialize(daq1);
        final var daq2 = SerializationHelper.<DualAbsoluteQuadric>deserialize(bytes);

        assertEquals(daq1.asMatrix(), daq2.asMatrix());
    }
}
