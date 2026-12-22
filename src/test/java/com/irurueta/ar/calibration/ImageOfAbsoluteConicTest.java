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
package com.irurueta.ar.calibration;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.SerializationHelper;
import com.irurueta.geometry.Conic;
import com.irurueta.geometry.DualConicNotAvailableException;
import com.irurueta.geometry.InvalidPinholeCameraIntrinsicParametersException;
import com.irurueta.geometry.NonSymmetricMatrixException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link ImageOfAbsoluteConic}.
 */
class ImageOfAbsoluteConicTest {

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
     * Number of rows of an image of absolute conic matrix.
     */
    private static final int IAC_ROWS = 3;
    /**
     * Number of columns of an image of absolute conic matrix.
     */
    private static final int IAC_COLS = 3;

    /**
     * Checks every constructor, the intrinsic parameters and the rejection of invalid matrices.
     */
    @Test
    void constructor_whenValidArguments_createsExpectedConic()
            throws InvalidPinholeCameraIntrinsicParametersException, NonSymmetricMatrixException, WrongSizeException {
        // create intrinsic parameters
        final var randomizer = new UniformRandomizer();
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        // test constructor from intrinsic parameters
        var iac = new ImageOfAbsoluteConic(intrinsic);

        final var intrinsic2 = iac.getIntrinsicParameters();

        assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getHorizontalPrincipalPoint(), intrinsic2.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalPrincipalPoint(), intrinsic2.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getSkewness(), intrinsic2.getSkewness(), ABSOLUTE_ERROR);

        final var intrinsic3 = iac.getIntrinsicParametersCholesky();

        assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic3.getHorizontalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalFocalLength(), intrinsic3.getVerticalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getHorizontalPrincipalPoint(), intrinsic3.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalPrincipalPoint(), intrinsic3.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getSkewness(), intrinsic2.getSkewness(), ABSOLUTE_ERROR);

        // test constructor from parameters
        var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        var f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        iac = new ImageOfAbsoluteConic(a, b, c, d, e, f);

        // check correctness
        assertEquals(a, iac.getA(), 0.0);
        assertEquals(b, iac.getB(), 0.0);
        assertEquals(c, iac.getC(), 0.0);
        assertEquals(d, iac.getD(), 0.0);
        assertEquals(e, iac.getE(), 0.0);
        assertEquals(f, iac.getF(), 0.0);

        // test constructor from matrix
        final var m = new Matrix(IAC_ROWS, IAC_COLS);
        // get random values
        a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        e = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        f = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        m.setElementAt(0, 0, a);
        m.setElementAt(0, 1, b);
        m.setElementAt(0, 2, d);
        m.setElementAt(1, 0, b);
        m.setElementAt(1, 1, c);
        m.setElementAt(1, 2, e);
        m.setElementAt(2, 0, d);
        m.setElementAt(2, 1, e);
        m.setElementAt(2, 2, f);

        iac = new ImageOfAbsoluteConic(m);

        assertEquals(m.getElementAt(0, 0), iac.getA(),0.0);
        assertEquals(m.getElementAt(0, 1), iac.getB(), 0.0);
        assertEquals(m.getElementAt(1, 1), iac.getC(), 0.0);
        assertEquals(m.getElementAt(0, 2), iac.getD(), 0.0);
        assertEquals(m.getElementAt(1, 2), iac.getE(), 0.0);
        assertEquals(m.getElementAt(2, 2), iac.getF(), 0.0);

        // Constructor using matrix with wrong size exception
        final var wrong1 = new Matrix(IAC_ROWS, IAC_COLS + 1);
        assertThrows(IllegalArgumentException.class, () -> new ImageOfAbsoluteConic(wrong1));

        // Constructor using non-symmetric matrix
        final var wrong2 = new Matrix(IAC_ROWS, IAC_COLS);
        wrong2.setElementAt(0, 0, a);
        wrong2.setElementAt(0, 1, b);
        wrong2.setElementAt(0, 2, d);
        wrong2.setElementAt(1, 0, b + 1.0);
        wrong2.setElementAt(1, 1, c);
        wrong2.setElementAt(1, 2, e + 1.0);
        wrong2.setElementAt(2, 0, d + 1.0);
        wrong2.setElementAt(2, 1, e);
        wrong2.setElementAt(2, 2, f);

        assertThrows(NonSymmetricMatrixException.class, () -> new ImageOfAbsoluteConic(wrong2));
    }

    /**
     * Checks the dual conic.
     */
    @Test
    void getDualConic_whenCreatedFromIntrinsics_returnsDualImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException, DualConicNotAvailableException {
        // create intrinsic parameters
        final var randomizer = new UniformRandomizer();
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        final var iac = new ImageOfAbsoluteConic(intrinsic);

        final var diac = (DualImageOfAbsoluteConic) iac.getDualConic();

        final var intrinsic2 = diac.getIntrinsicParameters();

        assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getHorizontalPrincipalPoint(), intrinsic2.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalPrincipalPoint(), intrinsic2.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getSkewness(), intrinsic2.getSkewness(), ABSOLUTE_ERROR);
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

        final var original = new ImageOfAbsoluteConic(va, vb, vc, vd, ve, vf);

        // copy constructor
        final var copy1 = new ImageOfAbsoluteConic(original);

        assertNotSame(original, copy1);
        assertEquals(original.getA(), copy1.getA(), 0.0);
        assertEquals(original.getB(), copy1.getB(), 0.0);
        assertEquals(original.getC(), copy1.getC(), 0.0);
        assertEquals(original.getD(), copy1.getD(), 0.0);
        assertEquals(original.getE(), copy1.getE(), 0.0);
        assertEquals(original.getF(), copy1.getF(), 0.0);
        assertEquals(original.isNormalized(), copy1.isNormalized());

        // copy
        final var copy2 = original.copy();

        assertNotSame(original, copy2);
        assertEquals(ImageOfAbsoluteConic.class, copy2.getClass());
        assertEquals(original.getA(), copy2.getA(), 0.0);
        assertEquals(original.getB(), copy2.getB(), 0.0);
        assertEquals(original.getC(), copy2.getC(), 0.0);
        assertEquals(original.getD(), copy2.getD(), 0.0);
        assertEquals(original.getE(), copy2.getE(), 0.0);
        assertEquals(original.getF(), copy2.getF(), 0.0);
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

        final var original = new ImageOfAbsoluteConic(va, vb, vc, vd, ve, vf);
        final var copy = original.copy();

        assertNotSame(original, copy);
        assertInstanceOf(ImageOfAbsoluteConic.class, copy);
        assertEquals(original.getA(), copy.getA(), 0.0);
        assertEquals(original.getB(), copy.getB(), 0.0);
        assertEquals(original.getC(), copy.getC(), 0.0);
        assertEquals(original.getD(), copy.getD(), 0.0);
        assertEquals(original.getE(), copy.getE(), 0.0);
        assertEquals(original.getF(), copy.getF(), 0.0);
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

        final var original = new ImageOfAbsoluteConic(va, vb, vc, vd, ve, vf);
        final var other = new ImageOfAbsoluteConic(va + 1.0, vb + 1.0, vc + 1.0,
                vd + 1.0, ve + 1.0, vf + 1.0);
        other.normalize();

        // copy from
        other.copyFrom(original);

        assertEquals(original.getA(), other.getA(), 0.0);
        assertEquals(original.getB(), other.getB(), 0.0);
        assertEquals(original.getC(), other.getC(), 0.0);
        assertEquals(original.getD(), other.getD(), 0.0);
        assertEquals(original.getE(), other.getE(), 0.0);
        assertEquals(original.getF(), other.getF(), 0.0);
        assertEquals(original.isNormalized(), other.isNormalized());

        // copy to
        final var target = new ImageOfAbsoluteConic(va + 1.0, vb + 1.0, vc + 1.0,
                vd + 1.0, ve + 1.0, vf + 1.0);
        target.normalize();
        original.copyTo(target);

        assertEquals(original.getA(), target.getA(), 0.0);
        assertEquals(original.getB(), target.getB(), 0.0);
        assertEquals(original.getC(), target.getC(), 0.0);
        assertEquals(original.getD(), target.getD(), 0.0);
        assertEquals(original.getE(), target.getE(), 0.0);
        assertEquals(original.getF(), target.getF(), 0.0);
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

        final var instance = new ImageOfAbsoluteConic(va, vb, vc, vd, ve, vf);
        final var plain = new Conic(va, vb, vc, vd, ve, vf);

        assertThrows(IllegalArgumentException.class, () -> instance.copyFrom(plain));

        assertEquals(va, instance.getA(), 0.0);
        assertEquals(vb, instance.getB(), 0.0);
        assertEquals(vc, instance.getC(), 0.0);
        assertEquals(vd, instance.getD(), 0.0);
        assertEquals(ve, instance.getE(), 0.0);
        assertEquals(vf, instance.getF(), 0.0);
    }

    /**
     * Checks that serialization preserves the conic.
     */
    @Test
    void serialize_whenDeserialized_preservesValues()
            throws InvalidPinholeCameraIntrinsicParametersException, IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        // test constructor from intrinsic parameters
        final var iac1 = new ImageOfAbsoluteConic(intrinsic);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(iac1);
        final var iac2 = SerializationHelper.<ImageOfAbsoluteConic>deserialize(bytes);

        // check
        assertEquals(iac1.asMatrix(), iac2.asMatrix());
    }
}
