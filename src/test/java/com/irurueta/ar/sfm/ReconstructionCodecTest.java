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
package com.irurueta.ar.sfm;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import javax.tools.ToolProvider;
import java.io.File;
import java.io.IOException;
import java.io.Serial;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link ReconstructionCodec}.
 */
class ReconstructionCodecTest {

    /**
     * Identifier of the encoded data. It has characters outside the ASCII range.
     */
    private static final String ID = "id-\u00f1-\u20ac";

    /**
     * Identifier of the point of the encoded sample.
     */
    private static final String POINT_ID = "point";

    /**
     * Identifier of the view of the encoded sample and camera.
     */
    private static final int VIEW_ID = 7;

    /**
     * Position of the color record.
     */
    private static final int COLOR_POSITION = 42;

    /**
     * Quality score of the encoded data.
     */
    private static final double QUALITY_SCORE = 0.25;

    /**
     * Value of a coordinate.
     */
    private static final double X = 1.5;

    /**
     * Value of a coordinate.
     */
    private static final double Y = -2.25;

    /**
     * Value of a coordinate.
     */
    private static final double Z = 1.0 / 3.0;

    /**
     * Value of a homogeneous coordinate.
     */
    private static final double W = 3.0;

    /**
     * Size of the covariance of a sample.
     */
    private static final int SAMPLE_COVARIANCE_SIZE = 2;

    /**
     * Size of the covariance of a point.
     */
    private static final int POINT_COVARIANCE_SIZE = 3;

    /**
     * Size of the covariance of a camera.
     */
    private static final int CAMERA_COVARIANCE_SIZE = 11;

    /**
     * Zero with a negative sign.
     */
    private static final double NEGATIVE_ZERO = -0.0;

    /**
     * Name of a class that only the class loader created by a test can find.
     */
    private static final String EXTERNAL_CLASS_NAME = "ExternalColorData";

    /**
     * A point with all its fields set is decoded with the same values and without color data.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void decodePoint_whenAllFieldsSet_returnsSameValues() throws WrongSizeException {
        final var point = new ReconstructedPoint3D();
        point.setId(ID);
        point.setPoint(new InhomogeneousPoint3D(X, Y, Z));
        point.setInlier(true);
        point.setQualityScore(QUALITY_SCORE);
        point.setCovariance(covariance(SAMPLE_COVARIANCE_SIZE + 1));
        point.setColorData(new CustomColorData());

        final var result = ReconstructionCodec.decodePoint(ReconstructionCodec.encode(point, COLOR_POSITION));

        assertEquals(ID, result.getId());
        assertInstanceOf(InhomogeneousPoint3D.class, result.getPoint());
        assertCoordinates(new double[]{X, Y, Z}, result.getPoint());
        assertTrue(result.isInlier());
        assertEquals(QUALITY_SCORE, result.getQualityScore());
        assertEquals(point.getCovariance(), result.getCovariance());
        assertNull(result.getColorData());
    }

    /**
     * A point with null fields is decoded with null fields.
     */
    @Test
    void decodePoint_whenFieldsAreNull_returnsNullFields() {
        final var result = ReconstructionCodec.decodePoint(
                ReconstructionCodec.encode(new ReconstructedPoint3D(), ReconstructionCodec.NO_COLOR));

        assertNull(result.getId());
        assertNull(result.getPoint());
        assertFalse(result.isInlier());
        assertEquals(ReconstructedPoint3D.DEFAULT_QUALITY_SCORE, result.getQualityScore());
        assertNull(result.getCovariance());
    }

    /**
     * Homogeneous 3D points that are not normalized keep their raw coordinates.
     */
    @Test
    void decodePoint_whenHomogeneous_returnsRawCoordinates() {
        final var point = new ReconstructedPoint3D();
        point.setPoint(new HomogeneousPoint3D(X, Y, Z, W));

        final var result = ReconstructionCodec.decodePoint(
                ReconstructionCodec.encode(point, ReconstructionCodec.NO_COLOR));

        final var coordinates = assertInstanceOf(HomogeneousPoint3D.class, result.getPoint());
        assertFalse(coordinates.isNormalized());
        assertArrayEquals(new double[]{X, Y, Z, W}, new double[]{coordinates.getX(), coordinates.getY(),
                coordinates.getZ(), coordinates.getW()});
    }

    /**
     * Normalized homogeneous 3D points keep their coordinates and their normalization mark.
     */
    @Test
    void decodePoint_whenNormalizedHomogeneous_keepsNormalization() {
        final var coordinates = new HomogeneousPoint3D(X, Y, Z, W);
        coordinates.normalize();
        final var point = new ReconstructedPoint3D();
        point.setPoint(coordinates);

        final var result = ReconstructionCodec.decodePoint(
                ReconstructionCodec.encode(point, ReconstructionCodec.NO_COLOR));

        final var decoded = assertInstanceOf(HomogeneousPoint3D.class, result.getPoint());
        assertTrue(decoded.isNormalized());
        assertArrayEquals(
                new double[]{coordinates.getX(), coordinates.getY(), coordinates.getZ(), coordinates.getW()},
                new double[]{decoded.getX(), decoded.getY(), decoded.getZ(), decoded.getW()});
    }

    /**
     * Special values of coordinates, quality score and covariance are kept bit by bit.
     *
     * @param value special value.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, NEGATIVE_ZERO,
            Double.MIN_VALUE, Double.MAX_VALUE})
    void decodePoint_whenSpecialValues_returnsSameBits(final double value) throws WrongSizeException {
        final var covariance = new Matrix(1, 1);
        covariance.setElementAtIndex(0, value);
        final var point = new ReconstructedPoint3D();
        point.setPoint(new InhomogeneousPoint3D(value, value, value));
        point.setQualityScore(value);
        point.setCovariance(covariance);

        final var result = ReconstructionCodec.decodePoint(
                ReconstructionCodec.encode(point, ReconstructionCodec.NO_COLOR));

        assertCoordinates(new double[]{value, value, value}, result.getPoint());
        assertEquals(value, result.getQualityScore());
        assertEquals(value, result.getCovariance().getElementAtIndex(0));
    }

    /**
     * Covariances of the sizes used by samples, points and cameras are kept.
     *
     * @param size number of rows and columns.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(ints = {SAMPLE_COVARIANCE_SIZE, POINT_COVARIANCE_SIZE, CAMERA_COVARIANCE_SIZE})
    void decodePoint_whenCovarianceOfAnySize_returnsSameCovariance(final int size) throws WrongSizeException {
        final var point = new ReconstructedPoint3D();
        point.setCovariance(covariance(size));

        final var result = ReconstructionCodec.decodePoint(
                ReconstructionCodec.encode(point, ReconstructionCodec.NO_COLOR));

        assertEquals(size, result.getCovariance().getRows());
        assertEquals(size, result.getCovariance().getColumns());
        assertArrayEquals(point.getCovariance().getBuffer(), result.getCovariance().getBuffer());
    }

    /**
     * A sample with all its fields set is decoded with the same values, without color data and without
     * reconstructed point.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void decodeSample_whenAllFieldsSet_returnsSameValues() throws WrongSizeException {
        final var sample = new Sample2D();
        sample.setId(ID);
        sample.setViewId(VIEW_ID);
        sample.setPointId(POINT_ID);
        sample.setPoint(new InhomogeneousPoint2D(X, Y));
        sample.setInlier(false);
        sample.setQualityScore(QUALITY_SCORE);
        sample.setCovariance(covariance(SAMPLE_COVARIANCE_SIZE));
        sample.setColorData(new CustomColorData());
        sample.setReconstructedPoint(new ReconstructedPoint3D());

        final var result = ReconstructionCodec.decodeSample(ReconstructionCodec.encode(sample, COLOR_POSITION));

        assertEquals(ID, result.getId());
        assertEquals(VIEW_ID, result.getViewId());
        assertEquals(POINT_ID, result.getPointId());
        final var coordinates = assertInstanceOf(InhomogeneousPoint2D.class, result.getPoint());
        assertEquals(X, coordinates.getInhomX());
        assertEquals(Y, coordinates.getInhomY());
        assertFalse(result.isInlier());
        assertEquals(QUALITY_SCORE, result.getQualityScore());
        assertEquals(sample.getCovariance(), result.getCovariance());
        assertNull(result.getColorData());
        assertNull(result.getReconstructedPoint());
    }

    /**
     * A sample with default fields is decoded with default fields.
     */
    @Test
    void decodeSample_whenFieldsAreNull_returnsNullFields() {
        final var result = ReconstructionCodec.decodeSample(
                ReconstructionCodec.encode(new Sample2D(), ReconstructionCodec.NO_COLOR));

        assertNull(result.getId());
        assertNull(result.getPointId());
        assertNull(result.getPoint());
        assertNull(result.getCovariance());
        assertTrue(result.isInlier());
        assertEquals(Sample2D.DEFAULT_QUALITY_SCORE, result.getQualityScore());
    }

    /**
     * Homogeneous 2D points that are not normalized keep their raw coordinates.
     */
    @Test
    void decodeSample_whenHomogeneous_returnsRawCoordinates() {
        final var sample = new Sample2D();
        sample.setPoint(new HomogeneousPoint2D(X, Y, W));

        final var result = ReconstructionCodec.decodeSample(
                ReconstructionCodec.encode(sample, ReconstructionCodec.NO_COLOR));

        final var coordinates = assertInstanceOf(HomogeneousPoint2D.class, result.getPoint());
        assertFalse(coordinates.isNormalized());
        assertArrayEquals(new double[]{X, Y, W},
                new double[]{coordinates.getX(), coordinates.getY(), coordinates.getW()});
    }

    /**
     * Normalized homogeneous 2D points keep their coordinates and their normalization mark.
     */
    @Test
    void decodeSample_whenNormalizedHomogeneous_keepsNormalization() {
        final var coordinates = new HomogeneousPoint2D(X, Y, W);
        coordinates.normalize();
        final var sample = new Sample2D();
        sample.setPoint(coordinates);

        final var result = ReconstructionCodec.decodeSample(
                ReconstructionCodec.encode(sample, ReconstructionCodec.NO_COLOR));

        final var decoded = assertInstanceOf(HomogeneousPoint2D.class, result.getPoint());
        assertTrue(decoded.isNormalized());
        assertArrayEquals(new double[]{coordinates.getX(), coordinates.getY(), coordinates.getW()},
                new double[]{decoded.getX(), decoded.getY(), decoded.getW()});
    }

    /**
     * The position of the color record of a point and of a sample can be read from their records.
     */
    @Test
    void getColorPosition_whenEncoded_returnsGivenPosition() {
        final var point = ReconstructionCodec.encode(new ReconstructedPoint3D(), COLOR_POSITION);
        final var sample = ReconstructionCodec.encode(new Sample2D(), ReconstructionCodec.NO_COLOR);

        assertEquals(COLOR_POSITION, ReconstructionCodec.getColorPosition(point));
        assertEquals(ReconstructionCodec.NO_COLOR, ReconstructionCodec.getColorPosition(sample));
    }

    /**
     * A camera is decoded with the same values.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void decodeCamera_whenEncoded_returnsSameValues() throws WrongSizeException {
        final var camera = new EstimatedCamera();
        camera.setId(ID);
        camera.setViewId(VIEW_ID);
        camera.setCamera(new PinholeCamera());
        camera.setQualityScore(QUALITY_SCORE);
        camera.setCovariance(covariance(SAMPLE_COVARIANCE_SIZE));

        final var result = ReconstructionCodec.decodeCamera(ReconstructionCodec.encodeCamera(camera));

        assertEquals(ID, result.getId());
        assertEquals(VIEW_ID, result.getViewId());
        assertEquals(camera.getCamera().getInternalMatrix(), result.getCamera().getInternalMatrix());
        assertEquals(QUALITY_SCORE, result.getQualityScore());
        assertEquals(camera.getCovariance(), result.getCovariance());
    }

    /**
     * Color data is decoded with the same class and values.
     */
    @Test
    void decodeColor_whenEncoded_returnsSameValues() {
        final var color = new CustomColorData();
        color.setId(ID);
        color.setQualityScore(QUALITY_SCORE);

        final var result = ReconstructionCodec.decodeColor(ReconstructionCodec.encodeColor(color));

        assertInstanceOf(CustomColorData.class, result);
        assertEquals(ID, result.getId());
        assertEquals(QUALITY_SCORE, result.getQualityScore());
    }

    /**
     * A class of color data that only the context class loader can find is read with it, and reading fails without it.
     *
     * @param directory directory where the class is compiled.
     * @throws IOException                  if the class cannot be written.
     * @throws ReflectiveOperationException if the class cannot be instantiated.
     */
    @Test
    void decodeColor_whenClassOnlyInContextLoader_usesContextLoader(@TempDir final Path directory)
            throws IOException, ReflectiveOperationException {
        final var source = directory.resolve(EXTERNAL_CLASS_NAME + ".java");
        Files.writeString(source, "public class " + EXTERNAL_CLASS_NAME
                + " extends com.irurueta.ar.sfm.PointColorData {\n"
                + "public void average(com.irurueta.ar.sfm.PointColorData other,\n"
                + "com.irurueta.ar.sfm.PointColorData result) { }\n"
                + "public com.irurueta.ar.sfm.PointColorData copy() {\n"
                + "var result = new " + EXTERNAL_CLASS_NAME + "();\n"
                + "result.copyFrom(this);\n"
                + "return result;\n"
                + "}\n"
                + "}\n");
        // the superclass implements an interface of geometry, so the compiler needs both libraries
        final var classPath = Path.of(PointColorData.class.getProtectionDomain().getCodeSource().getLocation()
                .getPath()) + File.pathSeparator
                + Path.of(Copyable.class.getProtectionDomain().getCodeSource().getLocation().getPath());
        final var compiler = ToolProvider.getSystemJavaCompiler();
        assertNotNull(compiler);
        assertEquals(0, compiler.run(null, null, null, "-classpath", classPath, "-d", directory.toString(),
                source.toString()));

        final var thread = Thread.currentThread();
        final var previous = thread.getContextClassLoader();
        try (final var loader = new URLClassLoader(new URL[]{directory.toUri().toURL()},
                PointColorData.class.getClassLoader())) {
            final var color = (PointColorData) loader.loadClass(EXTERNAL_CLASS_NAME).getDeclaredConstructor()
                    .newInstance();
            final var data = ReconstructionCodec.encodeColor(color);

            assertThrows(ReconstructionStorageException.class, () -> ReconstructionCodec.decodeColor(data));

            thread.setContextClassLoader(loader);
            final var result = ReconstructionCodec.decodeColor(data);

            assertEquals(color.getClass(), result.getClass());
        } finally {
            thread.setContextClassLoader(previous);
        }
    }

    /**
     * Color data that cannot be serialized gives a storage exception.
     */
    @Test
    void encodeColor_whenNotSerializable_throwsReconstructionStorageException() {
        final var color = new NotSerializableColorData();

        final var e = assertThrows(ReconstructionStorageException.class,
                () -> ReconstructionCodec.encodeColor(color));

        assertInstanceOf(IOException.class, e.getCause());
    }

    /**
     * Data that is not a serialized object gives a storage exception.
     */
    @Test
    void decodeColor_whenCorruptData_throwsReconstructionStorageException() {
        final var data = new byte[Long.BYTES];

        assertThrows(ReconstructionStorageException.class, () -> ReconstructionCodec.decodeColor(data));
    }

    /**
     * Data of another type gives a storage exception.
     */
    @Test
    void decodeColor_whenOtherType_throwsReconstructionStorageException() {
        final var data = ReconstructionCodec.encodeCamera(new EstimatedCamera());

        assertThrows(ReconstructionStorageException.class, () -> ReconstructionCodec.decodeColor(data));
    }

    /**
     * Creates a square matrix with a different value on each element.
     *
     * @param size number of rows and columns.
     * @return the matrix.
     * @throws WrongSizeException if size is not positive.
     */
    private static Matrix covariance(final int size) throws WrongSizeException {
        final var matrix = new Matrix(size, size);
        final var buffer = matrix.getBuffer();
        for (var i = 0; i < buffer.length; i++) {
            buffer[i] = Z * (i + 1);
        }
        return matrix;
    }

    /**
     * Checks the coordinates of an inhomogeneous 3D point.
     *
     * @param expected expected coordinates.
     * @param point    point to check.
     */
    private static void assertCoordinates(final double[] expected, final Point3D point) {
        final var inhomogeneous = assertInstanceOf(InhomogeneousPoint3D.class, point);
        assertArrayEquals(expected,
                new double[]{inhomogeneous.getX(), inhomogeneous.getY(), inhomogeneous.getZ()});
    }

    /**
     * Serializable color data.
     */
    private static class CustomColorData extends PointColorData {

        /**
         * Serialization version.
         */
        @Serial
        private static final long serialVersionUID = 1L;

        @Override
        public void average(final PointColorData other, final PointColorData result) {
            // averaging is not exercised by these tests
        }

        @Override
        public CustomColorData copy() {
            final var result = new CustomColorData();
            result.copyFrom(this);
            return result;
        }
    }

    /**
     * Color data holding a value that cannot be serialized.
     */
    private static final class NotSerializableColorData extends CustomColorData {

        /**
         * Serialization version.
         */
        @Serial
        private static final long serialVersionUID = 1L;

        /**
         * Value that cannot be serialized.
         */
        private final Object value = new Object();

        @Override
        public NotSerializableColorData copy() {
            final var result = new NotSerializableColorData();
            result.copyFrom(this);
            return result;
        }
    }
}
