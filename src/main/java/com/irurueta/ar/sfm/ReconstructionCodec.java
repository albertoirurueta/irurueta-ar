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
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.ObjectInputStream;
import java.io.ObjectOutputStream;
import java.io.ObjectStreamClass;
import java.nio.ByteBuffer;

/**
 * Converts the data kept by a {@link ReconstructionStorage} to records of bytes and back.
 *
 * <p>Points and samples have their own layout, so that they take little space and their doubles are kept bit by bit.
 * Their colour is not part of the record: the record only holds the position of the record of the colour, which is
 * converted with {@link #encodeColor(PointColorData)}. Cameras and colours are converted with Java serialization.
 *
 * <p>The records are only meant to be read by the process that has written them.
 */
final class ReconstructionCodec {

    /**
     * Value of the position of the colour record when there is no colour.
     */
    static final int NO_COLOR = -1;

    /**
     * Tag of inhomogeneous coordinates, written as raw values.
     */
    private static final byte INHOMOGENEOUS = 0;

    /**
     * Tag of homogeneous coordinates that are not normalized, written as raw values.
     */
    private static final byte HOMOGENEOUS = 1;

    /**
     * Tag of coordinates written with Java serialization.
     */
    private static final byte SERIALIZED = 2;

    /**
     * Length written for a null string.
     */
    private static final int NULL_LENGTH = -1;

    /**
     * Constructor. This class only has static methods.
     */
    private ReconstructionCodec() {
    }

    /**
     * Converts a reconstructed point to bytes. Its color data is not included.
     *
     * @param point         point to convert.
     * @param colorPosition position of the record of the color of the point, or {@link #NO_COLOR}.
     * @return record of the point.
     * @throws ReconstructionStorageException if the coordinates need serialization and cannot be serialized.
     */
    static byte[] encode(final ReconstructedPoint3D point, final int colorPosition) {
        final var id = point.getId();
        final var coordinates = point.getPoint();
        final var covariance = point.getCovariance();

        final var tag = tag(coordinates);
        final var serialized = tag == SERIALIZED ? serialize(coordinates) : null;
        final var values = tag == SERIALIZED ? null : values(coordinates);

        final var size = Integer.BYTES + size(id) + size(values, serialized) + 1 + Double.BYTES + size(covariance);
        final var buffer = ByteBuffer.allocate(size);
        buffer.putInt(colorPosition);
        put(buffer, id);
        put(buffer, tag, values, serialized);
        put(buffer, point.isInlier());
        buffer.putDouble(point.getQualityScore());
        put(buffer, covariance);
        return buffer.array();
    }

    /**
     * Converts a sample to bytes. Its color data and its reconstructed point are not included.
     *
     * @param sample        sample to convert.
     * @param colorPosition position of the record of the color of the sample, or {@link #NO_COLOR}.
     * @return record of the sample.
     * @throws ReconstructionStorageException if the coordinates need serialization and cannot be serialized.
     */
    static byte[] encode(final Sample2D sample, final int colorPosition) {
        final var id = sample.getId();
        final var pointId = sample.getPointId();
        final var coordinates = sample.getPoint();
        final var covariance = sample.getCovariance();

        final var tag = tag(coordinates);
        final var serialized = tag == SERIALIZED ? serialize(coordinates) : null;
        final var values = tag == SERIALIZED ? null : values(coordinates);

        final var size = 2 * Integer.BYTES + size(id) + size(pointId) + size(values, serialized) + 1 + Double.BYTES
                + size(covariance);
        final var buffer = ByteBuffer.allocate(size);
        buffer.putInt(colorPosition);
        buffer.putInt(sample.getViewId());
        put(buffer, id);
        put(buffer, pointId);
        put(buffer, tag, values, serialized);
        put(buffer, sample.isInlier());
        buffer.putDouble(sample.getQualityScore());
        put(buffer, covariance);
        return buffer.array();
    }

    /**
     * Converts a record of a reconstructed point back. The color data of the result is null: it is in the record at
     * {@link #getColorPosition(byte[])}.
     *
     * @param data record created by {@link #encode(ReconstructedPoint3D, int)}.
     * @return a new point.
     * @throws ReconstructionStorageException if the data cannot be read.
     */
    static ReconstructedPoint3D decodePoint(final byte[] data) {
        final var buffer = ByteBuffer.wrap(data);
        // skip the color position
        buffer.getInt();

        final var point = new ReconstructedPoint3D();
        point.setId(getString(buffer));
        point.setPoint(getPoint3D(buffer));
        point.setInlier(buffer.get() != 0);
        point.setQualityScore(buffer.getDouble());
        point.setCovariance(getMatrix(buffer));
        return point;
    }

    /**
     * Converts a record of a sample back. The color data of the result is null: it is in the record at
     * {@link #getColorPosition(byte[])}. The reconstructed point of the result is also null.
     *
     * @param data record created by {@link #encode(Sample2D, int)}.
     * @return a new sample.
     * @throws ReconstructionStorageException if the data cannot be read.
     */
    static Sample2D decodeSample(final byte[] data) {
        final var buffer = ByteBuffer.wrap(data);
        // skip the color position
        buffer.getInt();

        final var sample = new Sample2D();
        sample.setViewId(buffer.getInt());
        sample.setId(getString(buffer));
        sample.setPointId(getString(buffer));
        sample.setPoint(getPoint2D(buffer));
        sample.setInlier(buffer.get() != 0);
        sample.setQualityScore(buffer.getDouble());
        sample.setCovariance(getMatrix(buffer));
        return sample;
    }

    /**
     * Gets the position of the record of the color held by a record of a point or of a sample.
     *
     * @param data record of a point or of a sample.
     * @return position of the color record, or {@link #NO_COLOR}.
     */
    static int getColorPosition(final byte[] data) {
        return ByteBuffer.wrap(data).getInt();
    }

    /**
     * Converts an estimated camera to bytes.
     *
     * @param camera camera to convert.
     * @return record of the camera.
     * @throws ReconstructionStorageException if the camera cannot be serialized.
     */
    static byte[] encodeCamera(final EstimatedCamera camera) {
        return serialize(camera);
    }

    /**
     * Converts a record of an estimated camera back.
     *
     * @param data record created by {@link #encodeCamera(EstimatedCamera)}.
     * @return a new camera.
     * @throws ReconstructionStorageException if the data cannot be read.
     */
    static EstimatedCamera decodeCamera(final byte[] data) {
        return deserialize(data, 0, data.length, EstimatedCamera.class);
    }

    /**
     * Converts color data to bytes.
     *
     * @param colorData color data to convert.
     * @return record of the color data.
     * @throws ReconstructionStorageException if the color data cannot be serialized.
     */
    static byte[] encodeColor(final PointColorData colorData) {
        return serialize(colorData);
    }

    /**
     * Converts a record of color data back. Its class is searched with the default class loader and then with the
     * context class loader of the current thread.
     *
     * @param data record created by {@link #encodeColor(PointColorData)}.
     * @return a new instance of color data.
     * @throws ReconstructionStorageException if the data cannot be read.
     */
    static PointColorData decodeColor(final byte[] data) {
        return deserialize(data, 0, data.length, PointColorData.class);
    }

    /**
     * Chooses how the coordinates of a 2D point are written.
     *
     * @param point point, which can be null.
     * @return tag of the coordinates.
     */
    private static byte tag(final Point2D point) {
        if (point == null) {
            return SERIALIZED;
        }
        if (point.getClass() == InhomogeneousPoint2D.class) {
            return INHOMOGENEOUS;
        }
        return point.getClass() == HomogeneousPoint2D.class && !point.isNormalized() ? HOMOGENEOUS : SERIALIZED;
    }

    /**
     * Chooses how the coordinates of a 3D point are written.
     *
     * @param point point, which can be null.
     * @return tag of the coordinates.
     */
    private static byte tag(final Point3D point) {
        if (point == null) {
            return SERIALIZED;
        }
        if (point.getClass() == InhomogeneousPoint3D.class) {
            return INHOMOGENEOUS;
        }
        return point.getClass() == HomogeneousPoint3D.class && !point.isNormalized() ? HOMOGENEOUS : SERIALIZED;
    }

    /**
     * Gets the raw coordinates of a 2D point whose tag is not {@link #SERIALIZED}.
     *
     * @param point point.
     * @return raw coordinates.
     */
    private static double[] values(final Point2D point) {
        if (point instanceof HomogeneousPoint2D homogeneous) {
            return new double[]{homogeneous.getX(), homogeneous.getY(), homogeneous.getW()};
        }
        final var inhomogeneous = (InhomogeneousPoint2D) point;
        return new double[]{inhomogeneous.getX(), inhomogeneous.getY()};
    }

    /**
     * Gets the raw coordinates of a 3D point whose tag is not {@link #SERIALIZED}.
     *
     * @param point point.
     * @return raw coordinates.
     */
    private static double[] values(final Point3D point) {
        if (point instanceof HomogeneousPoint3D homogeneous) {
            return new double[]{homogeneous.getX(), homogeneous.getY(), homogeneous.getZ(), homogeneous.getW()};
        }
        final var inhomogeneous = (InhomogeneousPoint3D) point;
        return new double[]{inhomogeneous.getX(), inhomogeneous.getY(), inhomogeneous.getZ()};
    }

    /**
     * Gets the number of bytes of a string.
     *
     * @param value string, which can be null.
     * @return number of bytes.
     */
    private static int size(final String value) {
        return Integer.BYTES + (value != null ? value.length() * Character.BYTES : 0);
    }

    /**
     * Gets the number of bytes of some coordinates, including their tag.
     *
     * @param values     raw coordinates, or null if the coordinates are serialized.
     * @param serialized serialized coordinates, or null if the coordinates are raw.
     * @return number of bytes.
     */
    private static int size(final double[] values, final byte[] serialized) {
        return 1 + (values != null ? values.length * Double.BYTES : Integer.BYTES + serialized.length);
    }

    /**
     * Gets the number of bytes of a covariance, including its flag.
     *
     * @param covariance covariance, which can be null.
     * @return number of bytes.
     */
    private static int size(final Matrix covariance) {
        return 1 + (covariance != null ? 2 * Integer.BYTES + covariance.getBuffer().length * Double.BYTES : 0);
    }

    /**
     * Writes a flag.
     *
     * @param buffer buffer to write into.
     * @param value  value of the flag.
     */
    private static void put(final ByteBuffer buffer, final boolean value) {
        buffer.put((byte) (value ? 1 : 0));
    }

    /**
     * Writes a string as its length and its characters, so that any string is kept as it is.
     *
     * @param buffer buffer to write into.
     * @param value  string, which can be null.
     */
    private static void put(final ByteBuffer buffer, final String value) {
        if (value == null) {
            buffer.putInt(NULL_LENGTH);
            return;
        }
        buffer.putInt(value.length());
        for (var i = 0; i < value.length(); i++) {
            buffer.putChar(value.charAt(i));
        }
    }

    /**
     * Writes some coordinates.
     *
     * @param buffer     buffer to write into.
     * @param tag        tag of the coordinates.
     * @param values     raw coordinates, or null if the coordinates are serialized.
     * @param serialized serialized coordinates, or null if the coordinates are raw.
     */
    private static void put(final ByteBuffer buffer, final byte tag, final double[] values, final byte[] serialized) {
        buffer.put(tag);
        if (values != null) {
            for (final var value : values) {
                buffer.putDouble(value);
            }
        } else {
            buffer.putInt(serialized.length);
            buffer.put(serialized);
        }
    }

    /**
     * Writes a covariance as a flag of presence followed by its size and its values.
     *
     * @param buffer     buffer to write into.
     * @param covariance covariance, which can be null.
     */
    private static void put(final ByteBuffer buffer, final Matrix covariance) {
        put(buffer, covariance != null);
        if (covariance != null) {
            buffer.putInt(covariance.getRows());
            buffer.putInt(covariance.getColumns());
            for (final var value : covariance.getBuffer()) {
                buffer.putDouble(value);
            }
        }
    }

    /**
     * Reads a string.
     *
     * @param buffer buffer to read from.
     * @return the string, which can be null.
     */
    private static String getString(final ByteBuffer buffer) {
        final var length = buffer.getInt();
        if (length == NULL_LENGTH) {
            return null;
        }
        final var chars = new char[length];
        for (var i = 0; i < length; i++) {
            chars[i] = buffer.getChar();
        }
        return new String(chars);
    }

    /**
     * Reads the coordinates of a 2D point.
     *
     * @param buffer buffer to read from.
     * @return the point, which can be null.
     * @throws ReconstructionStorageException if serialized coordinates cannot be read.
     */
    private static Point2D getPoint2D(final ByteBuffer buffer) {
        return switch (buffer.get()) {
            case INHOMOGENEOUS -> new InhomogeneousPoint2D(buffer.getDouble(), buffer.getDouble());
            case HOMOGENEOUS -> new HomogeneousPoint2D(buffer.getDouble(), buffer.getDouble(), buffer.getDouble());
            default -> getSerialized(buffer, Point2D.class);
        };
    }

    /**
     * Reads the coordinates of a 3D point.
     *
     * @param buffer buffer to read from.
     * @return the point, which can be null.
     * @throws ReconstructionStorageException if serialized coordinates cannot be read.
     */
    private static Point3D getPoint3D(final ByteBuffer buffer) {
        return switch (buffer.get()) {
            case INHOMOGENEOUS -> new InhomogeneousPoint3D(buffer.getDouble(), buffer.getDouble(),
                    buffer.getDouble());
            case HOMOGENEOUS -> new HomogeneousPoint3D(buffer.getDouble(), buffer.getDouble(), buffer.getDouble(),
                    buffer.getDouble());
            default -> getSerialized(buffer, Point3D.class);
        };
    }

    /**
     * Reads an object written with Java serialization, preceded by its length.
     *
     * @param buffer buffer to read from.
     * @param type   expected type of the object.
     * @param <T>    expected type of the object.
     * @return the object, which can be null.
     * @throws ReconstructionStorageException if the object cannot be read.
     */
    private static <T> T getSerialized(final ByteBuffer buffer, final Class<T> type) {
        final var length = buffer.getInt();
        final var offset = buffer.position();
        buffer.position(offset + length);
        return deserialize(buffer.array(), offset, length, type);
    }

    /**
     * Reads a covariance.
     *
     * @param buffer buffer to read from.
     * @return the covariance, which can be null.
     * @throws ReconstructionStorageException if the size of the covariance is not valid.
     */
    private static Matrix getMatrix(final ByteBuffer buffer) {
        if (buffer.get() == 0) {
            return null;
        }
        final var rows = buffer.getInt();
        final var columns = buffer.getInt();
        try {
            final var matrix = new Matrix(rows, columns);
            final var values = matrix.getBuffer();
            for (var i = 0; i < values.length; i++) {
                values[i] = buffer.getDouble();
            }
            return matrix;
        } catch (final WrongSizeException e) {
            throw new ReconstructionStorageException(e);
        }
    }

    /**
     * Converts an object to bytes with Java serialization.
     *
     * @param object object, which can be null.
     * @return the bytes of the object.
     * @throws ReconstructionStorageException if the object cannot be serialized.
     */
    private static byte[] serialize(final Object object) {
        try (var bytes = new ByteArrayOutputStream();
             var output = new ObjectOutputStream(bytes)) {
            output.writeObject(object);
            output.flush();
            return bytes.toByteArray();
        } catch (final IOException e) {
            throw new ReconstructionStorageException("data cannot be serialized", e);
        }
    }

    /**
     * Converts bytes written with Java serialization back to an object.
     *
     * @param data   array containing the bytes.
     * @param offset position of the first byte.
     * @param length number of bytes.
     * @param type   expected type of the object.
     * @param <T>    expected type of the object.
     * @return the object, which can be null.
     * @throws ReconstructionStorageException if the object cannot be read or is of another type.
     */
    private static <T> T deserialize(final byte[] data, final int offset, final int length, final Class<T> type) {
        try (var input = new ContextObjectInputStream(new ByteArrayInputStream(data, offset, length))) {
            return type.cast(input.readObject());
        } catch (final IOException | ClassNotFoundException | ClassCastException e) {
            throw new ReconstructionStorageException("data cannot be deserialized", e);
        }
    }

    /**
     * Object input stream that also searches classes with the context class loader of the current thread, since the
     * classes of the color data belong to the caller and might not be visible to the loader of this library.
     */
    private static final class ContextObjectInputStream extends ObjectInputStream {

        /**
         * Constructor.
         *
         * @param input stream to read from.
         * @throws IOException if the header of the stream cannot be read.
         */
        private ContextObjectInputStream(final InputStream input) throws IOException {
            super(input);
        }

        @Override
        protected Class<?> resolveClass(final ObjectStreamClass desc) throws IOException, ClassNotFoundException {
            try {
                return super.resolveClass(desc);
            } catch (final ClassNotFoundException e) {
                return Class.forName(desc.getName(), false, Thread.currentThread().getContextClassLoader());
            }
        }
    }
}
