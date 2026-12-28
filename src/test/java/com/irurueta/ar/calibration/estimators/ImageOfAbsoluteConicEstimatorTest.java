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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.Transformation2D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for the factory methods of {@link ImageOfAbsoluteConicEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class ImageOfAbsoluteConicEstimatorTest {

    /**
     * Number of rows and columns of the covariance of a homography.
     */
    private static final int HOMOGRAPHY_COVARIANCE_SIZE = 9;

    /**
     * Listener assigned to the estimators under test.
     */
    @Mock
    private ImageOfAbsoluteConicEstimatorListener listener;

    /**
     * Checks the estimator created without arguments.
     */
    @Test
    void create_whenNoArguments_returnsDefaultEstimator() {
        final var estimator = ImageOfAbsoluteConicEstimator.create();
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ESTIMATOR_TYPE, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks the estimator created with a listener.
     */
    @Test
    void create_whenListener_returnsDefaultEstimatorWithListener() {
        final var estimator = ImageOfAbsoluteConicEstimator.create(listener);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ESTIMATOR_TYPE, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks the estimator created with homographies.
     */
    @Test
    void create_whenHomographies_returnsReadyEstimator() {
        final var homographies = createHomographies();

        final var estimator = ImageOfAbsoluteConicEstimator.create(homographies);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ESTIMATOR_TYPE, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
        final var emptyHomographies = new ArrayList<Transformation2D>();
    }

    /**
     * Checks that empty homographies are rejected.
     */
    @Test
    void create_whenEmptyHomographies_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class, () -> ImageOfAbsoluteConicEstimator.create(emptyHomographies));
    }

    /**
     * Checks the estimator created with homographies and a listener.
     */
    @Test
    void create_whenHomographiesAndListener_returnsReadyEstimatorWithListener() {
        final var homographies = createHomographies();

        final var estimator = ImageOfAbsoluteConicEstimator.create(homographies, listener);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ESTIMATOR_TYPE, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks that empty homographies are rejected.
     */
    @Test
    void create_whenEmptyHomographiesAndListener_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class,
                () -> ImageOfAbsoluteConicEstimator.create(emptyHomographies, listener));
    }

    /**
     * Checks the estimator created with the LMSE type.
     */
    @Test
    void create_whenLmseType_returnsLmseEstimator() {
        final var estimator = ImageOfAbsoluteConicEstimator.create(
                ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks the estimator created with the weighted type.
     */
    @Test
    void create_whenWeightedType_returnsWeightedEstimator() {
        final var estimator = ImageOfAbsoluteConicEstimator.create(
                ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(WeightedImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks the LMSE estimator created with a listener.
     */
    @Test
    void create_whenListenerAndLmseType_returnsLmseEstimatorWithListener() {
        final var estimator = ImageOfAbsoluteConicEstimator.create(listener,
                ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks the weighted estimator created with a listener.
     */
    @Test
    void create_whenListenerAndWeightedType_returnsWeightedEstimatorWithListener() {
        final var estimator = ImageOfAbsoluteConicEstimator.create(listener,
                ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(WeightedImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks the LMSE estimator created with homographies.
     */
    @Test
    void create_whenHomographiesAndLmseType_returnsReadyLmseEstimator() {
        final var homographies = createHomographies();

        final var estimator = ImageOfAbsoluteConicEstimator.create(homographies,
                ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks that empty homographies are rejected.
     */
    @Test
    void create_whenEmptyHomographiesAndLmseType_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class, () -> ImageOfAbsoluteConicEstimator.create(emptyHomographies,
                ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR));
    }

    /**
     * Checks the weighted estimator created with homographies.
     */
    @Test
    void create_whenHomographiesAndWeightedType_returnsReadyWeightedEstimator() {
        final var homographies = createHomographies();

        final var estimator = ImageOfAbsoluteConicEstimator.create(homographies,
                ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(WeightedImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks that empty homographies are rejected.
     */
    @Test
    void create_whenEmptyHomographiesAndWeightedType_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class, () -> ImageOfAbsoluteConicEstimator.create(emptyHomographies,
                ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR));
    }

    /**
     * Checks the LMSE estimator created with homographies and a listener.
     */
    @Test
    void create_whenHomographiesListenerAndLmseType_returnsReadyLmseEstimatorWithListener() {
        final var homographies = createHomographies();

        final var estimator = ImageOfAbsoluteConicEstimator.create(homographies, listener,
                ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(LMSEImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks that empty homographies are rejected.
     */
    @Test
    void create_whenEmptyHomographiesListenerAndLmseType_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class, () -> ImageOfAbsoluteConicEstimator.create(emptyHomographies,
                listener, ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR));
    }

    /**
     * Checks the weighted estimator created with homographies and a listener.
     */
    @Test
    void create_whenHomographiesListenerAndWeightedType_returnsReadyWeightedEstimatorWithListener() {
        final var homographies = createHomographies();

        final var estimator = ImageOfAbsoluteConicEstimator.create(homographies, listener,
                ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR);
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.getMinNumberOfRequiredHomographies() > 0);
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertInstanceOf(WeightedImageOfAbsoluteConicEstimator.class, estimator);
    }

    /**
     * Checks that empty homographies are rejected.
     */
    @Test
    void create_whenEmptyHomographiesListenerAndWeightedType_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class, () -> ImageOfAbsoluteConicEstimator.create(emptyHomographies,
                listener, ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR));
    }

    /**
     * Checks that estimators are created without covariances.
     */
    @Test
    void getCovariances_whenNotSet_returnsNull() {
        final var estimator = ImageOfAbsoluteConicEstimator.create();

        assertNull(estimator.getCovariances());
        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * Checks that provided covariances are kept, including null elements.
     */
    @Test
    void setCovariances_whenValid_updatesValue() throws Exception {
        final var estimator = ImageOfAbsoluteConicEstimator.create();
        final var covariances = Arrays.asList(
                new Matrix(HOMOGRAPHY_COVARIANCE_SIZE, HOMOGRAPHY_COVARIANCE_SIZE), null);

        estimator.setCovariances(covariances);

        assertSame(covariances, estimator.getCovariances());
    }

    /**
     * Creates the homographies used to instantiate ready estimators.
     *
     * @return a list of identity homographies.
     */
    private static List<Transformation2D> createHomographies() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());
        homographies.add(new ProjectiveTransformation2D());
        homographies.add(new ProjectiveTransformation2D());
        return homographies;
    }
}
