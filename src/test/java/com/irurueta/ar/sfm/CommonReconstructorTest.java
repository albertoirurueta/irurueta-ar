/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;
import static org.mockito.Mockito.withSettings;

/**
 * Tests for {@link CommonReconstructor}.
 */
class CommonReconstructorTest {

    /**
     * Value returned by a mocked listener call.
     */
    private static final String VALUE = "value";

    /**
     * Scale that is valid.
     */
    private static final double VALID_SCALE = 2.0;

    /**
     * Instance under test.
     */
    private CommonReconstructor<Object, Object> reconstructor;

    /**
     * Creates the instance under test.
     */
    @BeforeEach
    @SuppressWarnings("unchecked")
    void setUp() {
        reconstructor = (CommonReconstructor<Object, Object>) mock(CommonReconstructor.class,
                withSettings().useConstructor(new Object(), new Object()).defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Nothing is known before a failure.
     */
    @Test
    void getFailureReason_whenNotFailed_returnsNull() {
        assertNoFailure();
    }

    /**
     * Resetting the state forgets the failure and the exception of the listener.
     */
    @Test
    void resetState_whenFailed_clearsFailure() {
        final var exception = new IllegalStateException();
        failListener(exception);
        reconstructor.setFailure(exception, ReconstructionFailureReason.OTHER);
        reconstructor.failed = true;

        reconstructor.resetState();

        assertFalse(reconstructor.hasFailed());
        assertNoFailure();
        reconstructor.setFailure(exception, ReconstructionFailureReason.OTHER);
        assertEquals(ReconstructionFailureReason.OTHER, reconstructor.getFailureReason());
    }

    /**
     * The listener is called.
     */
    @Test
    void notifyListener_whenListenerSucceeds_callsIt() {
        final var call = mock(Runnable.class);

        reconstructor.notifyListener(call);

        verify(call).run();
    }

    /**
     * An exception of the listener is rethrown and told apart afterwards.
     */
    @Test
    void notifyListener_whenListenerThrows_rethrowsAndRemembersException() {
        final var exception = new IllegalStateException();

        failListener(exception);
        reconstructor.setFailure(exception, ReconstructionFailureReason.OTHER);

        assertEquals(ReconstructionFailureReason.LISTENER_EXCEPTION, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
    }

    /**
     * The value given by the listener is returned.
     */
    @Test
    @SuppressWarnings("unchecked")
    void requestListener_whenListenerSucceeds_returnsValue() {
        final var call = (Supplier<String>) mock(Supplier.class);
        when(call.get()).thenReturn(VALUE);

        assertEquals(VALUE, reconstructor.requestListener(call));
    }

    /**
     * An exception of a listener method returning a value is rethrown and told apart afterwards.
     */
    @Test
    void requestListener_whenListenerThrows_rethrowsAndRemembersException() {
        final var exception = new IllegalStateException();

        assertSame(exception, assertThrows(IllegalStateException.class, () -> reconstructor.requestListener(() -> {
            throw exception;
        })));
        reconstructor.setFailure(exception, ReconstructionFailureReason.OTHER);

        assertEquals(ReconstructionFailureReason.LISTENER_EXCEPTION, reconstructor.getFailureReason());
    }

    /**
     * The given reason and cause are kept.
     */
    @Test
    void setFailure_whenRuntimeCause_keepsReasonAndCause() {
        final var exception = new IllegalStateException();

        reconstructor.setFailure(ReconstructionFailureReason.LIMIT_REACHED, exception);

        assertEquals(ReconstructionFailureReason.LIMIT_REACHED, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
    }

    /**
     * A checked cause is wrapped.
     */
    @Test
    void setFailure_whenCheckedCause_wrapsIt() {
        final var exception = new Exception();

        reconstructor.setFailure(ReconstructionFailureReason.OTHER, exception);

        assertInstanceOf(ReconstructionStepException.class, reconstructor.getFailureCause());
        assertSame(exception, reconstructor.getFailureCause().getCause());
    }

    /**
     * The failure of the storage of the re-constructor is a storage failure, also when it goes through the listener.
     */
    @Test
    void setFailure_whenStorageFailureGoesThroughListener_givesStorageReason() {
        final var exception = new IllegalStateException();
        when(reconstructor.getStorageFailure()).thenReturn(exception);
        failListener(exception);

        reconstructor.setFailure(exception, ReconstructionFailureReason.OTHER);

        assertEquals(ReconstructionFailureReason.STORAGE_EXCEPTION, reconstructor.getFailureReason());
    }

    /**
     * Any other storage exception is a storage failure.
     */
    @Test
    void setFailure_whenStorageException_givesStorageReason() {
        reconstructor.setFailure(new ReconstructionStorageException("failure"), ReconstructionFailureReason.OTHER);

        assertEquals(ReconstructionFailureReason.STORAGE_EXCEPTION, reconstructor.getFailureReason());
    }

    /**
     * A storage exception thrown by the listener is a listener failure.
     */
    @Test
    void setFailure_whenListenerThrowsStorageException_givesListenerReason() {
        final var exception = new ReconstructionStorageException("failure");
        failListener(exception);

        reconstructor.setFailure(exception, ReconstructionFailureReason.OTHER);

        assertEquals(ReconstructionFailureReason.LISTENER_EXCEPTION, reconstructor.getFailureReason());
    }

    /**
     * Other exceptions get the default reason.
     */
    @Test
    void setFailure_whenOtherException_givesDefaultReason() {
        reconstructor.setFailure(new IllegalStateException(), ReconstructionFailureReason.POST_PROCESSING_FAILED);

        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
    }

    /**
     * There is no storage failure unless a re-constructor overrides it.
     */
    @Test
    void getStorageFailure_whenNotOverridden_returnsNull() {
        assertNull(reconstructor.getStorageFailure());
    }

    /**
     * A successful post-processing sets no failure.
     */
    @Test
    void runPostProcessing_whenStepSucceeds_returnsTrueWithoutFailure() {
        assertTrue(reconstructor.runPostProcessing(() -> true));

        assertNoFailure();
    }

    /**
     * A step that fails without a reason gets the one of post-processing.
     */
    @Test
    void runPostProcessing_whenStepFails_setsPostProcessingFailed() {
        assertFalse(reconstructor.runPostProcessing(() -> false));

        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
        assertNull(reconstructor.getFailureCause());
    }

    /**
     * The reason set by a step that fails is kept.
     */
    @Test
    void runPostProcessing_whenStepSetsReason_keepsIt() {
        final BooleanSupplier step = () -> {
            reconstructor.setFailure(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, null);
            return false;
        };

        assertFalse(reconstructor.runPostProcessing(step));

        assertEquals(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, reconstructor.getFailureReason());
    }

    /**
     * A step that throws fails with its exception.
     */
    @Test
    void runPostProcessing_whenStepThrows_returnsFalseWithCause() {
        final var exception = new IllegalStateException();

        assertFalse(reconstructor.runPostProcessing(() -> {
            throw exception;
        }));

        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
    }

    /**
     * A finite positive scale is not the reason of a failure.
     */
    @Test
    void getScaleFailureReason_whenValidScale_returnsPostProcessingFailed() {
        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED,
                CommonReconstructor.getScaleFailureReason(VALID_SCALE));
    }

    /**
     * A scale that is not a finite positive number is invalid.
     *
     * @param scale invalid scale.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void getScaleFailureReason_whenInvalidScale_returnsInvalidScaleOrBaseline(final double scale) {
        assertEquals(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE,
                CommonReconstructor.getScaleFailureReason(scale));
    }

    /**
     * Makes a call to the listener throw an exception.
     *
     * @param exception exception thrown by the listener.
     */
    private void failListener(final RuntimeException exception) {
        assertSame(exception, assertThrows(RuntimeException.class, () -> reconstructor.notifyListener(() -> {
            throw exception;
        })));
    }

    /**
     * Asserts that no failure is known.
     */
    private void assertNoFailure() {
        assertAll(() -> assertNull(reconstructor.getFailureReason()),
                () -> assertNull(reconstructor.getFailureCause()));
    }
}
