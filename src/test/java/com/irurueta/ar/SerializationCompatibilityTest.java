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
package com.irurueta.ar;

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import java.io.ObjectStreamClass;

import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * Tests that the serializable classes that became copyable keep the serialization version they had before, so that
 * objects serialized by earlier versions of the library can still be read.
 */
class SerializationCompatibilityTest {

    /**
     * Checks that a class keeps the serialization version that earlier versions of the library computed for it.
     *
     * @param className name of the class.
     * @param expected  serialization version of the class in earlier versions.
     * @throws ClassNotFoundException never.
     */
    @ParameterizedTest
    @CsvSource({
            "com.irurueta.ar.calibration.QRPattern2D, -3255882544702135263",
            "com.irurueta.ar.calibration.CirclesPattern2D, 2486333907476867166",
            "com.irurueta.ar.epipolar.FundamentalMatrix, -8122485870924516759",
            "com.irurueta.ar.epipolar.EssentialMatrix, 8303328603694701845",
            "com.irurueta.ar.sfm.PointColorData, -9215353403980405929",
            "com.irurueta.ar.sfm.Sample2D, 2404714206163262870",
            "com.irurueta.ar.sfm.MatchedSamples, 5357347608804301156",
            "com.irurueta.ar.sfm.EstimatedFundamentalMatrix, 3638803471151720071",
            "com.irurueta.ar.sfm.BundleAdjusterConfiguration, 6332780052689405287",
            "com.irurueta.ar.sfm.TemporaryFileReconstructionStorageConfiguration, -5368886576651245786",
            "com.irurueta.ar.sfm.CommonReconstructorConfiguration, -1209051401230342323",
            "com.irurueta.ar.sfm.InitialCamerasReconstructorConfiguration, 3094308435936388864",
            "com.irurueta.ar.sfm.BaseSparseReconstructorConfiguration, -6342708750518706796",
            "com.irurueta.ar.sfm.BaseTwoViewsSparseReconstructorConfiguration, 4223584169451773064",
            "com.irurueta.ar.sfm.BasePairedViewsSparseReconstructorConfiguration, 2900651770384625856",
            "com.irurueta.ar.sfm.SparseReconstructorConfiguration, -4011713423029593887",
            "com.irurueta.ar.sfm.TwoViewsSparseReconstructorConfiguration, -7238888637903895320",
            "com.irurueta.ar.sfm.PairedViewsSparseReconstructorConfiguration, 7662067265408590749",
            "com.irurueta.ar.sfm.KnownBaselineSparseReconstructorConfiguration, 727660525442103053",
            "com.irurueta.ar.sfm.KnownBaselineTwoViewsSparseReconstructorConfiguration, -2050001000750505441"
    })
    void serialVersionUID_whenClassWasSerializableBefore_keepsPreviousValue(
            final String className, final long expected) throws ClassNotFoundException {
        final var descriptor = ObjectStreamClass.lookup(Class.forName(className));

        assertEquals(expected, descriptor.getSerialVersionUID());
    }
}
