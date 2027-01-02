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

/**
 * Data that a closed reconstruction has in the storage of a sparse re-constructor.
 *
 * @param firstViewId  id of its first view.
 * @param endViewId    id following that of its last view.
 * @param firstPointId number of the id of its first point.
 * @param endPointId   number following that of the id of its last point.
 * @param scale        scale of the reconstruction.
 */
record ReconstructionRange(int firstViewId, int endViewId, long firstPointId, long endPointId, double scale) {

    /**
     * Checks that the ranges are not reversed.
     *
     * @throws IllegalArgumentException if any end is lower than its first id.
     */
    ReconstructionRange {
        if (endViewId < firstViewId) {
            throw new IllegalArgumentException("endViewId is lower than firstViewId");
        }
        if (endPointId < firstPointId) {
            throw new IllegalArgumentException("endPointId is lower than firstPointId");
        }
    }
}
