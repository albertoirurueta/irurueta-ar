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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.util.ArrayList;
import java.util.List;

/**
 * Point seen by several cameras, used to check that the triangulators use the equations of every view.
 */
final class TriangulationScene {

    /**
     * Number of views of the scene.
     */
    static final int VIEWS = 3;

    /**
     * Displacement, in pixels, applied to the vertical coordinate of a sample.
     */
    static final double DISPLACEMENT = 5.0;

    /**
     * Displacement, in pixels, applied to a sample that must be ignored.
     */
    static final double LARGE_DISPLACEMENT = 100.0;

    /**
     * Minimum distance that a displaced sample must move the triangulated point.
     */
    static final double MINIMUM_CHANGE = 1e-4;

    /**
     * Maximum distance between a point triangulated from exact samples and the true one.
     */
    static final double EXACT_ERROR = 1e-6;

    /**
     * Scene that gives the cameras and the point.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().views(VIEWS).build();

    /**
     * Constructor.
     */
    private TriangulationScene() {
    }

    /**
     * Gets copies of the cameras of the scene, since triangulators normalize them.
     *
     * @return normalized cameras.
     */
    static List<PinholeCamera> cameras() {
        final var result = new ArrayList<PinholeCamera>();
        for (final var camera : SCENE.getTrueCameras()) {
            final var copy = camera.copy();
            copy.normalize();
            result.add(copy);
        }
        return result;
    }

    /**
     * Gets the point that is triangulated.
     *
     * @return the first point of the scene.
     */
    static Point3D truePoint() {
        return SCENE.getTruePoints().getFirst();
    }

    /**
     * Projects the point on every view.
     *
     * @return exact sample of each view, in a new modifiable list.
     */
    static List<Point2D> exactSamples() {
        final var result = new ArrayList<Point2D>();
        for (final var camera : cameras()) {
            final var projection = camera.project(truePoint());
            result.add(new InhomogeneousPoint2D(projection.getInhomX(), projection.getInhomY()));
        }
        return result;
    }

    /**
     * Displaces the vertical coordinate of the sample of a view.
     *
     * @param samples      sample of each view.
     * @param view         position of the view.
     * @param displacement displacement in pixels.
     */
    static void displace(final List<Point2D> samples, final int view, final double displacement) {
        final var sample = samples.get(view);
        samples.set(view, new InhomogeneousPoint2D(sample.getInhomX(), sample.getInhomY() + displacement));
    }
}
