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
 * Listener to be notified of the events of a {@link BundleAdjuster}.
 * <p>
 * All events are raised on the thread running the adjustment, while the adjuster is locked.
 */
public interface BundleAdjusterListener {

    /**
     * Called when an adjustment starts.
     *
     * @param adjuster adjuster raising this event.
     */
    void onAdjustStart(BundleAdjuster adjuster);

    /**
     * Called when an adjustment ends returning a result. It is not called if the adjustment fails or is cancelled.
     *
     * @param adjuster adjuster raising this event.
     */
    void onAdjustEnd(BundleAdjuster adjuster);

    /**
     * Called when the progress of an adjustment increases.
     *
     * @param adjuster adjuster raising this event.
     * @param progress progress of the adjustment, between 0.0 and 1.0.
     */
    void onAdjustProgressChange(BundleAdjuster adjuster, float progress);
}
