/*
recast4j copyright (c) 2021 Piotr Piastucki piotr@recast4j.org

This software is provided 'as-is', without any express or implied
warranty.  In no event will the authors be held liable for any damages
arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:
1. The origin of this software must not be misrepresented; you must not
 claim that you wrote the original software. If you use this software
 in a product, an acknowledgment in the product documentation would be
 appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be
 misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

package org.recast4j.dynamic;

import java.util.Optional;
import java.util.function.BiFunction;

import org.recast4j.recast.Heightfield;
import org.recast4j.recast.Span;

/**
 * Voxel raycast based on the algorithm described in
 *
 * "A Fast Voxel Traversal Algorithm for Ray Tracing" by John Amanatides and Andrew Woo
 */
public class VoxelQuery {

    private final float[] origin;
    private final float tileWidth;
    private final float tileDepth;
    private final BiFunction<Integer, Integer, Optional<Heightfield>> heightfieldProvider;

    public VoxelQuery(float[] origin, float tileWidth, float tileDepth,
            BiFunction<Integer, Integer, Optional<Heightfield>> heightfieldProvider) {
        this.origin = origin;
        this.tileWidth = tileWidth;
        this.tileDepth = tileDepth;
        this.heightfieldProvider = heightfieldProvider;
    }

    /**
     * Perform raycast using voxels heightfields.
     *
     * @return Optional with hit parameter (t) or empty if no hit found
     */
    public Optional<Float> raycast(float[] start, float[] end) {
        return traverseTiles(start, end);
    }

    private class GridStepper {
        int sx, sz, ex, ez;
        int stepX, stepZ;
        double tMaxX, tMaxZ;
        double tDeltaX, tDeltaZ;
        double tMax;
        double t;

        GridStepper(float[] start, float[] end, double tMin, double tMax, float[] origin, float voxelWidth, float voxelDepth) {
            double tx = end[0] - start[0];
            double tz = end[2] - start[2];

            double originToEntryX = start[0] + tMin * tx - origin[0];
            double originToEntryZ = start[2] + tMin * tz - origin[2];
            double originToExitX = start[0] + tMax * tx - origin[0];
            double originToExitZ = start[2] + tMax * tz - origin[2];

            sx = (int) Math.floor(originToEntryX / voxelWidth);
            sz = (int) Math.floor(originToEntryZ / voxelDepth);
            ex = (int) Math.floor(originToExitX / voxelWidth);
            ez = (int) Math.floor(originToExitZ / voxelDepth);
            stepX = (int) Math.signum(ex - sx);
            stepZ = (int) Math.signum(ez - sz);

            double relativeX = originToEntryX % voxelWidth;
            if (relativeX < 0) {
                relativeX += voxelWidth;
            }
            double relativeZ = originToEntryZ % voxelDepth;
            if (relativeZ < 0) {
                relativeZ += voxelDepth;
            }
            double nextBoundaryX = tx < 0 ? relativeX : voxelWidth - relativeX;
            double nextBoundaryZ = tz < 0 ? relativeZ : voxelDepth - relativeZ;
            tx = Math.abs(tx);
            tz = Math.abs(tz);
            t = tMin;
            this.tMax = tMax;
            tMaxX = tx == 0 ? tMax : (float) Math.min(tMax, tMin + nextBoundaryX / tx);
            tMaxZ = tz == 0 ? tMax : (float) Math.min(tMax, tMin + nextBoundaryZ / tz);
            tDeltaX = tx == 0 ? Float.POSITIVE_INFINITY : (float) (voxelWidth / tx);
            tDeltaZ = tz == 0 ? Float.POSITIVE_INFINITY : (float) (voxelDepth / tz);
        }

        boolean step() {
            if (sx == ex && sz == ez) {
                return false;
            }
            if (sz == ez || (sx != ex && tMaxX < tMaxZ)) {
                t = tMaxX;
                tMaxX = Math.min(tMax, tMaxX + tDeltaX);
                sx += stepX;
            } else {
                t = tMaxZ;
                tMaxZ = Math.min(tMax, tMaxZ + tDeltaZ);
                sz += stepZ;
            }
            return true;
        }

        /**
         * Clamp the entry cell to the heightfield's interior bounds. The tile walk and the heightfield cell walk use
         * different origins (the query origin vs. the heightfield's {@code bmin}), which can round differently for a
         * point on a tile edge. When the entry cell lands in a border cell (or one cell outside the heightfield when
         * there is no border) because of that rounding, move to the interior edge cell and advance {@code t} to the
         * time the ray enters it. A ray parallel to the edge stays on it, so it is clamped without advancing {@code t};
         * a ray moving away from the heightfield is left out of range and skipped.
         */
        void clampEntry(int width, int height, int border) {
            clampX(width, border);
            clampZ(height, border);
        }

        private void clampX(int width, int border) {
            if ((sx < border && stepX >= 0 || (sx >= width - border && stepX <= 0))) {
                sx = Math.max(border, Math.min(width - border - 1, sx));
                if (stepX == 0) {
                    // Ray parallel to the edge: stay on the edge cell without advancing t.
                    ex = sx;
                } else if (tMaxX < tMax) {
                    t = Math.max(t, tMaxX);
                    tMaxX = Math.min(tMax, tMaxX + tDeltaX);
                }
            }
        }

        private void clampZ(int height, int border) {
            if ((sz < border && stepZ >= 0 || (sz >= height - border && stepZ <= 0))) {
                sz = Math.max(border, Math.min(height - border - 1, sz));
                if (stepZ == 0) {
                    // Ray parallel to the edge: stay on the edge cell without advancing t.
                    ez = sz;
                } else if (tMaxZ < tMax) {
                    t = Math.max(t, tMaxZ);
                    tMaxZ = Math.min(tMax, tMaxZ + tDeltaZ);
                }
            }
        }
    }

    private Optional<Float> traverseTiles(float[] start, float[] end) {
        var stepper = new GridStepper(start, end, 0, 1, origin, tileWidth, tileDepth);
        while (true) {
            Optional<Float> hit = traversHeightfield(stepper.sx, stepper.sz, start, end, stepper.t,
                    Math.min(stepper.tMaxX, stepper.tMaxZ));
            if (hit.isPresent()) {
                return hit;
            }
            if (!stepper.step()) {
                break;
            }
        }
        return Optional.empty();
    }

    private Optional<Float> traversHeightfield(int x, int z, float[] start, float[] end, double tMin, double tMax) {
        Optional<Heightfield> ohf = heightfieldProvider.apply(x, z);
        if (ohf.isPresent()) {
            Heightfield hf = ohf.get();
            float ty = end[1] - start[1];

            var stepper = new GridStepper(start, end, tMin, tMax, hf.bmin, hf.cs, hf.cs);
            int border = hf.borderSize;
            stepper.clampEntry(hf.width, hf.height, border);
            while (true) {
                double tNext = Math.min(stepper.tMaxX, stepper.tMaxZ);
                // A zero-length range means the ray only touches the cell at a single point (e.g. a ray starting on a
                // cell edge and moving away from the cell, or a border cell at a tile boundary where the tile crossing
                // time rounded just below the true boundary). Testing it would turn the per-cell span containment into
                // a point test, so skip it.
                if (stepper.t < tNext && stepper.sx >= border && stepper.sx < hf.width - border && stepper.sz >= border
                        && stepper.sz < hf.height - border) {
                    double y1 = start[1] + ty * stepper.t - hf.bmin[1];
                    double y2 = start[1] + ty * tNext - hf.bmin[1];
                    double ymin = Math.min(y1, y2) / hf.ch;
                    double ymax = Math.max(y1, y2) / hf.ch;
                    Span span = hf.spans[stepper.sx + stepper.sz * hf.width];
                    while (span != null) {
                        if (span.smin <= ymin && span.smax >= ymax) {
                            return Optional.of((float)stepper.t);
                        }
                        span = span.next;
                    }
                }
                if (!stepper.step()) {
                    break;
                }
            }
        }
        return Optional.empty();
    }
}