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
public class VoxelQuery2 {

    private final float[] origin;
    private final float tileWidth;
    private final float tileDepth;
    private final BiFunction<Integer, Integer, Optional<Heightfield>> heightfieldProvider;

    public VoxelQuery2(float[] origin, float tileWidth, float tileDepth,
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
        return traverseTiles(start, end).map(d -> d.floatValue());
    }

    private class GridStepper {
        int sx, sz, ex, ez;
        final int stepX, stepZ;
        double tMaxX, tMaxZ;
        double tMax;
        double t;
        private final double voxelWidth;
        private final double voxelDepth;
        private final double tx;
        private final double tz;
        private final double invTx;
        private final double invTz;
        private final int shiftX;
        private final int shiftZ;
        private final double originToStartX;
        private final double originToStartZ;

        GridStepper(float[] start, float[] end, double tMin, double tMax, float[] origin, float voxelWidth, float voxelDepth) {
            this.voxelWidth = voxelWidth;
            this.voxelDepth = voxelDepth;
            tx = end[0] - start[0];
            tz = end[2] - start[2];
            invTx = 1.0 / tx;
            invTz = 1.0 / tz;
            originToStartX = origin[0] - start[0];
            originToStartZ = origin[2] - start[2];

            sx = cellIndex(start[0] + tMin * tx, tx, origin[0], voxelWidth);
            sz = cellIndex(start[2] + tMin * tz, tz, origin[2], voxelDepth);
            ex = cellIndex(start[0] + tMax * tx, tx, origin[0], voxelWidth);
            ez = cellIndex(start[2] + tMax * tz, tz, origin[2], voxelDepth);
            stepX = (int) Math.signum(ex - sx);
            stepZ = (int) Math.signum(ez - sz);
            shiftX = stepX > 0 ? 1 : 0;
            shiftZ = stepZ > 0 ? 1 : 0;
            t = tMin;
            this.tMax = tMax;
            tMaxX = stepX == 0 ? tMax : crossingTime(originToStartX, invTx, sx + shiftX, stepX, voxelWidth);
            tMaxZ = stepZ == 0 ? tMax : crossingTime(originToStartZ, invTz, sz + shiftZ, stepZ, voxelDepth);
        }

        /**
         * Cell index of a point along one axis. A point that lies on a cell boundary (within the float precision of the
         * grid origin and the point) is assigned to the cell the ray is entering, so float rounding of the cell size or
         * grid origin cannot flip it to the cell being left. For a ray parallel to the boundary the cell on the
         * positive side is used.
         */
        private int cellIndex(double position, double direction, float gridOrigin, float cellSize) {
            double relative = (position - gridOrigin) / cellSize;
            double nearest = Math.rint(relative);
            double epsilon = (Math.ulp(gridOrigin) + Math.ulp((float) position)) / cellSize;
            if (Math.abs(relative - nearest) <= epsilon) {
                relative = direction < 0 ? nearest - 1 : nearest;
            }
            return (int) Math.floor(relative);
        }

        private double crossingTime(double originToStart, double invSpeed, int boundaryIndex, int step, double cellSize) {
            double boundary = Math.fma(boundaryIndex, cellSize, originToStart);
            return Math.min(tMax, boundary * invSpeed);
        }

        boolean step() {
            if (sx == ex && sz == ez) {
                return false;
            }
            if (sz == ez || (sx != ex && tMaxX < tMaxZ)) {
                t = tMaxX;
                sx += stepX;
                tMaxX = crossingTime(originToStartX, invTx, sx + shiftX, stepX, voxelWidth);
            } else {
                t = tMaxZ;
                sz += stepZ;
                tMaxZ = crossingTime(originToStartZ, invTz, sz + shiftZ, stepZ, voxelDepth);
            }
            return true;
        }

    }

    private Optional<Double> traverseTiles(float[] start, float[] end) {
        var stepper = new GridStepper(start, end, 0, 1, origin, tileWidth, tileDepth);
        while (true) {
            Optional<Double> hit = traversHeightfield(stepper.sx, stepper.sz, start, end, stepper.t,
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

    private Optional<Double> traversHeightfield(int x, int z, float[] start, float[] end, double tMin, double tMax) {
        Optional<Heightfield> ohf = heightfieldProvider.apply(x, z);
        if (ohf.isPresent()) {
            Heightfield hf = ohf.get();
            float ty = end[1] - start[1];
            var border = hf.borderSize;
            var stepper = new GridStepper(start, end, tMin, tMax, hf.bmin, hf.cs, hf.cs);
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
                            return Optional.of(stepper.t);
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