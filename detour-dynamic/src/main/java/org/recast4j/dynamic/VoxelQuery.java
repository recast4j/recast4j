/*
recast4j copyright (c) 2021-2026 Piotr Piastucki piotr@recast4j.org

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

        GridStepper(float[] start, float[] end, double tMin, double tMax, float[] origin, float voxelWidth, float voxelDepth,
                boolean tileWalk) {
            double tx = end[0] - start[0];
            double tz = end[2] - start[2];

            double originToEntryX = start[0] + tMin * tx - origin[0];
            double originToEntryZ = start[2] + tMin * tz - origin[2];

            sx = cellIndex(start[0] + tMin * tx, tx, origin[0], voxelWidth, false);
            sz = cellIndex(start[2] + tMin * tz, tz, origin[2], voxelDepth, false);
            ex = cellIndex(start[0] + tMax * tx, tx, origin[0], voxelWidth, tileWalk);
            ez = cellIndex(start[2] + tMax * tz, tz, origin[2], voxelDepth, tileWalk);
            stepX = (int) Math.signum(ex - sx);
            stepZ = (int) Math.signum(ez - sz);

            double relativeX = originToEntryX - sx * (double) voxelWidth;
            double relativeZ = originToEntryZ - sz * (double) voxelDepth;
            double nextBoundaryX = tx < 0 ? relativeX : voxelWidth - relativeX;
            double nextBoundaryZ = tz < 0 ? relativeZ : voxelDepth - relativeZ;
            tx = Math.abs(tx);
            tz = Math.abs(tz);
            t = tMin;
            this.tMax = tMax;
            tMaxX = tx == 0 ? tMax : Math.min(tMax, tMin + nextBoundaryX / tx);
            tMaxZ = tz == 0 ? tMax : Math.min(tMax, tMin + nextBoundaryZ / tz);
            tDeltaX = tx == 0 ? Float.POSITIVE_INFINITY : voxelWidth / tx;
            tDeltaZ = tz == 0 ? Float.POSITIVE_INFINITY : voxelDepth / tz;
        }

        /**
         * Cell index of a point along one axis. When {@code snapEpsilon} is set, a point on a cell boundary (or within
         * the float precision of the grid origin and the point) is assigned to the cell the ray is entering, so float
         * rounding of the cell size or grid origin cannot flip it to the cell being left, and the tile walk also
         * visits the tile on the other side of a boundary the ray ends within rounding distance of. For a ray parallel
         * to the boundary the cell on the positive side is used.
         */
        private int cellIndex(double position, double direction, float gridOrigin, float cellSize, boolean snapEpsilon) {
            double relative = (position - gridOrigin) / cellSize;
            if (snapEpsilon) {
                double nearest = Math.rint(relative);
                double epsilon = (Math.ulp(gridOrigin) + Math.ulp((float) position)) / cellSize;
                if (Math.abs(relative - nearest) <= epsilon) {
                    relative = direction < 0 ? nearest - 1 : nearest;
                }
            }
            return (int) Math.floor(relative);
        }

        /**
         * Clamp the entry cell to the heightfield's interior bounds. The heightfield walk starts at the time the ray
         * enters the interior, so the entry cell is already interior except for a ray running exactly along an
         * interior boundary: its cell index can round into the border cell, so it is clamped back to the interior edge
         * cell without advancing {@code t}.
         */
        void clampEntry(int width, int height, int border) {
            if (stepX == 0) {
                sx = Math.max(border, Math.min(width - border - 1, sx));
                ex = sx;
            }
            if (stepZ == 0) {
                sz = Math.max(border, Math.min(height - border - 1, sz));
                ez = sz;
            }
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

    }

    private Optional<Float> traverseTiles(float[] start, float[] end) {
        var stepper = new GridStepper(start, end, 0, 1, origin, tileWidth, tileDepth, true);
        while (true) {
            Optional<Float> hit = traversHeightfield(stepper.sx, stepper.sz, start, end);
            if (hit.isPresent()) {
                return hit;
            }
            if (!stepper.step()) {
                break;
            }
        }
        return Optional.empty();
    }

    private Optional<Float> traversHeightfield(int x, int z, float[] start, float[] end) {
        Optional<Heightfield> ohf = heightfieldProvider.apply(x, z);
        if (ohf.isPresent()) {
            Heightfield hf = ohf.get();
            float ty = end[1] - start[1];

            // The tile walk uses the query origin and tile size, while the heightfield cells are placed from the
            // heightfield's own float bmin. When the tile size is not exact in float the two disagree by a few
            // micrometres, so the heightfield's interior can extend past the nominal tile boundary. Test the
            // heightfield over the interval where the ray is actually inside its interior.
            double[] interval = heightfieldInterval(start, end, hf);
            if (interval == null) {
                return Optional.empty();
            }
            var stepper = new GridStepper(start, end, interval[0], interval[1], hf.bmin, hf.cs, hf.cs, false);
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

    /**
     * Returns the ray parameter interval where the ray is inside the heightfield's interior (the cells that are not
     * border cells), or {@code null} if the ray does not intersect the interior.
     */
    private double[] heightfieldInterval(float[] start, float[] end, Heightfield hf) {
        int border = hf.borderSize;
        double minX = hf.bmin[0] + border * (double) hf.cs;
        double maxX = hf.bmin[0] + (hf.width - border) * (double) hf.cs;
        double minZ = hf.bmin[2] + border * (double) hf.cs;
        double maxZ = hf.bmin[2] + (hf.height - border) * (double) hf.cs;
        double dx = end[0] - start[0];
        double dz = end[2] - start[2];
        double tMinX, tMaxX, tMinZ, tMaxZ;
        if (dx == 0) {
            if (start[0] < minX || start[0] > maxX) {
                return null;
            }
            tMinX = Double.NEGATIVE_INFINITY;
            tMaxX = Double.POSITIVE_INFINITY;
        } else {
            double t1 = (minX - start[0]) / dx;
            double t2 = (maxX - start[0]) / dx;
            tMinX = Math.min(t1, t2);
            tMaxX = Math.max(t1, t2);
        }
        if (dz == 0) {
            if (start[2] < minZ || start[2] > maxZ) {
                return null;
            }
            tMinZ = Double.NEGATIVE_INFINITY;
            tMaxZ = Double.POSITIVE_INFINITY;
        } else {
            double t1 = (minZ - start[2]) / dz;
            double t2 = (maxZ - start[2]) / dz;
            tMinZ = Math.min(t1, t2);
            tMaxZ = Math.max(t1, t2);
        }
        double tMin = Math.max(0, Math.max(tMinX, tMinZ));
        double tMax = Math.min(1, Math.min(tMaxX, tMaxZ));
        if (tMin >= tMax) {
            return null;
        }
        return new double[] { tMin, tMax };
    }
}