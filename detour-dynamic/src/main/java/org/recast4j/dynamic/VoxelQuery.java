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
        float tMaxX, tMaxZ;
        float tDeltaX, tDeltaZ;
        float tMax;
        float t;

        GridStepper(float[] start, float[] end, float tMin, float tMax, float[] origin, float voxelWidth, float voxelDepth) {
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

    private Optional<Float> traversHeightfield(int x, int z, float[] start, float[] end, float tMin, float tMax) {
        Optional<Heightfield> ohf = heightfieldProvider.apply(x, z);
        if (ohf.isPresent()) {
            Heightfield hf = ohf.get();
            float ty = end[1] - start[1];

            var stepper = new GridStepper(start, end, tMin, tMax, hf.bmin, hf.cs, hf.cs);
            while (true) {
                if (stepper.sx >= 0 && stepper.sx < hf.width && stepper.sz >= 0 && stepper.sz < hf.height) {
                    float y1 = start[1] + ty * stepper.t - hf.bmin[1];
                    float y2 = start[1] + ty * Math.min(stepper.tMaxX, stepper.tMaxZ) - hf.bmin[1];
                    float ymin = Math.min(y1, y2) / hf.ch;
                    float ymax = Math.max(y1, y2) / hf.ch;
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