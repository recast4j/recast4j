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

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;

import java.time.Duration;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;
import java.util.Random;
import java.util.function.BiFunction;

import org.assertj.core.data.Offset;
import org.junit.jupiter.api.Test;
import org.recast4j.recast.Heightfield;
import org.recast4j.recast.Span;

/**
 * Fuzz tests for {@link VoxelQuery}.
 *
 * <p>Every ray is cast against a world that contains exactly one solid cell. Because only a single cell is solid, the
 * expected result can be computed independently with a plain 2D slab intersection instead of a second voxel walk, so
 * these tests compare the implementation against a reference rather than against itself.
 *
 * <p>Half of the rays get the solid cell placed under the middle of the ray (a hit is guaranteed, which exercises the
 * reported {@code t}), the other half get it placed at an unrelated position (usually a miss, which exercises false
 * positives).
 *
 * <p>Rays that only graze a cell are skipped: when the ray touches a cell in a single point the entry and exit
 * parameters coincide and either answer is defensible.
 */
public class VoxelQuery2FuzzTest {

    private static final int RAYS = 200_000;

    private static final float[] ORIGIN = { -512, 0, -512 };
    private static final float TILE_SIZE = 32;
    private static final float CELL_SIZE = 0.5f;
    private static final int CELLS_PER_TILE = (int) (TILE_SIZE / CELL_SIZE);
    private static final float CH = 0.1f;
    private static final int HF_HEIGHT = 100;

    private static final float WORLD_MIN = -64;
    private static final float WORLD_MAX = 64;
    private static final float Y_MIN = 1;
    private static final float Y_MAX = 9;

    /** Rays that only graze a cell are ambiguous, so they are not compared. */
    private static final double GRAZING_EPSILON = 1e-5;
    /** A ray that misses the cell by less than this is treated as a graze and not compared. */
    private static final double AMBIGUITY_EPSILON = 1e-4;
    /** Tolerance on the reported hit parameter. */
    private static final float T_EPSILON = 1e-4f;

    private final SingleCellWorld world = new SingleCellWorld();
    private final VoxelQuery2 query = new VoxelQuery2(ORIGIN, TILE_SIZE, TILE_SIZE, world);

    /**
     * 1,000,000 rays with uniformly random start and end points.
     */
    @Test
    public void randomRays() {
        assertTimeoutPreemptively(Duration.ofMinutes(5), () -> {
            Random random = new Random(1);
            for (int i = 0; i < RAYS; i++) {
                float[] start = randomPoint(random);
                float[] end = randomPoint(random);
                if (isDegenerate(start, end)) {
                    continue;
                }
                verify(random, start, end, "random", i);
            }
        });
    }

    /**
     * 1,000,000 rays that share an exact x or an exact z coordinate, so one of the two direction components is
     * exactly zero.
     */
    @Test
    public void axisAlignedRays() {
        assertTimeoutPreemptively(Duration.ofMinutes(5), () -> {
            Random random = new Random(2);
            for (int i = 0; i < RAYS; i++) {
                float[] start = new float[3];
                float[] end = new float[3];
                if (random.nextBoolean()) {
                    float x = randomCoord(random);
                    if (isOnCellBoundary(x, ORIGIN[0])) {
                        // The ray would run along a cell boundary, where the owning cell is decided by rounding.
                        continue;
                    }
                    start[0] = x;
                    end[0] = x;
                    start[2] = randomCoord(random);
                    end[2] = randomCoord(random);
                } else {
                    float z = randomCoord(random);
                    if (isOnCellBoundary(z, ORIGIN[2])) {
                        continue;
                    }
                    start[2] = z;
                    end[2] = z;
                    start[0] = randomCoord(random);
                    end[0] = randomCoord(random);
                }
                start[1] = randomY(random);
                end[1] = randomY(random);
                if (isDegenerate(start, end)) {
                    continue;
                }
                verify(random, start, end, "axis-aligned", i);
            }
        });
    }

    /**
     * 1,000,000 rays whose endpoints sit exactly on a cell edge, or one float step above or below one. Both
     * coordinates always change, so the ray crosses the edges transversally instead of running along them.
     */
    @Test
    public void cellEdgeRays() {
        assertTimeoutPreemptively(Duration.ofMinutes(5), () -> {
            Random random = new Random(3);
            for (int i = 0; i < RAYS; i++) {
                float startX = edgeCoord(random);
                float endX = edgeCoord(random);
                if (startX == endX) {
                    continue;
                }
                float startZ = edgeCoord(random);
                float endZ = edgeCoord(random);
                if (startZ == endZ) {
                    continue;
                }
                float[] start = { startX, randomY(random), startZ };
                float[] end = { endX, randomY(random), endZ };
                verify(random, start, end, "cell-edge", i);
            }
        });
    }

    private void verify(Random random, float[] start, float[] end, String label, int iteration) {
        float solidX;
        float solidZ;
        if (random.nextBoolean()) {
            // Guarantee a hit by putting the solid cell under the middle of the ray.
            solidX = start[0] + 0.5f * (end[0] - start[0]);
            solidZ = start[2] + 0.5f * (end[2] - start[2]);
        } else {
            // Usually a miss by putting the solid cell somewhere unrelated.
            solidX = randomCoord(random);
            solidZ = randomCoord(random);
        }
        double[] cell = world.setSolidAt(solidX, solidZ);
        if (cell == null) {
            return;
        }
        String context = describe(label, iteration, start, end, cell);

        // Compare against a shrunk and an inflated copy of the cell. When the two disagree the ray only grazes the
        // cell boundary, and either answer is defensible, so the ray is not compared.
        double[] strict = referenceInterval(start, end, shrink(cell));
        double[] loose = referenceInterval(start, end, inflate(cell));
        boolean strictHit = strict[0] <= strict[1] && strict[1] >= 0 && strict[0] <= 1;
        boolean looseHit = loose[0] <= loose[1] && loose[1] >= 0 && loose[0] <= 1;
        if (strictHit != looseHit) {
            return;
        }
        if (!looseHit) {
            assertThat(query.raycast(start, end)).as(context).isEmpty();
            return;
        }
        // The expected parameter comes from the real cell, not from the shrunk one, otherwise the entry would be
        // shifted by AMBIGUITY_EPSILON / |direction|.
        double[] exact = referenceInterval(start, end, cell);
        double tEnter = Math.max(0, exact[0]);
        double tExit = Math.min(1, exact[1]);
        if (tExit - tEnter < GRAZING_EPSILON) {
            return;
        }
        Optional<Float> hit = query.raycast(start, end);
        assertThat(hit).as(context).isPresent();
        assertThat(hit.get()).as(context).isCloseTo((float) tEnter, Offset.offset(T_EPSILON));
    }

    private static double[] inflate(double[] cell) {
        return new double[] { cell[0] - AMBIGUITY_EPSILON, cell[1] + AMBIGUITY_EPSILON, cell[2] - AMBIGUITY_EPSILON,
                cell[3] + AMBIGUITY_EPSILON };
    }

    private static double[] shrink(double[] cell) {
        return new double[] { cell[0] + AMBIGUITY_EPSILON, cell[1] - AMBIGUITY_EPSILON, cell[2] + AMBIGUITY_EPSILON,
                cell[3] - AMBIGUITY_EPSILON };
    }

    /**
     * Reference implementation: 2D slab intersection of the ray with the cell rectangle. Returns the raw
     * {@code {tEnter, tExit}} parameters, which are not clamped to {@code [0, 1]} and may be inverted when the ray
     * misses the cell.
     */
    private static double[] referenceInterval(float[] start, float[] end, double[] cell) {
        double dx = (double) end[0] - start[0];
        double dz = (double) end[2] - start[2];
        double tEnter = Double.NEGATIVE_INFINITY;
        double tExit = Double.POSITIVE_INFINITY;
        if (dx == 0) {
            if (start[0] < cell[0] || start[0] > cell[1]) {
                return new double[] { 1, 0 };
            }
        } else {
            double a = (cell[0] - start[0]) / dx;
            double b = (cell[1] - start[0]) / dx;
            tEnter = Math.max(tEnter, Math.min(a, b));
            tExit = Math.min(tExit, Math.max(a, b));
        }
        if (dz == 0) {
            if (start[2] < cell[2] || start[2] > cell[3]) {
                return new double[] { 1, 0 };
            }
        } else {
            double a = (cell[2] - start[2]) / dz;
            double b = (cell[3] - start[2]) / dz;
            tEnter = Math.max(tEnter, Math.min(a, b));
            tExit = Math.min(tExit, Math.max(a, b));
        }
        return new double[] { tEnter, tExit };
    }

    private static String describe(String label, int iteration, float[] start, float[] end, double[] cell) {
        return String.format("%s ray #%d: start=%s end=%s solidCell=[%.9f,%.9f]x[%.9f,%.9f]", label, iteration,
                Arrays.toString(start), Arrays.toString(end), cell[0], cell[1], cell[2], cell[3]);
    }

    private static float[] randomPoint(Random random) {
        return new float[] { randomCoord(random), randomY(random), randomCoord(random) };
    }

    private static float randomCoord(Random random) {
        return WORLD_MIN + random.nextFloat() * (WORLD_MAX - WORLD_MIN);
    }

    private static float randomY(Random random) {
        return Y_MIN + random.nextFloat() * (Y_MAX - Y_MIN);
    }

    private static boolean isDegenerate(float[] start, float[] end) {
        return start[0] == end[0] && start[2] == end[2];
    }

    private static boolean isOnCellBoundary(float value, float origin) {
        double cells = ((double) value - origin) / CELL_SIZE;
        return Math.abs(cells - Math.rint(cells)) < 1e-6;
    }

    private static float edgeCoord(Random random) {
        int firstCell = (int) ((WORLD_MIN - ORIGIN[0]) / CELL_SIZE);
        int cellCount = (int) ((WORLD_MAX - WORLD_MIN) / CELL_SIZE);
        float edge = ORIGIN[0] + (firstCell + random.nextInt(cellCount)) * CELL_SIZE;
        switch (random.nextInt(3)) {
            case 0:
                return edge;
            case 1:
                return Math.nextUp(edge);
            default:
                return Math.nextDown(edge);
        }
    }

    /**
     * A world of empty heightfields in which at most one cell is solid at any time.
     */
    private static final class SingleCellWorld implements BiFunction<Integer, Integer, Optional<Heightfield>> {

        private final Map<Long, Heightfield> tiles = new HashMap<>();
        private Heightfield solidTile;
        private int solidIndex = -1;

        @Override
        public Optional<Heightfield> apply(Integer x, Integer z) {
            return Optional.ofNullable(tiles.get(key(x, z)));
        }

        /**
         * Makes the cell containing the given world position solid and returns its world rectangle as
         * {@code {minX, maxX, minZ, maxZ}}, or {@code null} when the position is outside the heightfield.
         */
        double[] setSolidAt(float worldX, float worldZ) {
            clearSolid();
            int tileX = (int) Math.floor((worldX - ORIGIN[0]) / TILE_SIZE);
            int tileZ = (int) Math.floor((worldZ - ORIGIN[2]) / TILE_SIZE);
            Heightfield hf = tiles.computeIfAbsent(key(tileX, tileZ), k -> newHeightfield(tileX, tileZ));
            int cx = (int) Math.floor((worldX - hf.bmin[0]) / CELL_SIZE);
            int cz = (int) Math.floor((worldZ - hf.bmin[2]) / CELL_SIZE);
            if (cx < 0 || cx >= hf.width || cz < 0 || cz >= hf.height) {
                return null;
            }
            Span span = new Span();
            span.smin = 0;
            span.smax = HF_HEIGHT;
            int index = cx + cz * hf.width;
            hf.spans[index] = span;
            solidTile = hf;
            solidIndex = index;
            return new double[] { hf.bmin[0] + cx * CELL_SIZE, hf.bmin[0] + (cx + 1) * CELL_SIZE,
                    hf.bmin[2] + cz * CELL_SIZE, hf.bmin[2] + (cz + 1) * CELL_SIZE };
        }

        private void clearSolid() {
            if (solidTile != null) {
                solidTile.spans[solidIndex] = null;
                solidTile = null;
                solidIndex = -1;
            }
        }

        private static long key(int x, int z) {
            return ((long) x << 32) ^ (z & 0xFFFFFFFFL);
        }

        private static Heightfield newHeightfield(int tileX, int tileZ) {
            float minX = ORIGIN[0] + tileX * TILE_SIZE;
            float minZ = ORIGIN[2] + tileZ * TILE_SIZE;
            return new Heightfield(CELLS_PER_TILE, CELLS_PER_TILE, new float[] { minX, 0, minZ },
                    new float[] { minX + TILE_SIZE, HF_HEIGHT * CH, minZ + TILE_SIZE }, CELL_SIZE, CH, 0);
        }
    }
}
