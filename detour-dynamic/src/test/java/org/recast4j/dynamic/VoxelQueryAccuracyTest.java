package org.recast4j.dynamic;

import static org.assertj.core.api.Assertions.assertThat;

import java.util.Optional;
import java.util.function.BiFunction;

import org.junit.jupiter.api.Test;
import org.recast4j.recast.Heightfield;
import org.recast4j.recast.Span;

/**
 * Demonstrates that {@link VoxelQuery} is less accurate when using float instead of double.
 * Over tens of cells the accumulated rounding error reaches ~2e-7 for the float implementation in the
 * ray parameter, which is enough to flip the x/z crossing order at a cell corner.
 *
 * <p>The world parameters match the real {@code test_tiles.voxels} data: origin (-100, 0, -100), 0.25 m cells, 20 m
 * tiles, border 5, cell height 0.001 m, heightfield height 5000.
 */
public class VoxelQueryAccuracyTest {

    static final float[] ORIGIN = { -100, 0, -100 };
    static final float CS = 0.25f;
    static final int CELLS = 80;
    static final float TW = CELLS * CS;
    static final int TILES = 10;
    static final float CH = 0.001f;
    static final int HF_HEIGHT = 5000;
    static final int BORDER = 5;

    static class World implements BiFunction<Integer, Integer, Optional<Heightfield>> {
        final Heightfield[][] grid = new Heightfield[TILES][TILES];

        World(int... solidCells) {
            for (int tx = 0; tx < TILES; tx++) {
                for (int tz = 0; tz < TILES; tz++) {
                    int w = CELLS + 2 * BORDER;
                    float[] bmin = { ORIGIN[0] + tx * TW - BORDER * CS, ORIGIN[1], ORIGIN[2] + tz * TW - BORDER * CS };
                    float[] bmax = { bmin[0] + w * CS, ORIGIN[1] + HF_HEIGHT * CH, bmin[2] + w * CS };
                    grid[tx][tz] = new Heightfield(w, w, bmin, bmax, CS, CH, BORDER);
                }
            }
            for (int i = 0; i < solidCells.length; i += 2) {
                setSolid(solidCells[i], solidCells[i + 1]);
            }
        }

        private void setSolid(int gx, int gz) {
            int tx = gx / CELLS, tz = gz / CELLS;
            int cx = gx % CELLS + BORDER, cz = gz % CELLS + BORDER;
            for (int dx = -1; dx <= 1; dx++) {
                for (int dz = -1; dz <= 1; dz++) {
                    int nx = tx + dx, nz = tz + dz;
                    if (nx < 0 || nx >= TILES || nz < 0 || nz >= TILES) {
                        continue;
                    }
                    Heightfield hf = grid[nx][nz];
                    int hx = gx - nx * CELLS + BORDER;
                    int hz = gz - nz * CELLS + BORDER;
                    if (hx < 0 || hx >= hf.width || hz < 0 || hz >= hf.height) {
                        continue;
                    }
                    Span span = new Span();
                    span.smin = 0;
                    span.smax = HF_HEIGHT;
                    span.area = 63;
                    hf.spans[hx + hz * hf.width] = span;
                }
            }
        }

        @Override
        public Optional<Heightfield> apply(Integer x, Integer z) {
            if (x < 0 || x >= TILES || z < 0 || z >= TILES) {
                return Optional.empty();
            }
            return Optional.of(grid[x][z]);
        }
    }

    /**
     * False positive: the ray passes the corner (x=9.5, z=15.0) of the solid cell 20 microns outside the cell.
     * The true crossing times are t(x=9.5) = 0.2449706839 and t(z=15.0) = 0.2449704032, so the ray crosses z=15.0
     * first and never enters the cell. VoxelQuery's accumulated float times are tMaxX = 0.244970515 and
     * tMaxZ = 0.244970605, which is the wrong order, so it steps into the solid cell and reports a hit.
     */
    @Test
    public void voxelQueryReportsFalseHitAtCellCorner() {
        World world = new World(437, 459);
        VoxelQuery q = new VoxelQuery(ORIGIN, TW, TW, world);
        float[] start = { 26.820312f, 1.328337f, -1.8330002f };
        float[] end = { -43.8833f, 1.3028499f, 66.881424f };

        // assertThat(q1.raycast(start, end)).isPresent(); // float
        assertThat(q.raycast(start, end)).isEmpty();
    }

    /**
     * Missed cell / wrong t: the ray clips the corner of the solid cell (x=[8.25, 8.5], z=[14.75, 15.0]) for
     * 3.7e-8 in t. The true crossing times are t(z=15.0) = 0.325008174 and t(x=8.5) = 0.325008211, so the ray enters
     * the cell at 0.325008174. VoxelQuery's accumulated float times are tMaxX = 0.325008392 and tMaxZ = 0.325008422,
     * which is the wrong order, so it skips the cell and reports the next solid cell at 0.38283065.
     */
    @Test
    public void voxelQuerySkipsCellClippedAtCorner() {
        World world = new World(433, 459, 401, 427);
        VoxelQuery q = new VoxelQuery(ORIGIN, TW, TW, world);
        float[] start = { 51.827454f, 1.3732604f, 59.966904f };
        float[] end = { -82.25363f, 2.9945765f, -78.38932f };

        // assertThat(q1.raycast(start, end)).hasValue(0.38283065f); // float
        assertThat(q.raycast(start, end)).hasValue(0.32500815f);
    }
}
