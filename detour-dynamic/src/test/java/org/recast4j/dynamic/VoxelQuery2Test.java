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
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import java.io.IOException;
import java.io.InputStream;
import java.time.Duration;
import java.util.Optional;
import java.util.Random;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.function.BiFunction;

import org.assertj.core.data.Offset;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.ArgumentCaptor;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;
import org.recast4j.dynamic.io.VoxelFile;
import org.recast4j.dynamic.io.VoxelFileReader;
import org.recast4j.recast.Heightfield;
import org.recast4j.recast.Span;

@ExtendWith(MockitoExtension.class)
public class VoxelQuery2Test {

    private static final int TILE_WIDTH = 100;
    private static final int TILE_DEPTH = 90;
    private static final float[] ORIGIN = new float[] { 50, 10, 40 };
    @Mock
    private BiFunction<Integer, Integer, Optional<Heightfield>> hfProvider;

    @Test
    public void shouldTraverseTiles() {
        // Given
        when(hfProvider.apply(anyInt(), anyInt())).thenReturn(Optional.empty());
        var query = new VoxelQuery2(ORIGIN, TILE_WIDTH, TILE_DEPTH, hfProvider);
        float[] start = { 120, 10, 365 };
        float[] end = { 320, 10, 57 };
        // When
        query.raycast(start, end);
        // Then
        ArgumentCaptor<Integer> captorX = ArgumentCaptor.forClass(Integer.class);
        ArgumentCaptor<Integer> captorZ = ArgumentCaptor.forClass(Integer.class);
        verify(hfProvider, times(6)).apply(captorX.capture(), captorZ.capture());
        assertThat(captorX.getAllValues()).containsExactly(0, 1, 1, 1, 2, 2);
        assertThat(captorZ.getAllValues()).containsExactly(3, 3, 2, 1, 1, 0);
    }

    @Test
    public void shouldHandleRaycastWithoutObstacles() throws Exception {
        DynamicNavMesh mesh = createDynaMesh();
        var query = mesh.voxelQuery2();
        float[] start = { 7.4f, 0.5f, -64.8f };
        float[] end = { 31.2f, 0.5f, -75.3f };
        Optional<Float> hit = query.raycast(start, end);
        assertThat(hit).isEmpty();
    }

    @Test
    public void shouldHandleRaycastWithObstacles() throws Exception {
        DynamicNavMesh mesh = createDynaMesh();
        var query = mesh.voxelQuery2();
        float[] start = { 32.3f, 0.5f, 47.9f };
        float[] end = { -31.2f, 0.5f, -29.8f };
        Optional<Float> hit = query.raycast(start, end);
        assertThat(hit).isPresent();
        assertThat(hit.get()).isEqualTo(0.5263836f, Offset.strictOffset(1e-7f));
    }

    @Test
    public void shouldStopWhenRayEndsOnCellEdge() {
        // In the last tile the cell walk starts and ends in the same x column (end x -97.0 is on a cell edge).
        // Rounding made the walk step x anyway, in the default +1 direction, and the loop never ended.
        float[] origin = { -512, 0, -512 };
        var query = new VoxelQuery2(origin, 32, 32, emptyTiles(origin));
        Optional<Float> hit = assertTimeoutPreemptively(Duration.ofSeconds(5),
                () -> query.raycast(new float[] { -74.3f, 1, -29.5f }, new float[] { -97.0f, 1, 33.0f }));
        assertThat(hit).isEmpty();
    }

    @Test
    public void shouldStopWhenStartAndEndRoundToSameTileRow() {
        // Both z values minus the origin round to 288 (a tile edge), so start and end share a tile row while the
        // ray heads in -z. The remainder is 0, the walk stepped z at t = 0 the wrong way, and never ended.
        when(hfProvider.apply(anyInt(), anyInt())).thenReturn(Optional.empty());
        var query = new VoxelQuery2(new float[] { -512, 0, -512 }, 32, 32, hfProvider);
        Optional<Float> hit = assertTimeoutPreemptively(Duration.ofSeconds(5),
                () -> query.raycast(new float[] { -300, 1, -224.0f }, new float[] { -200, 1, -224.00002f }));
        assertThat(hit).isEmpty();
    }

    @Test
    public void shouldKeepTileWalkOnTheRayNearTileEdge() {
        // Start z is one float step below the tile edge at 32, so (tileDepth + rel % tileDepth) % tileDepth rounds
        // to 0 and the z step gets t of about 5.6 million. Without clamping the tile entry to 1, the last tile walk
        // started millions of metres off the ray and took seconds.
        float[] origin = { 0, 0, 0 };
        var query = new VoxelQuery2(origin, 32, 32, emptyTiles(origin));
        Optional<Float> hit = assertTimeoutPreemptively(Duration.ofMillis(500),
                () -> query.raycast(new float[] { 1.2f, 1, 31.999998f }, new float[] { -121.8f, 1, 32.000004f }));
        assertThat(hit).isEmpty();
    }

    @Test
    public void shouldHitTileEdgeCellWhenTileSizeIsNotExactInFloat() {
        // 0.3 m cells x 64 = 19.2 m tiles, which is not exact in float. The tile walk uses the query origin and
        // tileWidth, while the heightfield cell walk uses hf.bmin, so for a point on a tile edge the two can round
        // differently: the walk puts the point in tile k, but in tile k's heightfield the cell index comes out as
        // width (or -1), outside the heightfield, and the edge cell was never tested.
        float[] origin = { -512, 0, -512 };
        float cs = 0.3f;
        int cells = 64;
        int tiles = 16;
        float tw = cells * cs;
        Heightfield[][] grid = new Heightfield[tiles][tiles];
        for (int tx = 0; tx < tiles; tx++) {
            for (int tz = 0; tz < tiles; tz++) {
                float[] bmin = { origin[0] + tx * tw, origin[1], origin[2] + tz * tw };
                float[] bmax = { bmin[0] + cells * cs, origin[1] + 40, bmin[2] + cells * cs };
                Heightfield hf = new Heightfield(cells, cells, bmin, bmax, cs, 0.2f, 0);
                for (int x = 0; x < cells; x++) {
                    for (int z = 0; z < cells; z++) {
                        Span span = new Span();
                        span.smin = 0;
                        span.smax = 10;
                        span.area = 63;
                        hf.spans[x + z * cells] = span;
                    }
                }
                grid[tx][tz] = hf;
            }
        }
        BiFunction<Integer, Integer, Optional<Heightfield>> world = (x,
                z) -> x >= 0 && x < tiles && z >= 0 && z < tiles ? Optional.of(grid[x][z]) : Optional.empty();
        var query = new VoxelQuery2(origin, tw, tw, world);
        // Every cell is solid from 0 to 2 m and the ray is at 1 m, so every ray must hit.
        assertThat(query.raycast(new float[] { -508.9f, 1, -416.0f }, new float[] { -470.5f, 1, -416.0f })).isPresent();
        for (int k = 1; k < tiles; k++) {
            float edge = origin[2] + k * tw;
            assertThat(
                    query.raycast(new float[] { origin[0] + 3.1f, 1, edge }, new float[] { origin[0] + 3.1f + 2 * tw, 1, edge }))
                            .isPresent();
            assertThat(
                    query.raycast(new float[] { edge, 1, origin[2] + 3.1f }, new float[] { edge, 1, origin[2] + 3.1f + 2 * tw }))
                            .isPresent();
        }
    }

    @Test
    public void shouldNotTestBorderCellAtTileBoundaryAsPoint() {
        // A slope where every cell's span top is the ray's height at the cell centre, so the ray enters each cell
        // above the top and leaves below it. No span contains a cell's whole height range, so every ray must be clear.
        // When the tile crossing time rounds just below the true boundary, the next tile's walk starts in the border
        // cell (the copy of the previous tile's last cell) and tests it over a zero-length range, which turns the
        // per-cell containment into a point test and reports a hit.
        int cells = 64, tiles = 4, border = 4;
        float cs = 0.5f, ch = 0.01f, h = 30f, slope = 0.2f;
        float[] origin = { 0, 0, 0 };
        float tw = cells * cs;
        Heightfield[][] grid = new Heightfield[tiles][tiles];
        for (int tx = 0; tx < tiles; tx++) {
            for (int tz = 0; tz < tiles; tz++) {
                int w = cells + 2 * border;
                float[] bmin = { origin[0] + tx * tw - border * cs, origin[1], origin[2] + tz * tw - border * cs };
                float[] bmax = { bmin[0] + w * cs, origin[1] + 40, bmin[2] + w * cs };
                Heightfield hf = new Heightfield(w, w, bmin, bmax, cs, ch, border);
                for (int x = 0; x < w; x++) {
                    for (int z = 0; z < w; z++) {
                        int gz = tz * cells + z - border;
                        if (gz < 32 || gz >= 224) {
                            continue;
                        }
                        Span span = new Span();
                        span.smin = 0;
                        span.smax = (int) Math.floor((h - slope * (gz + 0.5) * cs) / ch);
                        span.area = 63;
                        hf.spans[x + z * w] = span;
                    }
                }
                grid[tx][tz] = hf;
            }
        }
        BiFunction<Integer, Integer, Optional<Heightfield>> world = (x,
                z) -> x >= 0 && x < tiles && z >= 0 && z < tiles ? Optional.of(grid[x][z]) : Optional.empty();
        var query = new VoxelQuery2(origin, tw, tw, world);
        Random random = new Random(1);
        for (int i = 0; i < 10000; i++) {
            float x = 1.25f + random.nextInt(100) * 0.5f;
            float z0 = random.nextFloat() * 10;
            float z1 = 118 + random.nextFloat() * 9;
            float[] start = { x, h - slope * z0, z0 };
            float[] end = { x, h - slope * z1, z1 };
            assertThat(query.raycast(start, end)).as("ray #%d", i).isEmpty();
        }
    }

    @Test
    public void shouldNotTestCellTheRayOnlyTouchesAtStart() {
        // A ray starting exactly on a cell edge and moving away from the solid cell only touches that cell at t = 0.
        // Testing it over the zero-length range [0, 0] would turn the per-cell span containment into a point test and
        // report a hit.
        float[] origin = { 0, 0, 0 };
        float cs = 0.5f;
        int cells = 64;
        float tw = cells * cs;
        Heightfield hf = new Heightfield(cells, cells, new float[] { 0, 0, 0 }, new float[] { tw, 10, tw }, cs, 0.1f, 0);
        // Only cell x = 2 (world x in [1.0, 1.5]) is solid, for every z.
        for (int z = 0; z < cells; z++) {
            Span span = new Span();
            span.smin = 0;
            span.smax = 100;
            span.area = 63;
            hf.spans[2 + z * cells] = span;
        }
        BiFunction<Integer, Integer, Optional<Heightfield>> world = (x, z) -> x == 0 && z == 0 ? Optional.of(hf)
                : Optional.empty();
        var query = new VoxelQuery2(origin, tw, tw, world);
        // Start on the edge x = 1.0 between the empty cell 1 and the solid cell 2, moving in -x into the empty cell.
        assertThat(query.raycast(new float[] { 1.0f, 1, 5 }, new float[] { -1.0f, 1, 5 })).isEmpty();
        // Moving in +x into the solid cell must still hit.
        assertThat(query.raycast(new float[] { 1.0f, 1, 5 }, new float[] { 3.0f, 1, 5 })).isPresent();
    }

    @Test
    public void shouldNotHitBorderCellJustPastTileExit() {
        float[] origin = { 0, 0, 0 };
        int cells = 64;
        int border = 4;
        float cs = 0.5f;
        float tw = cells * cs;
        int width = cells + border * 2;
        Heightfield hf = new Heightfield(width, width, new float[] { -border * cs, 0, -border * cs },
                new float[] { tw + border * cs, 40, tw + border * cs }, cs, 0.1f, border);
        Heightfield nextHf = new Heightfield(width, width, new float[] { -border * cs, 0, tw - border * cs },
                new float[] { tw + border * cs, 40, 2 * tw + border * cs }, cs, 0.1f, border);

        // The interior is empty. Only the exit border row is solid, so a ray ending at the tile edge is clear.
        for (int x = border; x < width - border; x++) {
            Span span = new Span();
            span.smin = 0;
            span.smax = 100;
            span.area = 63;
            hf.spans[x + (width - border) * width] = span;
        }
        BiFunction<Integer, Integer, Optional<Heightfield>> world = (x, z) -> x == 0 && z == 0 ? Optional.of(hf)
                : x == 0 && z == 1 ? Optional.of(nextHf) : Optional.empty();
        var query = new VoxelQuery2(origin, tw, tw, world);

        Random random = new Random(342);
        int falseHits = 0;
        String firstFalseHit = null;
        for (int i = 0; i < 1000; i++) {
            float x = 3.0f + random.nextInt(50) * cs;
            float z = random.nextFloat() * (tw - 1);
            Optional<Float> hit = query.raycast(new float[] { x, 1, z }, new float[] { x, 1, 2 * tw });
            if (hit.isPresent()) {
                falseHits++;
                if (firstFalseHit == null) {
                    firstFalseHit = String.format("ray #%d: x=%s, z=%s, t=%s", i, x, z, hit.get());
                }
            }
        }
        assertThat(falseHits).as("false hits on exit border cell; first: %s", firstFalseHit).isZero();
    }

    private static BiFunction<Integer, Integer, Optional<Heightfield>> emptyTiles(float[] origin) {
        // 32 m tiles with 0.5 m cells; every tile has an empty 64x64 heightfield
        return (x, z) -> Optional.of(new Heightfield(64, 64, new float[] { origin[0] + x * 32f, 0, origin[2] + z * 32f },
                new float[] { origin[0] + x * 32f + 32, 10, origin[2] + z * 32f + 32 }, 0.5f, 0.1f, 0));
    }

    interface Top {
        int at(int gx, int gz);
    } // span 0..top, or no span when < 0

    static BiFunction<Integer, Integer, Optional<Heightfield>> world(float[] origin, int cells, float cs, float ch, int border,
            int tiles, Top top) {
        float tw = cells * cs;
        Heightfield[][] g = new Heightfield[tiles][tiles];
        for (int tx = 0; tx < tiles; tx++)
            for (int tz = 0; tz < tiles; tz++) {
                int w = cells + 2 * border;
                float[] bmin = { origin[0] + tx * tw - border * cs, origin[1], origin[2] + tz * tw - border * cs };
                float[] bmax = { bmin[0] + w * cs, origin[1] + 40, bmin[2] + w * cs };
                Heightfield hf = new Heightfield(w, w, bmin, bmax, cs, ch, border);
                for (int x = 0; x < w; x++)
                    for (int z = 0; z < w; z++) {
                        int t = top.at(tx * cells + x - border, tz * cells + z - border);
                        if (t < 0)
                            continue;
                        Span s = new Span();
                        s.smin = 0;
                        s.smax = t;
                        s.area = 63;
                        hf.spans[x + z * w] = s;
                    }
                g[tx][tz] = hf;
            }
        return (x, z) -> x >= 0 && x < tiles && z >= 0 && z < tiles ? Optional.of(g[x][z]) : Optional.empty();
    }

    @Test
    public void shouldHandleTileEdgeRegardlessOfBorderAndCellSize() {
        // 1. rays on a tile edge, solid world
        for (int border : new int[] { 0, 4 })
            for (float cs : new float[] { 0.3f, 0.4f }) {
                int cells = 64, tiles = 16;
                float tw = cells * cs;
                float[] origin = { -512f, 0, -512f };
                VoxelQuery2 q = new VoxelQuery2(origin, tw, tw, world(origin, cells, cs, 0.2f, border, tiles, (x, z) -> 10));
                int clear = 0;
                for (int k = 1; k < tiles; k++) {
                    float edge = origin[2] + k * tw; // tile edge, as the heightfield's own bounds have it
                    for (int axis = 0; axis < 2; axis++) {
                        float[] s = axis == 0 ? new float[] { origin[0] + 3.1f, 1, edge }
                                : new float[] { edge, 1, origin[2] + 3.1f };
                        float[] e = axis == 0 ? new float[] { origin[0] + 3.1f + 2 * tw, 1, edge }
                                : new float[] { edge, 1, origin[2] + 3.1f + 2 * tw };
                        if (!q.raycast(s, e).isPresent()) {
                            clear++;
                        }
                    }
                }
                assertThat(clear).isEqualTo(0);
            }
    }

    public void test() {
        // 2. ray riding through the span tops, border 4
        int cells = 64, tiles = 4, border = 4;
        float cs = 0.5f, ch = 0.01f, h = 30f, slope = 0.2f;
        float[] origin = { 0, 0, 0 };
        // spans only between z = 16 and z = 112, so every spanned cell is crossed from edge to edge
        VoxelQuery q = new VoxelQuery(origin, cells * cs, cells * cs, world(origin, cells, cs, ch, border, tiles,
                (__, z) -> z < 32 || z >= 224 ? -1 : (int) Math.floor((h - slope * (z + 0.5) * cs) / ch)));
        Random r = new Random(1);
        int blocked = 0, n = 100000;
        for (int i = 0; i < n; i++) {
            float x = 1.25f + r.nextInt(100) * 0.5f, z0 = r.nextFloat() * 10, z1 = 118 + r.nextFloat() * 9;
            float[] s = { x, h - slope * z0, z0 }, e = { x, h - slope * z1, z1 };
            Optional<Float> hit = q.raycast(s, e);
            if (hit.isPresent()) {
                blocked++;
            }
        }
        assertThat(blocked).isEqualTo(0);
    }

    private DynamicNavMesh createDynaMesh() throws IOException, InterruptedException, ExecutionException {
        DynamicNavMesh mesh;
        try (InputStream is = getClass().getClassLoader().getResourceAsStream("test_tiles.voxels")) {
            ExecutorService executor = TestExecutorService.get();
            // load voxels from file
            VoxelFileReader reader = new VoxelFileReader();
            VoxelFile f = reader.read(is);
            // create dynamic navmesh
            mesh = new DynamicNavMesh(f);
            // build navmesh asynchronously using multiple threads
            CompletableFuture<Boolean> future = mesh.build(executor);
            // wait for build to complete
            future.get();
        }
        return mesh;
    }
}
