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

import java.io.IOException;
import java.io.InputStream;
import java.util.Arrays;
import java.util.Optional;
import java.util.Random;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;

import org.recast4j.dynamic.io.VoxelFile;
import org.recast4j.dynamic.io.VoxelFileReader;

/**
 * Micro-benchmark comparing {@link VoxelQuery} and {@link VoxelQuery2}.
 *
 * <p>Both queries are run over the same pre-generated set of rays against the navmesh built from
 * {@code test_tiles.voxels}. The benchmark warms both implementations up, then times several rounds and reports the
 * best round to reduce noise from JIT compilation and GC. It also checks that both implementations agree on whether a
 * ray hits, so a speed difference is not caused by one of them doing less work.
 *
 * <p>Run with {@code java -cp <test classpath> org.recast4j.dynamic.VoxelQueryBenchmark}.
 */
public class VoxelQueryBenchmark {

    private static final int RAY_COUNT = 200_000;
    private static final int WARMUP_ROUNDS = 5;
    private static final int MEASURE_ROUNDS = 10;

    public static void main(String[] args) throws IOException, InterruptedException, ExecutionException {
        DynamicNavMesh mesh = createDynaMesh();
        VoxelQuery query1 = mesh.voxelQuery();
        VoxelQuery2 query2 = mesh.voxelQuery2();

        float[][] starts = new float[RAY_COUNT][];
        float[][] ends = new float[RAY_COUNT][];
        generateRays(starts, ends);

        // Warm up both implementations so JIT compilation does not skew the measurement.
        for (int i = 0; i < WARMUP_ROUNDS; i++) {
            run(query1, starts, ends);
            run(query2, starts, ends);
        }

        long best1 = Long.MAX_VALUE;
        long best2 = Long.MAX_VALUE;
        for (int i = 0; i < MEASURE_ROUNDS; i++) {
            best1 = Math.min(best1, time(query1, starts, ends));
            best2 = Math.min(best2, time(query2, starts, ends));
        }

        int hits1 = countHits(query1, starts, ends);
        int hits2 = countHits(query2, starts, ends);
        int mismatches = countMismatches(query1, query2, starts, ends);

        System.out.printf("Rays: %d, warmup rounds: %d, measured rounds: %d%n", RAY_COUNT, WARMUP_ROUNDS,
                MEASURE_ROUNDS);
        System.out.printf("VoxelQuery : %8.3f ms total, %6.1f ns/ray, hits: %d%n", best1 / 1e6,
                (double) best1 / RAY_COUNT, hits1);
        System.out.printf("VoxelQuery2: %8.3f ms total, %6.1f ns/ray, hits: %d%n", best2 / 1e6,
                (double) best2 / RAY_COUNT, hits2);
        System.out.printf("Speedup (VoxelQuery / VoxelQuery2): %.2fx%n", (double) best1 / best2);
        System.out.printf("Hit/miss mismatches: %d%n", mismatches);
    }

    private static void generateRays(float[][] starts, float[][] ends) {
        // Bounds of test_tiles.voxels: [-100, 0, -100] .. [100, 5, 100].
        Random random = new Random(42);
        for (int i = 0; i < RAY_COUNT; i++) {
            starts[i] = randomPoint(random);
            ends[i] = randomPoint(random);
        }
    }

    private static float[] randomPoint(Random random) {
        return new float[] { -100 + random.nextFloat() * 200, 0.5f + random.nextFloat() * 3.5f,
                -100 + random.nextFloat() * 200 };
    }

    private static long time(VoxelQuery query, float[][] starts, float[][] ends) {
        long start = System.nanoTime();
        run(query, starts, ends);
        return System.nanoTime() - start;
    }

    private static long time(VoxelQuery2 query, float[][] starts, float[][] ends) {
        long start = System.nanoTime();
        run(query, starts, ends);
        return System.nanoTime() - start;
    }

    private static void run(VoxelQuery query, float[][] starts, float[][] ends) {
        for (int i = 0; i < starts.length; i++) {
            query.raycast(starts[i], ends[i]);
        }
    }

    private static void run(VoxelQuery2 query, float[][] starts, float[][] ends) {
        for (int i = 0; i < starts.length; i++) {
            query.raycast(starts[i], ends[i]);
        }
    }

    private static int countHits(VoxelQuery query, float[][] starts, float[][] ends) {
        int hits = 0;
        for (int i = 0; i < starts.length; i++) {
            if (query.raycast(starts[i], ends[i]).isPresent()) {
                hits++;
            }
        }
        return hits;
    }

    private static int countHits(VoxelQuery2 query, float[][] starts, float[][] ends) {
        int hits = 0;
        for (int i = 0; i < starts.length; i++) {
            if (query.raycast(starts[i], ends[i]).isPresent()) {
                hits++;
            }
        }
        return hits;
    }

    private static int countMismatches(VoxelQuery query1, VoxelQuery2 query2, float[][] starts, float[][] ends) {
        int mismatches = 0;
        for (int i = 0; i < starts.length; i++) {
            Optional<Float> hit1 = query1.raycast(starts[i], ends[i]);
            Optional<Float> hit2 = query2.raycast(starts[i], ends[i]);
            if (hit1.isPresent() != hit2.isPresent()) {
                mismatches++;
                if (mismatches <= 5) {
                    System.out.printf("Mismatch ray #%d: start=%s end=%s VoxelQuery=%s VoxelQuery2=%s%n", i,
                            Arrays.toString(starts[i]), Arrays.toString(ends[i]), hit1, hit2);
                }
            }
        }
        return mismatches;
    }

    private static DynamicNavMesh createDynaMesh() throws IOException, InterruptedException, ExecutionException {
        try (InputStream is = VoxelQueryBenchmark.class.getClassLoader().getResourceAsStream("test_tiles.voxels")) {
            ExecutorService executor = TestExecutorService.get();
            VoxelFileReader reader = new VoxelFileReader();
            VoxelFile f = reader.read(is);
            DynamicNavMesh mesh = new DynamicNavMesh(f);
            mesh.build(executor).get();
            return mesh;
        }
    }
}
