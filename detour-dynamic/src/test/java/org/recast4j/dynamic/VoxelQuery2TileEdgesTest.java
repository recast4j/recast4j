package org.recast4j.dynamic;


import java.util.Optional;
import java.util.Random;
import java.util.function.BiFunction;

import org.recast4j.recast.Heightfield;
import org.recast4j.recast.Span;

/**
 * Two VoxelQuery tile-boundary cases.
 *
 * 1. Rays lying exactly on a tile edge through a world where every cell is solid (span 0..2 m, rays at 1 m),
 *    border 0, 0.3 m and 0.4 m cells (tile size 19.2 / 25.6, not exact in float). Every answer should be a hit.
 * 2. A slope where every cell's span top is the ray's height at the cell centre, so the ray enters each cell above
 *    the top and leaves below it. No span ever contains a cell's whole height range, so by the per-cell rule every
 *    ray is clear. Border 4, as in the voxel files we use. Rays are moved slightly so they cross the tile edges at
 *    different float roundings.
 */
public class VoxelQuery2TileEdgesTest {

    interface Top { int at(int gx, int gz); } // span 0..top, or no span when < 0

    static BiFunction<Integer, Integer, Optional<Heightfield>> world(float[] origin, int cells, float cs, float ch, int border, int tiles, Top top) {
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
                        if (t < 0) continue;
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

    public static void main(String[] args) {
        System.out.println("VoxelQuery from " + VoxelQuery.class.getProtectionDomain().getCodeSource().getLocation());

        // 1. rays on a tile edge, solid world
        for (int border : new int[] { 0, 4 })
            for (float cs : new float[] { 0.3f, 0.4f }) {
                int cells = 64, tiles = 16;
                float tw = cells * cs;
                float[] origin = { -512f, 0, -512f };
                VoxelQuery q = new VoxelQuery(origin, tw, tw, world(origin, cells, cs, 0.2f, border, tiles, (x, z) -> 10));
                int clear = 0, total = 0;
                String first = null;
                for (int k = 1; k < tiles; k++) {
                    float edge = origin[2] + k * tw; // tile edge, as the heightfield's own bounds have it
                    for (int axis = 0; axis < 2; axis++) {
                        float[] s = axis == 0 ? new float[] { origin[0] + 3.1f, 1, edge } : new float[] { edge, 1, origin[2] + 3.1f };
                        float[] e = axis == 0 ? new float[] { origin[0] + 3.1f + 2 * tw, 1, edge } : new float[] { edge, 1, origin[2] + 3.1f + 2 * tw };
                        total++;
                        if (!q.raycast(s, e).isPresent()) {
                            clear++;
                            if (first == null) first = String.format("(%s, 1, %s) -> (%s, 1, %s)", s[0], s[2], e[0], e[2]);
                        }
                    }
                }
                System.out.printf("1. tile edge, solid world, border %d, cell %.1f m (tile %s m): %d of %d rays clear%s%n", border, cs, tw, clear, total,
                        first == null ? "" : ", first " + first);
            }

        // 2. ray riding through the span tops, border 4
        {
            int cells = 64, tiles = 4, border = 4;
            float cs = 0.5f, ch = 0.01f, h = 30f, slope = 0.2f;
            float[] origin = { 0, 0, 0 };
            // spans only between z = 16 and z = 112, so every spanned cell is crossed from edge to edge
            VoxelQuery q = new VoxelQuery(origin, cells * cs, cells * cs, world(origin, cells, cs, ch, border, tiles,
                    (x, z) -> z < 32 || z >= 224 ? -1 : (int) Math.floor((h - slope * (z + 0.5) * cs) / ch)));
            Random r = new Random(1);
            int blocked = 0, n = 100000;
            String first = null;
            for (int i = 0; i < n; i++) {
                float x = 1.25f + r.nextInt(100) * 0.5f, z0 = r.nextFloat() * 10, z1 = 118 + r.nextFloat() * 9;
                float[] s = { x, h - slope * z0, z0 }, e = { x, h - slope * z1, z1 };
                Optional<Float> hit = q.raycast(s, e);
                if (hit.isPresent()) {
                    blocked++;
                    if (first == null) first = String.format("(%s, %s, %s) -> (%s, %s, %s) hit at t=%s, z=%.4f", s[0], s[1], s[2], e[0], e[1], e[2], hit.get(), z0 + hit.get() * (z1 - z0));
                }
            }
            System.out.printf("2. ray through the span tops, border 4: %d of %d rays blocked (expected 0)%s%n", blocked, n, first == null ? "" : ", first " + first);
        }
    }
}