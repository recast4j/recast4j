/*
Copyright (c) 2009-2010 Mikko Mononen memon@inside.org
recast4j copyright (c) 2015-2019 Piotr Piastucki piotr@recast4j.org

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
package org.recast4j.detour.tilecache.io;

import org.recast4j.detour.NavMeshParams;
import org.recast4j.detour.tilecache.TileCacheParams;

public class TileCacheSetHeader {

    public static final int TILECACHESET_MAGIC = 'T' << 24 | 'S' << 16 | 'E' << 8 | 'T'; // 'TSET';
    public static final int TILECACHESET_VERSION = 1;
    public static final int TILECACHESET_VERSION_RECAST4J = 0x8801;

    int magic;
    int version;
    int numTiles;
    NavMeshParams meshParams = new NavMeshParams();
    TileCacheParams cacheParams = new TileCacheParams();

}
