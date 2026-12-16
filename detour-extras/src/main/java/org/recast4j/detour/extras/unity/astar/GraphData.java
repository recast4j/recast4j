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

package org.recast4j.detour.extras.unity.astar;

import java.util.List;

public class GraphData {

    public final Meta meta;
    public final int[] indexToNode;
    public final NodeLink2[] nodeLinks2;
    public final List<GraphMeta> graphMeta;
    public final List<GraphMeshData> graphMeshData;
    public final List<List<int[]>> graphConnections;

    public GraphData(Meta meta, int[] indexToNode, NodeLink2[] nodeLinks2, List<GraphMeta> graphMeta,
            List<GraphMeshData> graphMeshData, List<List<int[]>> graphConnections) {
        this.meta = meta;
        this.indexToNode = indexToNode;
        this.nodeLinks2 = nodeLinks2;
        this.graphMeta = graphMeta;
        this.graphMeshData = graphMeshData;
        this.graphConnections = graphConnections;
    }

}
