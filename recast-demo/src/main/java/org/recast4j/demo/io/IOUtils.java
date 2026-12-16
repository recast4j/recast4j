/*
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
package org.recast4j.demo.io;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;

import org.lwjgl.BufferUtils;

public class IOUtils {

    public static ByteBuffer toByteBuffer(InputStream is, boolean direct) throws IOException {
        byte[] data = toByteArray(is);
        if (direct) {
            ByteBuffer b = BufferUtils.createByteBuffer(data.length);
            b.put(data);
            b.flip();
            return b;
        } else {
            return ByteBuffer.wrap(data);
        }
    }

    public static byte[] toByteArray(InputStream inputStream) throws IOException {
        ByteArrayOutputStream baos = new ByteArrayOutputStream();
        byte[] buffer = new byte[4096];
        int l;
        while ((l = inputStream.read(buffer)) != -1) {
            baos.write(buffer, 0, l);
        }
        return baos.toByteArray();
    }

}
