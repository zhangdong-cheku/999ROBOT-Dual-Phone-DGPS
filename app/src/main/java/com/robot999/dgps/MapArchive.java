package com.robot999.dgps;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import org.json.JSONTokener;

import java.io.Closeable;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.zip.CRC32;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/** Read-only version 1 site map. Open and read tiles on a worker thread. */
final class MapArchive implements Closeable {
    private static final int MIB = 1024 * 1024;
    private static final String INDEX = "map.json";
    private final ZipFile zip;
    final SiteMap map;
    final String attribution;
    private boolean closed;

    MapArchive(File path) throws IOException {
        ZipFile opened = null;
        try {
            check(path != null && path.isFile() && path.length() > 0 && path.length() <= 256L * MIB,
                    "地图文件不存在、为空或超过 256 MiB");
            opened = new ZipFile(path);
            // The largest supported map has 87381 tiles plus the manifest.
            check(opened.size() >= 2 && opened.size() <= 87382, "地图文件条目数量异常");
            JSONObject root = manifest(read(opened, INDEX));
            attribution = root.has("attribution") ? label(root.get("attribution")) : "";
            check(attribution.length() <= 300 && !attribution.matches("(?s).*\\p{Cntrl}.*"),
                    "地图署名应为 300 字符以内的单行文本");
            map = parse(root);
            // Exact count plus a lookup of every distinct, canonical path excludes
            // missing, duplicate and extra entries without retaining a second index.
            int required = 1;
            for (int l = 0; l <= map.level; l++) required += map.columns(l) * map.rows(l);
            check(opened.size() == required, "地图包条目缺失、重复或含其他文件");
            // Check every required tile without allocating the full raster or decoding images.
            for (int l = 0; l <= map.level; l++)
                for (int x = 0; x < map.columns(l); x++)
                    for (int y = 0; y < map.rows(l); y++)
                        entry(opened, SiteMap.tile(l, x, y));
            zip = opened;
        } catch (Exception ex) {
            IOException failure = ex instanceof IOException ? (IOException) ex :
                    new IOException("地图包或 map.json 格式错误", ex);
            if (opened != null) {
                try { opened.close(); } catch (IOException e) { failure.addSuppressed(e); }
            }
            throw failure;
        }
    }

    private static void check(boolean ok, String message) throws IOException {
        if (!ok) throw new IOException(message);
    }

    private static ZipEntry entry(ZipFile file, String path) throws IOException {
        ZipEntry e = file.getEntry(path);
        check(e != null && path.equals(e.getName()) && !e.isDirectory() && e.getSize() > 0 && e.getSize() <= MIB
                && e.getCompressedSize() > 0 && e.getCompressedSize() <= 2 * MIB
                && (e.getMethod() == ZipEntry.STORED || e.getMethod() == ZipEntry.DEFLATED),
                "地图条目缺失或大小、压缩格式异常 " + path);
        return e;
    }

    private static byte[] read(ZipFile file, String path) throws IOException {
        ZipEntry e = entry(file, path);
        byte[] data = new byte[(int) e.getSize()];
        try (InputStream stream = file.getInputStream(e)) {
            for (int offset = 0; offset < data.length;) {
                int count = stream.read(data, offset, data.length - offset);
                check(count > 0, "地图条目已截断");
                offset += count;
            }
            check(stream.read() == -1, "地图条目解压大小异常");
        }
        CRC32 crc = new CRC32();
        crc.update(data);
        check(crc.getValue() == e.getCrc(), "地图条目校验失败");
        return data;
    }

    // Limit nesting and object count before handing the untrusted manifest to org.json.
    private static void boundJson(String text) throws IOException {
        boolean quoted = false, escaped = false;
        int depth = 0, items = 0;
        for (int i = 0; i < text.length(); i++) {
            char c = text.charAt(i);
            check(c != 0, "地图清单含无效字符");
            if (quoted) {
                if (escaped) escaped = false;
                else if (c == '\\') escaped = true;
                else if (c == '"') quoted = false;
            } else if (c == '"') quoted = true;
            else if (c == '[' || c == '{') {
                check(++depth <= 8 && ++items <= 30000, "地图清单结构过大");
            } else if (c == ']' || c == '}') check(--depth >= 0, "地图清单格式错误");
            else if (c == ',') check(++items <= 30000, "地图清单条目过多");
            else check(c != '/' && c != '#' && c != '\'' && c != ';', "地图清单格式错误");
        }
        check(depth == 0 && !quoted, "地图清单格式错误");
    }

    private static double number(Object value) throws IOException {
        check(value instanceof Number && Double.isFinite(((Number) value).doubleValue()), "地图数值无效");
        return ((Number) value).doubleValue();
    }

    private static int integer(Object value) throws IOException {
        double n = number(value);
        check((value instanceof Integer || value instanceof Long) && n == (int) n, "地图版本和尺寸应为整数");
        return (int) n;
    }

    private static String label(Object value) throws IOException {
        check(value instanceof String, "地图名称或路线编号应为字符串");
        return (String) value;
    }

    private static double[] pair(JSONArray a) throws JSONException, IOException {
        check(a.length() == 2, "地图坐标需要两个数值");
        return new double[]{number(a.get(0)), number(a.get(1))};
    }

    private static JSONObject manifest(byte[] data) throws IOException, JSONException {
        String text = StandardCharsets.UTF_8.newDecoder().decode(ByteBuffer.wrap(data)).toString();
        boundJson(text);
        JSONTokener tokener = new JSONTokener(text);
        JSONObject root = new JSONObject(tokener);
        check(tokener.nextClean() == 0 && integer(root.get("version")) == 1, "不支持的地图格式或版本");
        return root;
    }

    private static SiteMap parse(JSONObject root) throws IOException, JSONException {
        check(root.get("demo") instanceof Boolean, "地图必须注明是否为演示数据");
        double[] origin = root.has("origin") ? pair(root.getJSONArray("origin")) : null;
        JSONArray routes = root.getJSONArray("routes");
        check(routes.length() <= 256, "地图路线不得超过 256 条");
        ArrayList<SiteMap.Route> lines = new ArrayList<>();
        int segments = 0;
        for (int i = 0; i < routes.length(); i++) {
            JSONObject r = routes.getJSONObject(i);
            JSONArray points = r.getJSONArray("points");
            segments += points.length() - 1;
            check(points.length() >= 2 && segments <= 4096, "地图路线点不足或总线段超过 4096");
            double[][] p = new double[points.length()][];
            for (int j = 0; j < p.length; j++) p[j] = pair(points.getJSONArray(j));
            lines.add(new SiteMap.Route(label(r.get("id")), number(r.get("width")), p));
        }
        return new SiteMap(label(root.get("name")), root.getBoolean("demo"),
                integer(root.get("width")), integer(root.get("height")), number(root.get("mpp")),
                number(root.get("baseX")), number(root.get("baseY")), number(root.get("sigma")), origin, lines);
    }

    synchronized Bitmap load(int level, int x, int y) throws IOException {
        check(!closed, "地图已关闭");
        check(level >= 0 && level <= map.level && x >= 0 && x < map.columns(level)
                && y >= 0 && y < map.rows(level), "地图瓦片索引越界");
        try {
            byte[] data = read(zip, SiteMap.tile(level, x, y));
            // Require a real PNG signature, IHDR and exact dimensions before native allocation.
            ByteBuffer b = ByteBuffer.wrap(data);
            check(data.length >= 45 && b.getLong() == 0x89504E470D0A1A0AL && b.getInt() == 13
                    && b.getInt() == 0x49484452 && b.getInt() == 256 && b.getInt() == 256,
                    "地图瓦片必须为 256 × 256 PNG");
            Bitmap image = BitmapFactory.decodeByteArray(data, 0, data.length);
            check(image != null, "地图瓦片无法解码");
            if (image.getWidth() != 256 || image.getHeight() != 256) {
                image.recycle();
                throw new IOException("地图瓦片尺寸错误");
            }
            return image;
        } catch (RuntimeException ex) {
            throw new IOException("地图瓦片读取失败", ex);
        }
    }

    @Override public synchronized void close() throws IOException {
        if (!closed) {
            closed = true;
            zip.close();
        }
    }
}
