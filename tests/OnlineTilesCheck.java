package com.robot999.dgps;

import java.io.*;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.file.Files;
import java.util.HashMap;
import java.util.Map;

/** Host-side projection/cache/policy tests only. No tile server or Android runtime is contacted. */
public final class OnlineTilesCheck {
    private static final class Headers extends HttpURLConnection {
        final Map<String, String> values = new HashMap<>();
        Headers() throws IOException { super(new URL("https://example.invalid/")); }
        @Override public void connect() { throw new AssertionError("no network in host tests"); }
        @Override public String getHeaderField(String name) { return values.get(name); }
        @Override public boolean usingProxy() { return false; }
        @Override public void disconnect() {}
    }

    private static void invalidPath(OnlineTiles source, int l, int x, int y) {
        try {
            source.tilePath(l, x, y);
            throw new AssertionError("tile outside supported pyramid");
        } catch (IOException expected) {}
    }

    private static void checkProjection(File dir) throws IOException {
        OnlineTiles equator = new OnlineTiles(0, 0, dir);
        assert equator.map.width == 8192 && equator.map.baseX == 4096 && equator.map.baseY == 4096;
        assert !equator.map.demo && equator.map.routes.isEmpty() && equator.map.sigma == 10;
        assert Math.abs(equator.map.mpp - .29858214174) < 1e-10;
        assert "19/262144/262144.png".equals(equator.tilePath(0, 16, 16));
        assert "15/16383/16383.png".equals(equator.tilePath(4, 0, 0));
        invalidPath(equator, 5, 0, 0);
        invalidPath(equator, -1, 0, 0);
        invalidPath(equator, 4, -1, 1);
        invalidPath(equator, 4, 0, 2);
        for (double lon : new double[]{-180, -179.999, 0, 121.5654, 180}) {
            for (double lat : new double[]{-85, 0, 25.033, 85}) {
                OnlineTiles source = new OnlineTiles(lon, lat, dir);
                SiteMap m = source.map;
                assert m.baseX >= 2048 && m.baseX <= 6144 && m.baseY >= 2048 && m.baseY <= 6144;
                assert m.lon == lon && m.lat == lat && m.contains(0, 0);
                for (int level = 0; level <= OnlineTiles.MAX_LEVEL; level++) {
                    int x = (int) m.baseX / (256 << level), y = (int) m.baseY / (256 << level);
                    int z = 19 - level, n = 1 << z;
                    double sin = Math.sin(Math.toRadians(lat));
                    int gx = (int) Math.floor((lon + 180) / 360 * n) % n;
                    int gy = (int) Math.floor((.5 - Math.log((1 + sin) / (1 - sin)) / (4 * Math.PI)) * n);
                    assert source.tilePath(level, x, y).equals(z + "/" + gx + "/" + gy + ".png");
                }
            }
        }
        for (double lat : new double[]{-85.2, 90, Double.NaN}) {
            try {
                new OnlineTiles(0, lat, dir);
                throw new AssertionError("latitude outside local map bounds");
            } catch (IllegalArgumentException expected) {}
        }
        equator.close();
        try {
            equator.load(0, 0, 0);
            throw new AssertionError("source must stay closed");
        } catch (InterruptedIOException expected) {}
    }

    private static void checkCache(File dir) throws IOException {
        Headers h = new Headers();
        long now = 1700000000000L;
        assert OnlineTiles.expiration(h, now) == now + 604800000L;
        h.values.put("Cache-Control", "public, max-age=3600");
        h.values.put("Age", "61");
        assert OnlineTiles.expiration(h, now) == now + 3539000L;
        h.values.put("Cache-Control", "max-age=600, no-cache");
        assert OnlineTiles.expiration(h, now) == now;
        h.values.put("Cache-Control", "no-store");
        assert OnlineTiles.expiration(h, now) < 0;
        assert OnlineTiles.pauseMillis(h, 429, 1, now) >= 300000L;
        assert OnlineTiles.pauseMillis(h, 403, 1, now) >= 3600000L;
        assert OnlineTiles.pauseMillis(h, -1, 3, now) > OnlineTiles.pauseMillis(h, -1, 1, now);
        h.values.put("Retry-After", "901");
        assert OnlineTiles.pauseMillis(h, 503, 2, now) == 901000L;

        // PNG signature and IHDR only. Decode belongs to the Android runtime.
        byte[] header = {(byte) 137,80,78,71,13,10,26,10,0,0,0,13,73,72,68,82,0,0,1,0,0,0,1,0};
        byte[] blob = OnlineTiles.readPng(new ByteArrayInputStream(header));
        File target = new File(dir, "entry.bin");
        try {
            OnlineTiles.Entry entry = new OnlineTiles.Entry(now + 5000, now, "\"v1\"", blob);
            entry.save(target);
            entry.save(target);
            OnlineTiles.Entry stored = OnlineTiles.Entry.read(target);
            assert stored != null && stored.expires == entry.expires && stored.png.length == header.length;
            OnlineTiles.prepare(h, stored);
            assert h.getRequestProperty("User-Agent").contains("999ROBOT");
            assert h.getRequestProperty("Referer") == null && h.getRequestProperty("Cache-Control") == null;
            assert h.getRequestProperty("If-None-Match").equals("\"v1\"") && h.getIfModifiedSince() == now;
            assert h.getReadTimeout() > 0 && h.getConnectTimeout() > 0 && !h.getInstanceFollowRedirects();
            Files.write(target.toPath(), new byte[]{0, 1});
            assert OnlineTiles.Entry.read(target) == null;
        } finally {
            Files.deleteIfExists(target.toPath());
        }
        header[18] = 2;
        for (byte[] wrong : new byte[][]{header, new byte[0], new byte[512 * 1024 + 1]}) {
            try {
                OnlineTiles.readPng(new ByteArrayInputStream(wrong));
                throw new AssertionError("invalid raster");
            } catch (IOException expected) {}
        }
    }

    public static void main(String[] args) throws IOException {
        File directory = Files.createTempDirectory("osm-policy-test-").toFile();
        try {
            checkProjection(directory);
            checkCache(directory);
        } finally {
            Files.deleteIfExists(directory.toPath());
        }
        System.out.println("[PASS] OSM projection, dateline, cache, conditional headers, backoff and size limits (no network)");
    }
}
