package com.robot999.dgps;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import java.io.*;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.util.Collections;
import java.util.Locale;

/** User-visible online background only. The caller owns consent, attribution and viewport scheduling. */
final class OnlineTiles implements Closeable {
    static final int MAX_LEVEL = 4;  // Level 0 = z19. The 2x2 z15 overview needs no mosaics or prefetch.
    private static final int Z = 19, SIDE = 8192, WORLD_PX = 256 << Z;
    private static final int MAX_BYTES = 512 * 1024;
    private static final long WEEK = 7L * 86400000;
    private static final String SERVER = "https://tile.openstreetmap.org/";
    private static final String AGENT = "999ROBOT-DualPhone-DGPS/2.1 (Android; com.robot999.dgps)";
    private static final Object NETWORK = new Object();
    private static int failures;
    private static long backoffUntil;
    private final int left, top;
    private final File directory;
    private volatile boolean closed;
    private volatile HttpURLConnection active;
    private int writes;
    final SiteMap map;

    OnlineTiles(Context ctx, double lon, double lat) {
        this(lon, lat, ctx.getCacheDir());
    }

    // The local raster starts at the z15 grid line immediately before the nearest
    // z15 intersection. This keeps the Base in the central half, including at +/-180°.
    OnlineTiles(double lon, double lat, File cache) {
        SiteMap.require(Math.abs(lon) <= 180 && Math.abs(lat) <= 85 && cache != null);
        double phi = Math.toRadians(lat);
        double px = (lon + 180.0) / 360.0 * WORLD_PX;
        double py = (1 - Math.log(Math.tan(Math.PI / 4 + phi / 2)) / Math.PI) * WORLD_PX / 2;
        int grid = 256 << MAX_LEVEL;
        left = ((int) Math.round(px / grid) - 1) << MAX_LEVEL;
        top = ((int) Math.round(py / grid) - 1) << MAX_LEVEL;
        // Web Mercator spherical scale at the origin. Not a surveyed ENU control grid.
        double mpp = 2 * Math.PI * 6378137.0 * Math.cos(phi) / WORLD_PX;
        map = new SiteMap("OpenStreetMap 在线底图", false, SIDE, SIDE, mpp,
                px - 256.0 * left, py - 256.0 * top, 10, new double[]{lon, lat}, Collections.emptyList());
        directory = new File(cache, "osm-standard-v1");
    }

    String tilePath(int level, int x, int y) throws IOException {
        if (level < 0 || level > MAX_LEVEL || x < 0 || x >= map.columns(level)
                || y < 0 || y >= map.rows(level)) throw new IOException("在线瓦片越界");
        int z = Z - level, world = 1 << z;
        int gx = Math.floorMod((left >> level) + x, world), gy = (top >> level) + y;
        if (gy < 0 || gy >= world) throw new IOException("在线瓦片超出投影范围");
        return z + "/" + gx + "/" + gy + ".png";
    }

    private void checkOpen() throws InterruptedIOException {
        if (closed || Thread.currentThread().isInterrupted()) throw new InterruptedIOException("地图请求已取消");
    }

    // Serialize the standard OSM endpoint across map changes. A load represents
    // exactly one tile in the active viewport, never a download queue or retry loop.
    Bitmap load(int level, int x, int y) throws IOException {
        String path = tilePath(level, x, y);
        synchronized (NETWORK) {
            checkOpen();
            if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("在线地图缓存不可用");
            File target = new File(directory, path.replace('/', '_'));
            Entry cached = Entry.read(target);
            if (cached != null && cached.expires > System.currentTimeMillis()) {
                try {
                    return decode(cached.png);
                } catch (IOException corrupt) {
                    cached = null;
                    Files.deleteIfExists(target.toPath());
                }
            }
            if (failures > 0 && backoffUntil - System.nanoTime() > 0)
                throw new IOException("在线底图请求暂缓");
            HttpURLConnection conn = (HttpURLConnection) new URL(SERVER + path).openConnection();
            active = conn;
            int status = -1;
            try {
                prepare(conn, cached);
                checkOpen();
                status = conn.getResponseCode();
                checkOpen();
                byte[] png;
                if (status == HttpURLConnection.HTTP_NOT_MODIFIED && cached != null) {
                    png = cached.png;
                } else if (status == HttpURLConnection.HTTP_OK) {
                    if (conn.getContentLengthLong() > MAX_BYTES) throw new IOException("在线瓦片过大");
                    try (InputStream stream = conn.getInputStream()) {
                        png = readPng(stream);
                    }
                } else {
                    throw new IOException("在线底图 HTTP " + status);
                }
                checkOpen();
                Bitmap tile;
                try {
                    tile = decode(png);
                } catch (IOException corrupt) {
                    // An unreadable expired entry must not request a 304 forever.
                    if (status == HttpURLConnection.HTTP_NOT_MODIFIED) Files.deleteIfExists(target.toPath());
                    throw corrupt;
                }
                long now = System.currentTimeMillis();
                long expires = expiration(conn, now);
                if (expires < 0) {
                    Files.deleteIfExists(target.toPath());  // Cache-Control: no-store
                } else {
                    String etag = conn.getHeaderField("ETag");
                    long modified = conn.getLastModified();
                    if (status == HttpURLConnection.HTTP_NOT_MODIFIED) {
                        if (etag == null) etag = cached.etag;
                        if (modified <= 0) modified = cached.modified;
                    }
                    new Entry(expires, modified, etag, png).save(target);
                    if ((writes++ & 63) == 0) trimExpired(now);
                }
                failures = 0;
                return tile;
            } catch (IOException ex) {
                if (!closed && !Thread.currentThread().isInterrupted()) {
                    long pause = pauseMillis(conn, status, ++failures, System.currentTimeMillis());
                    backoffUntil = System.nanoTime() + pause * 1000000L;
                }
                throw ex;
            } finally {
                active = null;
                conn.disconnect();
            }
        }
    }

    static void prepare(HttpURLConnection conn, Entry cached) {
        conn.setConnectTimeout(4500);
        conn.setReadTimeout(6500);
        conn.setInstanceFollowRedirects(false);
        conn.setRequestProperty("User-Agent", AGENT);
        conn.setRequestProperty("Accept", "image/png");
        if (cached != null) {
            if (!cached.etag.isEmpty()) conn.setRequestProperty("If-None-Match", cached.etag);
            if (cached.modified > 0) conn.setIfModifiedSince(cached.modified);
        }
    }

    static long pauseMillis(HttpURLConnection conn, int status, int attempts, long now) {
        long delay = Math.min(300000L, 5000L << Math.min(6, attempts - 1));
        if (status == 429 || status == 503) delay = 300000L;
        if (status == 401 || status == 403) delay = 3600000L;
        // Only read headers when we have a response. A failed connect must not
        // trigger an implicit second request while inspecting the exception.
        if (status > 0 && conn.getHeaderField("Retry-After") != null) {
            long seconds = conn.getHeaderFieldLong("Retry-After", -1);
            long retry = seconds >= 0 ? Math.min(seconds, 31536000L) * 1000L
                    : conn.getHeaderFieldDate("Retry-After", now) - now;
            delay = Math.max(delay, Math.min(retry, 31536000000L));
        }
        return delay;
    }

    static long expiration(HttpURLConnection conn, long now) {
        String cc = conn.getHeaderField("Cache-Control");
        long ttl = -1;
        boolean revalidate = false;
        if (cc != null) {
            for (String value : cc.toLowerCase(Locale.US).split(",")) {
                String v = value.trim();
                if (v.equals("no-store")) return -1;
                if (v.equals("no-cache")) revalidate = true;
                if (v.startsWith("max-age=")) {
                    try {
                        long seconds = Long.parseLong(v.substring(8).replace("\"", "").trim());
                        ttl = Math.max(0L, Math.min(seconds, 31536000L)) * 1000L;
                    } catch (NumberFormatException ignored) { /* Fall back to Expires. */ }
                }
            }
        }
        if (revalidate) return now;
        long age = Math.min(31536000L, Math.max(0, conn.getHeaderFieldLong("Age", 0))) * 1000L;
        long date = conn.getHeaderFieldDate("Date", now);
        if (ttl < 0) {
            long expires = conn.getHeaderFieldDate("Expires", -1);
            ttl = expires >= 0 ? Math.max(0, expires - date) : WEEK;
        }
        return now + Math.max(0, ttl - Math.max(age, now - date));
    }

    static byte[] readPng(InputStream stream) throws IOException {
        ByteArrayOutputStream buffer = new ByteArrayOutputStream(16384);
        byte[] block = new byte[8192];
        long deadline = System.nanoTime() + 12000000000L;
        int count;
        while ((count = stream.read(block)) >= 0) {
            if (Thread.currentThread().isInterrupted() || deadline - System.nanoTime() <= 0)
                throw new InterruptedIOException("在线瓦片读取超时");
            if (buffer.size() + count > MAX_BYTES) throw new IOException("在线瓦片过大");
            buffer.write(block, 0, count);
        }
        byte[] png = buffer.toByteArray();
        checkPng(png);
        return png;
    }

    private static void checkPng(byte[] png) throws IOException {
        DataInputStream header = new DataInputStream(new ByteArrayInputStream(png));
        if (header.readLong() != 0x89504E470D0A1A0AL || header.readInt() != 13
                || header.readInt() != 0x49484452 || header.readInt() != 256 || header.readInt() != 256)
            throw new IOException("在线底图非标准 256 像素 PNG");
    }

    private static Bitmap decode(byte[] png) throws IOException {
        Bitmap tile = BitmapFactory.decodeByteArray(png, 0, png.length);
        if (tile == null || tile.getWidth() != 256 || tile.getHeight() != 256)
            throw new IOException("在线瓦片解码失败");
        return tile;
    }

    static final class Entry {
        final long expires, modified;
        final String etag;
        final byte[] png;

        Entry(long expires, long modified, String etag, byte[] png) {
            this.expires = expires;
            this.modified = modified;
            this.etag = etag != null && etag.length() <= 1024 && etag.indexOf('\r') < 0
                    && etag.indexOf('\n') < 0 ? etag : "";
            this.png = png;
        }

        static Entry read(File file) {
            if (!file.isFile() || file.length() > MAX_BYTES + 4096L) return null;
            try (DataInputStream input = new DataInputStream(new BufferedInputStream(new FileInputStream(file)))) {
                long expires = input.readLong(), modified = input.readLong();
                String etag = input.readUTF();
                int length = input.readInt();
                if (length <= 0 || length > MAX_BYTES) return null;
                byte[] png = new byte[length];
                input.readFully(png);
                checkPng(png);
                return new Entry(expires, modified, etag, png);
            } catch (IOException corrupt) {
                return null;
            }
        }

        void save(File file) throws IOException {
            File temp = File.createTempFile("osm-", ".tmp", file.getParentFile());
            try {
                try (DataOutputStream out = new DataOutputStream(new BufferedOutputStream(new FileOutputStream(temp)))) {
                    out.writeLong(expires);
                    out.writeLong(modified);
                    out.writeUTF(etag);
                    out.writeInt(png.length);
                    out.write(png);
                }
                Files.move(temp.toPath(), file.toPath(), StandardCopyOption.ATOMIC_MOVE,
                        StandardCopyOption.REPLACE_EXISTING);
            } finally {
                Files.deleteIfExists(temp.toPath());
            }
        }
    }

    // Keep stale tiles for conditional requests. The Android cache directory is
    // private and disposable; periodically discard entries past both TTL and a week.
    private void trimExpired(long now) {
        File[] files = directory.listFiles();
        if (files == null) return;
        for (File file : files) {
            if (now - file.lastModified() <= WEEK) continue;
            try (DataInputStream in = new DataInputStream(new FileInputStream(file))) {
                if (in.readLong() <= now) Files.deleteIfExists(file.toPath());
            } catch (IOException ignored) { /* The system may also evict cache files. */ }
        }
    }

    @Override public void close() {
        closed = true;
        HttpURLConnection conn = active;
        if (conn != null) conn.disconnect();
    }
}
