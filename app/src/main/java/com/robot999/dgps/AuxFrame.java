package com.robot999.dgps;

import java.nio.ByteBuffer;
import java.util.zip.CRC32;

/** Independent 2 Hz Base heartbeat, even on devices without raw GNSS.
 * Transmit ages, never interpret the remote boot clock as local elapsedRealtime.
 * NaN denotes unavailable. The random session distinguishes restarts, not identities. */
final class AuxFrame {
    static final int MAGIC = 0x39415558, SIZE = 84;
    static final int MOVING = 1, SYSTEM_RADIO = 2, AWARE = 4, NETWORK_FIX = 8, BLE = 16;
    final long session, seq;
    final int flags;
    final double pressure, lat, lon, alt, accuracy, verticalAccuracy, age;
    AuxFrame(long session, long seq, int flags, double pressure,
             double lat, double lon, double alt, double accuracy, double verticalAccuracy, double age) {
        this.session = session; this.seq = seq; this.flags = flags; this.pressure = pressure;
        this.lat = lat; this.lon = lon; this.alt = alt; this.accuracy = accuracy;
        this.verticalAccuracy = verticalAccuracy; this.age = age;
    }

    boolean hasFix() {
        return Math.abs(lat) <= 90 && Math.abs(lon) <= 180 && accuracy > 0 && accuracy <= 100
                && age >= 0 && age < 5;
    }

    byte[] encode() {
        ByteBuffer b = ByteBuffer.allocate(SIZE);
        b.putInt(MAGIC).putLong(session).putLong(seq).putInt(flags)
         .putDouble(pressure).putDouble(lat).putDouble(lon).putDouble(alt)
         .putDouble(accuracy).putDouble(verticalAccuracy).putDouble(age);
        CRC32 crc = new CRC32();
        crc.update(b.array(), 0, SIZE - 4);
        b.putInt((int) crc.getValue());
        return b.array();
    }

    static AuxFrame decode(byte[] data, int size) {
        if (size != SIZE || data == null || data.length < size) return null;
        ByteBuffer b = ByteBuffer.wrap(data);
        if (b.getInt() != MAGIC) return null;
        CRC32 crc = new CRC32();
        crc.update(data, 0, size - 4);
        if ((int) crc.getValue() != b.getInt(size - 4)) return null;
        long session = b.getLong(), seq = b.getLong();
        if (session == 0 || seq <= 0) return null;
        return new AuxFrame(session, seq, b.getInt(), b.getDouble(), b.getDouble(),
                b.getDouble(), b.getDouble(), b.getDouble(), b.getDouble(), b.getDouble());
    }
}
