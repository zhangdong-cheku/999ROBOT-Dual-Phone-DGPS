package com.robot999.dgps;

import java.nio.*;
import java.util.*;
import java.util.zip.CRC32;

/**
 * Compact zero-fragmentation binary UDP differential observation frame codec (<= 1456 bytes < 1472 Wi-Fi MTU)
 * plus human-readable JSONL serializer for field log recording & Python offline replay.
 */
public final class DgpsFrameCodec {
    private static final int MAGIC = 0x39394447; // "99DG"
    private static final byte VERSION = 1;
    private static final int HEADER_BYTES = 60;
    private static final int SAT_RECORD_BYTES = 48;
    private static final int MAX_SIGNALS_PER_MTU = 28; // 60 + 28*48 + 4 = 1408 bytes (< 1472 UDP MTU)

    private DgpsFrameCodec() {}

    /** Serialize a GnssEpoch into a single-MTU CRC32-protected binary UDP datagram. */
    public static byte[] encodeBinary(RawGnssTypes.GnssEpoch epoch) {
        List<RawGnssTypes.SatObs> src = epoch.observations;
        if (src.size() > MAX_SIGNALS_PER_MTU) {
            src = new ArrayList<>(src);
            src.sort((a, b) -> Double.compare(b.cn0DbHz + (b.band.widebandLowMultipath ? 5.0 : 0.0),
                                              a.cn0DbHz + (a.band.widebandLowMultipath ? 5.0 : 0.0)));
        }
        int count = Math.min(src.size(), MAX_SIGNALS_PER_MTU);
        int totalBeforeCrc = HEADER_BYTES + count * SAT_RECORD_BYTES;
        ByteBuffer b = ByteBuffer.allocate(totalBeforeCrc + 4).order(ByteOrder.LITTLE_ENDIAN);

        b.putInt(MAGIC);
        b.put(VERSION);
        b.put((byte) (epoch.hasApproxWgs84 ? 1 : 0));
        b.putShort((short) count);
        b.putLong(epoch.seq);
        b.putDouble(epoch.gpsTowSec);
        b.putLong(epoch.elapsedRealtimeNanos);
        b.putInt(epoch.clockDiscontinuityCount);
        b.putDouble(epoch.approxLatDeg);
        b.putDouble(epoch.approxLonDeg);
        b.putDouble(epoch.approxAltM);

        for (int i = 0; i < count; i++) {
            RawGnssTypes.SatObs s = src.get(i);
            int flags = s.hasExactSatEcef ? 0x80 : 0;
            b.put((byte) ((s.constellation & 0x7F) | flags));
            b.put((byte) s.band.ordinal());
            b.putShort((short) s.svid);
            b.putShort((short) (s.adrState & 0xFFFF));
            b.putShort((short) clampShort(Math.round(s.pseudorangeSigmaM * 100.0)));   // 1 cm units
            b.putDouble(s.pseudorangeM);
            b.putDouble(s.carrierPhaseM);
            b.putFloat((float) s.dopplerRangeRateMps);
            b.putShort((short) clampShort(Math.round(s.carrierSigmaM * 10000.0)));     // 0.1 mm units
            b.putShort((short) clampShort(Math.round(s.cn0DbHz * 100.0)));             // 0.01 dB-Hz
            b.putShort((short) clampShort(Math.round(s.elevationDeg * 100.0)));        // 0.01 deg
            b.putShort((short) clampShort(Math.round(s.azimuthDeg * 50.0)));           // 0.02 deg (0..360 -> 0..18000)
            b.putFloat((float) s.satX);
            b.putFloat((float) s.satY);
            b.putFloat((float) s.satZ);
        }

        byte[] raw = b.array();
        CRC32 crc = new CRC32();
        crc.update(raw, 0, totalBeforeCrc);
        b.putInt((int) crc.getValue());
        return raw;
    }

    /** Decode and verify CRC32 of a binary differential observation packet. Returns null if corrupted. */
    public static RawGnssTypes.GnssEpoch decodeBinary(byte[] packet, int length) {
        if (packet == null || length < HEADER_BYTES + 4 || length > packet.length) return null;
        ByteBuffer b = ByteBuffer.wrap(packet, 0, length).order(ByteOrder.LITTLE_ENDIAN);
        if (b.getInt() != MAGIC) return null;
        if (b.get() != VERSION) return null;
        boolean hasLla = (b.get() & 1) != 0;
        int count = b.getShort() & 0xFFFF;
        int expectedLen = HEADER_BYTES + count * SAT_RECORD_BYTES + 4;
        if (length != expectedLen || count > MAX_SIGNALS_PER_MTU) return null;

        CRC32 crc = new CRC32();
        crc.update(packet, 0, expectedLen - 4);
        int actualCrc = ByteBuffer.wrap(packet, expectedLen - 4, 4).order(ByteOrder.LITTLE_ENDIAN).getInt();
        if ((int) crc.getValue() != actualCrc) return null;

        long seq = b.getLong();
        double tow = b.getDouble();
        long elapsed = b.getLong();
        int disc = b.getInt();
        double lat = b.getDouble();
        double lon = b.getDouble();
        double alt = b.getDouble();
        if (!(tow >= 0 && tow < 604800) || (hasLla && !(Math.abs(lat) <= 90
                && Math.abs(lon) <= 180 && Math.abs(alt) < 50000))) return null;

        RawGnssTypes.SignalBand[] bands = RawGnssTypes.SignalBand.values();
        List<RawGnssTypes.SatObs> list = new ArrayList<>(count);
        for (int i = 0; i < count; i++) {
            int cByte = b.get() & 0xFF;
            boolean hasExactEcef = (cByte & 0x80) != 0;
            int constellation = cByte & 0x7F;
            int bandOrd = b.get() & 0xFF;
            int svid = b.getShort() & 0xFFFF;
            int adrState = b.getShort() & 0xFFFF;
            double prSig = Math.max(0.1, b.getShort() / 100.0);
            double pr = b.getDouble();
            double cp = b.getDouble();
            double dop = b.getFloat();
            double cpSig = Math.max(0.001, b.getShort() / 10000.0);
            double cn0 = b.getShort() / 100.0;
            double el = b.getShort() / 100.0;
            double az = b.getShort() / 50.0;
            double sx = b.getFloat();
            double sy = b.getFloat();
            double sz = b.getFloat();
            if (bandOrd < bands.length && constellation == bands[bandOrd].constellation) {
                list.add(new RawGnssTypes.SatObs(
                        constellation, svid, bands[bandOrd],
                        pr, prSig, cp, cpSig, adrState, dop, cn0, el, az,
                        hasExactEcef, sx, sy, sz));
            }
        }
        return new RawGnssTypes.GnssEpoch(seq, tow, elapsed, disc, hasLla, lat, lon, alt, list);
    }

    private static int clampShort(long v) {
        if (v > Short.MAX_VALUE) return Short.MAX_VALUE;
        if (v < Short.MIN_VALUE) return Short.MIN_VALUE;
        return (int) v;
    }

    /** Export one epoch as a single compact JSONL line for synchronized field logging & Python replay. */
    public static String toJsonLine(String role, RawGnssTypes.GnssEpoch e) {
        StringBuilder sb = new StringBuilder(512);
        sb.append("{\"role\":\"").append(role)
          .append("\",\"seq\":").append(e.seq)
          .append(",\"tow\":").append(String.format(Locale.US, "%.6f", e.gpsTowSec))
          .append(",\"lat\":").append(String.format(Locale.US, "%.7f", e.approxLatDeg))
          .append(",\"lon\":").append(String.format(Locale.US, "%.7f", e.approxLonDeg))
          .append(",\"alt\":").append(String.format(Locale.US, "%.2f", e.approxAltM))
          .append(",\"obs\":[");
        for (int i = 0; i < e.observations.size(); i++) {
            RawGnssTypes.SatObs s = e.observations.get(i);
            if (i > 0) sb.append(',');
            sb.append("{\"band\":\"").append(s.band.name())
              .append("\",\"svid\":").append(s.svid)
              .append(",\"pr\":").append(String.format(Locale.US, "%.3f", s.pseudorangeM))
              .append(",\"cp\":").append(String.format(Locale.US, "%.4f", s.carrierPhaseM))
              .append(",\"adr\":").append(s.adrState)
              .append(",\"dop\":").append(String.format(Locale.US, "%.3f", s.dopplerRangeRateMps))
              .append(",\"cn0\":").append(String.format(Locale.US, "%.1f", s.cn0DbHz))
              .append(",\"el\":").append(String.format(Locale.US, "%.1f", s.elevationDeg))
              .append(",\"az\":").append(String.format(Locale.US, "%.1f", s.azimuthDeg))
              .append('}');
        }
        sb.append("]}");
        return sb.toString().replace(":NaN", ":null").replace(":Infinity", ":null").replace(":-Infinity", ":null");
    }
}
