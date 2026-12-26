package com.robot999.dgps;

import java.nio.ByteBuffer;
import com.robot999.dgps.BroadcastEphemeris.KeplerOrbit;

/** Synthetic LNAV words encoded independently using the bit positions in IS-GPS-200N, Table 20-XIV. */
public final class BroadcastEphemerisTest {
    // Frame starts at GPST 14400 s. HOW has A-S set, no alert. IODC low and IODE are 0x8B
    // to exercise a data byte that happens to equal the preamble. Includes D30* polarity changes.
    private static final int[][] RAW = {
            {0x22d0c839, 0x3ed3d688, 0x131040a4, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x22c0e12e, 0x3fbfff42, 0x3ffff418},
            {0x22d0c839, 0x3ed3b518, 0x22fff039, 0x3ffec022, 0x150c840c, 0x00008114, 0x00000000, 0x3fffa86b, 0x3cbfffea, 0x00e10054},
            {0x22d0c839, 0x3ed39490, 0x00007803, 0x3fffffff, 0x00003641, 0x3fffffd6, 0x0019081c, 0x2ac48d30, 0x3feaf380, 0x22fff978}
    };

    private static byte[] subframe(int id, int mode) {
        ByteBuffer b = ByteBuffer.allocate(40);
        int prev = 0;
        for (int word : RAW[id-1]) {
            int decoded = (prev & 1) == 0 ? word : word ^ 0x3fffffc0;
            switch (mode) {
                case 0: b.putInt(word); break;                 // Android, transmitted polarity
                case 1: b.putInt(decoded); break;              // HAL de-inverted
                case 2: b.putInt(decoded & ~63); break;        // de-inverted, parity omitted
                case 3: b.putInt(decoded >>> 6); break;        // archived 24-bit words
                default: throw new IllegalArgumentException();
            }
            prev = word;
        }
        return b.array();
    }

    private static byte[] change(int id, int index, int mask) {
        byte[] sf = subframe(id, 3);
        ByteBuffer b = ByteBuffer.wrap(sf);
        b.putInt(4*index, b.getInt(4*index) ^ mask);
        return sf;
    }

    private static void checkOrbit(BroadcastEphemeris cache) {
        KeplerOrbit o = cache.getOrbit(1, 8);
        assert o != null && cache.count() == 1 && o.svid == 8;
        assert o.toeSec == 14400 && o.tocSec == 14400;
        assert o.sqrtA == 5153.625 && o.e == .0078125;
        assert Math.abs(o.omega0 + .25 * Math.PI) < 1e-14;
        assert Math.abs(o.i0 - .296875 * Math.PI) < 1e-14;
        assert Math.abs(o.m0 - Math.scalb((double)0xff543210,-31) * Math.PI) < 1e-14;
        assert o.crs == -2 && o.crc == 3.125;
        assert o.af0 == Math.scalb(-12.0,-31) && o.af1 == Math.scalb(-3.0,-43) && o.af2 == Math.scalb(-2.0,-55);
        assert o.idot == Math.scalb(-7.0,-43) * Math.PI;
        double[] pos = o.computeSatEcefAtTx(14401, .07);
        double r = Math.hypot(Math.hypot(pos[0], pos[1]), pos[2]);
        assert r > 26e6 && r < 27e6 && Double.isFinite(pos[3]);
    }

    public static void main(String[] args) {
        for (int mode = 0; mode <= 3; mode++) {
            BroadcastEphemeris cache = new BroadcastEphemeris();
            assert !cache.ingestGpsL1CaSubframe(8, 3, subframe(3, mode));
            assert !cache.ingestGpsL1CaSubframe(8, 1, subframe(1, mode));
            assert cache.ingestGpsL1CaSubframe(8, 2, subframe(2, mode)) : "layout " + mode;
            checkOrbit(cache);
            assert !cache.ingestGpsL1CaSubframe(8, 1, change(1, 2, 1 << 2)); // health
            assert cache.count() == 0;
        }
        BroadcastEphemeris cache = new BroadcastEphemeris();
        assert !cache.ingestGpsL1CaSubframe(8, 1, null);
        assert !cache.ingestGpsL1CaSubframe(8, 1, new byte[39]);
        assert !cache.ingestGpsL1CaSubframe(8, 1, new byte[41]);
        assert !cache.ingestGpsL1CaSubframe(8, 1, subframe(2, 0)); // wrong HOW id
        assert !cache.ingestGpsL1CaSubframe(8, 2, subframe(2, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 3, subframe(3, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 1, change(1, 1, (2401 ^ 2406) << 7)); // same IOD, next frame
        assert !cache.ingestGpsL1CaSubframe(8, 1, subframe(1, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 2, subframe(2, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 3, change(3, 9, 1 << 16)); // IODE
        assert !cache.ingestGpsL1CaSubframe(8, 1, subframe(1, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 2, change(2, 9, 1 << 20)); // stale toe
        assert !cache.ingestGpsL1CaSubframe(8, 3, subframe(3, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 1, subframe(1, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 2, subframe(2, 0));
        byte[] damaged = subframe(3, 0);
        damaged[14] ^= 4;
        assert !cache.ingestGpsL1CaSubframe(8, 3, damaged);
        assert cache.count() == 0;
        assert cache.ingestGpsL1CaSubframe(8, 3, subframe(3, 0));
        checkOrbit(cache);
        assert !cache.ingestGpsL1CaSubframe(8, 2, change(2, 1, 1 << 6)); // alert
        assert cache.count() == 0;
        assert !cache.ingestGpsL1CaSubframe(8, 1, change(1, 2, 14 << 8)); // URA index 15
        assert !cache.ingestGpsL1CaSubframe(8, 2, subframe(2, 0));
        assert !cache.ingestGpsL1CaSubframe(8, 3, subframe(3, 0));
        assert cache.count() == 0;
        System.out.println("[PASS] GPS LNAV synthetic frames: layouts, polarity, parity, HOW, IOD, health, stale data");
    }
}
