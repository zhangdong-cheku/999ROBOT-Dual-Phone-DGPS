package com.robot999.dgps;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * WGS-84 / ECEF / Local ENU geodetic transforms, Keplerian broadcast ephemeris propagator,
 * and GPS L1 C/A raw subframe decoder (from Android GnssNavigationMessage).
 */
public final class BroadcastEphemeris {
    private static final double WGS84_A = 6378137.0;
    private static final double WGS84_F = 1.0 / 298.257223563;
    private static final double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);

    private static final double MU_GPS = 3.986005e14;
    private static final double OMEGA_E_GPS = 7.2921151467e-5;
    private static final double MU_BDS = 3.986004418e14;
    private static final double OMEGA_E_BDS = 7.2921150e-5;

    /** Standard IS-GPS-200 / BDS-SIS-ICD Keplerian ephemeris parameter set. */
    public static final class KeplerOrbit {
        public final int constellation;
        public final int svid;
        public final double toeSec;
        public final double tocSec;
        public final double sqrtA;
        public final double e;
        public final double i0;
        public final double omega0;
        public final double omega;
        public final double m0;
        public final double deltaN;
        public final double idot;
        public final double omegaDot;
        public final double cuc, cus, crc, crs, cic, cis;
        public final double af0, af1, af2;

        public KeplerOrbit(
                int constellation, int svid, double toeSec, double tocSec,
                double sqrtA, double e, double i0, double omega0, double omega, double m0,
                double deltaN, double idot, double omegaDot,
                double cuc, double cus, double crc, double crs, double cic, double cis,
                double af0, double af1, double af2) {
            this.constellation = constellation;
            this.svid = svid;
            this.toeSec = toeSec;
            this.tocSec = tocSec;
            this.sqrtA = sqrtA;
            this.e = e;
            this.i0 = i0;
            this.omega0 = omega0;
            this.omega = omega;
            this.m0 = m0;
            this.deltaN = deltaN;
            this.idot = idot;
            this.omegaDot = omegaDot;
            this.cuc = cuc;
            this.cus = cus;
            this.crc = crc;
            this.crs = crs;
            this.cic = cic;
            this.cis = cis;
            this.af0 = af0;
            this.af1 = af1;
            this.af2 = af2;
        }

        /** Compute satellite ECEF position [X, Y, Z, clkBiasSec] at signal transmission GPS TOW. */
        public double[] computeSatEcefAtTx(double txGpsTowSec, double approxTravelTimeSec) {
            boolean isBds = constellation == RawGnssTypes.CONSTELLATION_BEIDOU;
            double sysTow = isBds ? (txGpsTowSec - 14.0) : txGpsTowSec;
            double mu = isBds ? MU_BDS : MU_GPS;
            double omegaE = isBds ? OMEGA_E_BDS : OMEGA_E_GPS;

            double a = sqrtA * sqrtA;
            double n0 = Math.sqrt(mu / (a * a * a));
            double tk = wrapHalfWeek(sysTow - toeSec);
            double n = n0 + deltaN;
            double mk = m0 + n * tk;

            // Newton-Raphson Kepler equation E - e*sin(E) = M
            double ek = mk;
            for (int iter = 0; iter < 10; iter++) {
                double f = ek - e * Math.sin(ek) - mk;
                double fp = 1.0 - e * Math.cos(ek);
                double d = f / fp;
                ek -= d;
                if (Math.abs(d) < 1e-13) break;
            }

            double sinE = Math.sin(ek);
            double cosE = Math.cos(ek);
            double nu = Math.atan2(Math.sqrt(1.0 - e * e) * sinE, cosE - e);
            double phi = nu + omega;

            double sin2Phi = Math.sin(2.0 * phi);
            double cos2Phi = Math.cos(2.0 * phi);
            double u = phi + cuc * cos2Phi + cus * sin2Phi;
            double r = a * (1.0 - e * cosE) + crc * cos2Phi + crs * sin2Phi;
            double inc = i0 + idot * tk + cic * cos2Phi + cis * sin2Phi;

            double xOrb = r * Math.cos(u);
            double yOrb = r * Math.sin(u);

            boolean isBdsGeo = isBds && (svid <= 5 || svid >= 59);
            double xEcef, yEcef, zEcef;
            if (isBdsGeo) {
                double omegaK = omega0 + omegaDot * tk - omegaE * toeSec;
                double xg = xOrb * Math.cos(omegaK) - yOrb * Math.cos(inc) * Math.sin(omegaK);
                double yg = xOrb * Math.sin(omegaK) + yOrb * Math.cos(inc) * Math.cos(omegaK);
                double zg = yOrb * Math.sin(inc);
                double rx = -5.0 * Math.PI / 180.0;
                double rz = omegaE * tk;
                double yRx = yg * Math.cos(rx) + zg * Math.sin(rx);
                double zRx = -yg * Math.sin(rx) + zg * Math.cos(rx);
                xEcef = xg * Math.cos(rz) + yRx * Math.sin(rz);
                yEcef = -xg * Math.sin(rz) + yRx * Math.cos(rz);
                zEcef = zRx;
            } else {
                double omegaK = omega0 + (omegaDot - omegaE) * tk - omegaE * toeSec;
                xEcef = xOrb * Math.cos(omegaK) - yOrb * Math.cos(inc) * Math.sin(omegaK);
                yEcef = xOrb * Math.sin(omegaK) + yOrb * Math.cos(inc) * Math.cos(omegaK);
                zEcef = yOrb * Math.sin(inc);
            }

            // Sagnac Earth rotation during signal flight time tau
            if (approxTravelTimeSec > 0.0) {
                double rot = omegaE * approxTravelTimeSec;
                double cosR = Math.cos(rot);
                double sinR = Math.sin(rot);
                double xr = cosR * xEcef + sinR * yEcef;
                double yr = -sinR * xEcef + cosR * yEcef;
                xEcef = xr;
                yEcef = yr;
            }

            double dtc = wrapHalfWeek(sysTow - tocSec);
            double dtr = -4.442807633e-10 * e * sqrtA * sinE;
            double clkBias = af0 + af1 * dtc + af2 * dtc * dtc + dtr;
            return new double[]{xEcef, yEcef, zEcef, clkBias};
        }

        private static double wrapHalfWeek(double dt) {
            if (dt > 302400.0) return dt - 604800.0;
            if (dt < -302400.0) return dt + 604800.0;
            return dt;
        }
    }

    private final Map<String, KeplerOrbit> orbits = new ConcurrentHashMap<>();
    private final Map<Integer, GpsFrame> gpsSubframeCache = new java.util.HashMap<>();

    public void putOrbit(KeplerOrbit orbit) {
        orbits.put(orbitKey(orbit.constellation, orbit.svid), orbit);
    }

    public KeplerOrbit getOrbit(int constellation, int svid) {
        return orbits.get(orbitKey(constellation, svid));
    }

    public int count() {
        return orbits.size();
    }

    private static String orbitKey(int constellation, int svid) {
        return constellation + ":" + svid;
    }

    private static final class GpsFrame {
        final int firstCount;
        final int[][] slots = new int[4][];
        final long receivedNs = System.nanoTime();
        GpsFrame(int firstCount) { this.firstCount = firstCount; }
    }

    /**
     * Android GnssNavigationMessage GPS L1 C/A, 10 big-endian words of 30 bits each.
     * Only publish one coherent, healthy frame. A satellite can change data sets
     * between 30-second frames, even though its last orbit is still in the cache.
     */
    public synchronized boolean ingestGpsL1CaSubframe(int svid, int subframeId, byte[] data) {
        if (svid < 1 || svid > 32 || subframeId < 1 || subframeId > 3) return false;
        int[] words = unpackGpsWords(data);
        if (words == null) return false;
        int how = words[1];
        int nextCount = how >>> 7; // units of 6 s, time at start of next subframe
        if (((how >>> 2) & 7) != subframeId || nextCount >= 100800
                || nextCount % 5 != subframeId) return false;
        boolean alert = (how & (1 << 6)) != 0;
        int health = (words[2] >>> 2) & 63;
        int ura = (words[2] >>> 8) & 15;
        if (alert || (subframeId == 1 && (health != 0 || ura == 15))) {
            gpsSubframeCache.remove(svid);
            orbits.remove(orbitKey(RawGnssTypes.CONSTELLATION_GPS, svid));
            return false;
        }

        int frameStart = nextCount - subframeId;
        GpsFrame frame = gpsSubframeCache.get(svid);
        if (frame == null || frame.firstCount != frameStart || System.nanoTime() - frame.receivedNs > 30_000_000_000L) {
            frame = new GpsFrame(frameStart);
            gpsSubframeCache.put(svid, frame);
        }
        int[][] slots = frame.slots;
        slots[subframeId] = words;
        if (slots[1] == null || slots[2] == null || slots[3] == null) return false;
        gpsSubframeCache.remove(svid);
        KeplerOrbit orbit = decodeGpsOrbit(svid, slots[1], slots[2], slots[3]);
        if (orbit == null || Math.abs(KeplerOrbit.wrapHalfWeek(frameStart * 6 - orbit.toeSec)) > 7200
                || Math.abs(KeplerOrbit.wrapHalfWeek(frameStart * 6 - orbit.tocSec)) > 7200) return false;
        putOrbit(orbit);
        return true;
    }

    // IS-GPS-200N Table 20-XIV. Each row covers [previous D29,D30, current d1..d24].
    private static final int[] PARITY_MASKS = {
            0x2ec7cd2, 0x1763e69, 0x2bb1f34, 0x15d8f9a, 0x1aec7cd, 0x22dea27
    };

    private static int[] unpackGpsWords(byte[] sf) {
        if (sf == null || sf.length != 40) return null;
        int[] words = new int[10];
        java.nio.ByteBuffer.wrap(sf).asIntBuffer().get(words);
        // Choose the alignment once from the TLM word. Payload words do not start with a preamble.
        if (((words[0] >>> 22) & 255) != 0x8b) {
            // Backward compatibility with pre-stripped, right-aligned 24-bit captures.
            if (words[0] >>> 16 != 0x8b) return null;
            for (int word : words) if (word >>> 24 != 0) return null;
            return words;
        }
        int parity = 0;
        for (int word : words) parity |= word & 63;
        if (parity == 0) {
            // Some sources omit all parity bits and supply the de-inverted data directly.
            for (int i = 0; i < words.length; i++) words[i] = (words[i] >>> 6) & 0xffffff;
            return words;
        }
        // Check both raw polarity and HALs that already removed D30* inversion.
        int[] decoded = checkGpsParity(words, true);
        return decoded != null ? decoded : checkGpsParity(words, false);
    }

    private static int[] checkGpsParity(int[] words, boolean transmittedPolarity) {
        int[] decoded = new int[10];
        int previous = 0; // word 10 terminates each preceding subframe with D29 = D30 = 0
        for (int i = 0; i < words.length; i++) {
            int data = (words[i] >>> 6) & 0xffffff;
            if (transmittedPolarity && (previous & 1) != 0) data ^= 0xffffff;
            int source = (previous << 24) | data;
            int parity = 0;
            for (int mask : PARITY_MASKS) parity = (parity << 1) | (Integer.bitCount(source & mask) & 1);
            if ((words[i] & 63) != parity) return null;
            previous = parity & 3;
            if ((i == 1 || i == 9) && previous != 0) return null;
            decoded[i] = data;
        }
        return decoded;
    }

    private static long bitsFromWords(int[] sf, int startWord, int startBitIn24, int length, boolean signed) {
        long val = 0;
        int remaining = length;
        int wIdx = startWord;
        int bIdx = startBitIn24; // 0 = MSB of 24-bit word
        while (remaining > 0) {
            int w = sf[wIdx - 1];
            int avail = 24 - bIdx;
            int take = Math.min(remaining, avail);
            int shift = avail - take;
            int mask = (1 << take) - 1;
            val = (val << take) | ((w >>> shift) & mask);
            remaining -= take;
            wIdx++;
            bIdx = 0;
        }
        if (signed) {
            long signBit = 1L << (length - 1);
            if ((val & signBit) != 0) {
                val -= (1L << length);
            }
        }
        return val;
    }

    private static KeplerOrbit decodeGpsOrbit(int svid, int[] sf1, int[] sf2, int[] sf3) {

        int iode2 = (int) bitsFromWords(sf2, 3, 0, 8, false);
        int iode3 = (int) bitsFromWords(sf3, 10, 0, 8, false);
        int iodcLow = (int) bitsFromWords(sf1, 8, 0, 8, false);
        if (iode2 != iode3 || iode2 != iodcLow) return null;

        double toc = bitsFromWords(sf1, 8, 8, 16, false) * 16.0;
        double af2 = bitsFromWords(sf1, 9, 0, 8, true) * Math.scalb(1.0, -55);
        double af1 = bitsFromWords(sf1, 9, 8, 16, true) * Math.scalb(1.0, -43);
        double af0 = bitsFromWords(sf1, 10, 0, 22, true) * Math.scalb(1.0, -31);

        double crs = bitsFromWords(sf2, 3, 8, 16, true) * Math.scalb(1.0, -5);
        double deltaN = bitsFromWords(sf2, 4, 0, 16, true) * Math.scalb(1.0, -43) * Math.PI;
        long m0Hi = bitsFromWords(sf2, 4, 16, 8, false);
        long m0Lo = bitsFromWords(sf2, 5, 0, 24, false);
        double m0 = ((int) ((m0Hi << 24) | m0Lo)) * Math.scalb(1.0, -31) * Math.PI;
        double cuc = bitsFromWords(sf2, 6, 0, 16, true) * Math.scalb(1.0, -29);
        long eHi = bitsFromWords(sf2, 6, 16, 8, false);
        long eLo = bitsFromWords(sf2, 7, 0, 24, false);
        double e = ((eHi << 24) | eLo) * Math.scalb(1.0, -33);
        double cus = bitsFromWords(sf2, 8, 0, 16, true) * Math.scalb(1.0, -29);
        long sqAHi = bitsFromWords(sf2, 8, 16, 8, false);
        long sqALo = bitsFromWords(sf2, 9, 0, 24, false);
        double sqrtA = ((sqAHi << 24) | sqALo) * Math.scalb(1.0, -19);
        double toe = bitsFromWords(sf2, 10, 0, 16, false) * 16.0;

        double cic = bitsFromWords(sf3, 3, 0, 16, true) * Math.scalb(1.0, -29);
        long om0Hi = bitsFromWords(sf3, 3, 16, 8, false);
        long om0Lo = bitsFromWords(sf3, 4, 0, 24, false);
        double omega0 = ((int) ((om0Hi << 24) | om0Lo)) * Math.scalb(1.0, -31) * Math.PI;
        double cis = bitsFromWords(sf3, 5, 0, 16, true) * Math.scalb(1.0, -29);
        long i0Hi = bitsFromWords(sf3, 5, 16, 8, false);
        long i0Lo = bitsFromWords(sf3, 6, 0, 24, false);
        double i0 = ((int) ((i0Hi << 24) | i0Lo)) * Math.scalb(1.0, -31) * Math.PI;
        double crc = bitsFromWords(sf3, 7, 0, 16, true) * Math.scalb(1.0, -5);
        long wHi = bitsFromWords(sf3, 7, 16, 8, false);
        long wLo = bitsFromWords(sf3, 8, 0, 24, false);
        double omega = ((int) ((wHi << 24) | wLo)) * Math.scalb(1.0, -31) * Math.PI;
        double omegaDot = bitsFromWords(sf3, 9, 0, 24, true) * Math.scalb(1.0, -43) * Math.PI;
        double idot = bitsFromWords(sf3, 10, 8, 14, true) * Math.scalb(1.0, -43) * Math.PI;

        if (sqrtA < 5000.0 || sqrtA > 5300.0 || e < 0.0 || e > 0.1
                || toe >= 604800.0 || toc >= 604800.0) return null;
        return new KeplerOrbit(
                RawGnssTypes.CONSTELLATION_GPS, svid, toe, toc,
                sqrtA, e, i0, omega0, omega, m0, deltaN, idot, omegaDot,
                cuc, cus, crc, crs, cic, cis, af0, af1, af2);
    }

    /** Convert WGS-84 (latDeg, lonDeg, altM) to ECEF [X, Y, Z] meters. */
    public static double[] llaToEcef(double latDeg, double lonDeg, double altM) {
        double lat = Math.toRadians(latDeg);
        double lon = Math.toRadians(lonDeg);
        double sinLat = Math.sin(lat);
        double cosLat = Math.cos(lat);
        double sinLon = Math.sin(lon);
        double cosLon = Math.cos(lon);
        double n = WGS84_A / Math.sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
        return new double[]{
                (n + altM) * cosLat * cosLon,
                (n + altM) * cosLat * sinLon,
                (n * (1.0 - WGS84_E2) + altM) * sinLat
        };
    }

    /** Rotate an ECEF delta vector [dx, dy, dz] into local East-North-Up [dE, dN, dU] at (latDeg, lonDeg). */
    public static double[] ecefDeltaToEnu(double dx, double dy, double dz, double refLatDeg, double refLonDeg) {
        double lat = Math.toRadians(refLatDeg);
        double lon = Math.toRadians(refLonDeg);
        double sinLat = Math.sin(lat);
        double cosLat = Math.cos(lat);
        double sinLon = Math.sin(lon);
        double cosLon = Math.cos(lon);
        double e = -sinLon * dx + cosLon * dy;
        double n = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz;
        double u = cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz;
        return new double[]{e, n, u};
    }

    /** Compute ENU unit line-of-sight vector [eE, eN, eU] from Base to Satellite. */
    public static double[] computeEnuLosUnitVector(
            RawGnssTypes.SatObs obs, double refLatDeg, double refLonDeg, double refAltM) {
        if (obs.hasExactSatEcef) {
            double[] refEcef = llaToEcef(refLatDeg, refLonDeg, refAltM);
            double[] enu = ecefDeltaToEnu(
                    obs.satX - refEcef[0],
                    obs.satY - refEcef[1],
                    obs.satZ - refEcef[2],
                    refLatDeg, refLonDeg);
            double norm = Math.sqrt(enu[0] * enu[0] + enu[1] * enu[1] + enu[2] * enu[2]);
            if (norm > 1.0) {
                return new double[]{enu[0] / norm, enu[1] / norm, enu[2] / norm};
            }
        }
        // Fallback to baseband GnssStatus Azimuth/Elevation
        double el = Math.toRadians(obs.elevationDeg);
        double az = Math.toRadians(obs.azimuthDeg);
        double cosEl = Math.cos(el);
        return new double[]{
                cosEl * Math.sin(az),
                cosEl * Math.cos(az),
                Math.sin(el)
        };
    }
}
