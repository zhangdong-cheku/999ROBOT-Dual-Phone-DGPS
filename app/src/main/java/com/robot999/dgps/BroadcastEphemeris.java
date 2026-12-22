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
    private final Map<Integer, byte[][]> gpsSubframeCache = new ConcurrentHashMap<>();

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

    /**
     * Ingest Android GnssNavigationMessage (GPS L1 C/A 40-byte parity-stripped subframes 1, 2, 3).
     * Returns true when a complete ephemeris set is assembled for that SVID.
     */
    public boolean ingestGpsL1CaSubframe(int svid, int subframeId, byte[] data) {
        if (data == null || data.length < 40 || subframeId < 1 || subframeId > 3) return false;
        byte[][] slots = gpsSubframeCache.computeIfAbsent(svid, k -> new byte[4][]);
        slots[subframeId] = data.clone();
        if (slots[1] == null || slots[2] == null || slots[3] == null) return false;

        int iode2 = uBits(slots[2], 60, 8);
        int iode3 = uBits(slots[3], 270 - 24, 8); // word 10 start = bit 216 in 24-bit stripped payload
        // Android GPS L1 C/A data array holds 10 words x 4 bytes (30-bit or 24-bit stripped per word):
        // Use standard Android GnssNavigationMessage 40-byte layout (10 big-endian 32-bit words, lower 24 data bits valid)
        KeplerOrbit parsed = decodeAndroidGps40ByteSubframes(svid, slots[1], slots[2], slots[3]);
        if (parsed != null) {
            putOrbit(parsed);
            return true;
        }
        return iode2 == iode3 && false;
    }

    private static int word24(byte[] sf, int wordIndex1Based) {
        int off = (wordIndex1Based - 1) * 4;
        int w = ((sf[off] & 0xFF) << 24)
                | ((sf[off + 1] & 0xFF) << 16)
                | ((sf[off + 2] & 0xFF) << 8)
                | (sf[off + 3] & 0xFF);
        // Android GnssNavigationMessage places the 24 parity-stripped data bits in bits [29..6] or [23..0] depending on HAL
        // Detect via TLM preamble 0x8B (10001011b) in word 1
        if (((w >>> 22) & 0xFF) == 0x8B) {
            return (w >>> 6) & 0xFFFFFF;
        }
        return w & 0xFFFFFF;
    }

    private static long bitsFromWords(byte[] sf, int startWord, int startBitIn24, int length, boolean signed) {
        long val = 0;
        int remaining = length;
        int wIdx = startWord;
        int bIdx = startBitIn24; // 0 = MSB of 24-bit word
        while (remaining > 0) {
            int w = word24(sf, wIdx);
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

    private static int uBits(byte[] buf, int bitOffset, int len) {
        int v = 0;
        for (int i = 0; i < len; i++) {
            int byteIdx = (bitOffset + i) >>> 3;
            int bitIdx = 7 - ((bitOffset + i) & 7);
            if (byteIdx < buf.length) {
                v = (v << 1) | ((buf[byteIdx] >>> bitIdx) & 1);
            }
        }
        return v;
    }

    private static KeplerOrbit decodeAndroidGps40ByteSubframes(int svid, byte[] sf1, byte[] sf2, byte[] sf3) {
        int pre1 = (word24(sf1, 1) >>> 16) & 0xFF;
        int pre2 = (word24(sf2, 1) >>> 16) & 0xFF;
        int pre3 = (word24(sf3, 1) >>> 16) & 0xFF;
        if (pre1 != 0x8B || pre2 != 0x8B || pre3 != 0x8B) return null;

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

        if (sqrtA < 2000.0 || sqrtA > 8000.0 || e < 0.0 || e > 0.1) return null;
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
