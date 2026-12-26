package com.robot999.dgps;

import com.robot999.dgps.RawGnssTypes.GnssEpoch;

/** Match on GPST (wrap at midnight Sunday), never subtract the phones' boot clocks. */
final class EpochMatcher {
    private GnssEpoch base, rover;
    private long baseRx, roverRx;
    private double lastBase = Double.NaN, lastRover = Double.NaN;

    static final class Pair {
        final GnssEpoch base, rover;
        Pair(GnssEpoch b, GnssEpoch r) { base = b; rover = r; }
    }

    private static double delta(double t, double ref) {
        return Math.IEEEremainder(t - ref, 604800.0);
    }

    Pair offer(boolean fromBase, GnssEpoch epoch, long now) {
        if (epoch == null || !(epoch.gpsTowSec >= 0 && epoch.gpsTowSec < 604800)) return null;
        double t = epoch.gpsTowSec;
        if (fromBase) {
            if (now - baseRx < 3000000000L && delta(t, lastBase) <= 0.001) return null;
            lastBase = t; base = epoch; baseRx = now;
        } else {
            if (now - roverRx < 3000000000L && delta(t, lastRover) <= 0.001) return null;
            lastRover = t; rover = epoch; roverRx = now;
        }
        if (base == null || rover == null || Math.abs(baseRx - roverRx) > 1300000000L) return null;
        // The previous 1 Hz counterpart is often already in the receive queue.
        // Wait for the other phone if that frame is more than half an epoch away.
        if (Math.abs(delta(base.gpsTowSec, rover.gpsTowSec)) > 0.50) return null;
        Pair match = new Pair(base, rover);
        base = rover = null;
        return match;
    }
}
