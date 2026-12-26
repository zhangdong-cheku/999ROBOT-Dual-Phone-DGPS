package com.robot999.dgps;
public class MotionSensorsCheck {
    static void equal(double actual, double expected) {
        if (!(Math.abs(actual - expected) < 1e-12)) throw new AssertionError(actual + " != " + expected);
    }
    public static void main(String[] args) {
        long now = 6_000_000_000L;
        float[] identity = {1,0,0,0,1,0,0,0,1};
        MotionSensors.Attitudes history = new MotionSensors.Attitudes();
        double[] ray = {0, 2, 0};
        assert history.ray(now, ray) == null;
        history.add(now, identity, Math.PI/2);
        double[] projected = history.ray(now, ray);
        equal(projected[0], 1);
        equal(projected[1], 0);
        equal(projected[2], 0);
        assert history.ray(now, new double[3]) == null;
        assert history.ray(now, new double[]{0,0,Double.NaN}) == null;
        assert history.ray(now + 100_000_001L, ray) == null;
        history.add(now + 10_000_000L, null, 0);
        assert history.ray(now + 9_000_000L, ray) == null;
        assert history.ray(now + 1_000_000L, ray) != null;
        for (int i = 0; i < 300; i++) history.add(now + i * 20_000_000L, identity, 0);
        assert history.ray(now, ray) == null;
        equal(history.ray(now + 6_000_000_000L, ray)[1], 1);
        history.clear();
        assert history.ray(now + 6_000_000_000L, ray) == null;
        equal(AndroidGnssCollector.flightSeconds(21_000_000, RawGnssTypes.NANOS_PER_WEEK - 50_000_000, 0.2, 1.4), 0.0710000012);
        equal(AndroidGnssCollector.flightSeconds(600000050000000L, 599999980000000L, -0.2, -2.7), 0.0699999975);
        System.out.println("PASS: projection, bias sign, unit ray, quality gates, stale/invalid frame, ring wrap/reset, GNSS offset and TOW rollover");
    }
}