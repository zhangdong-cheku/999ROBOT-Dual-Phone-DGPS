package com.robot999.dgps;
public class BleRangeCheck {
    public static void main(String[] args) {
        long t = 1_000_000_000L, step = 100_000_000L;
        BleRange.SignalWindow signal = new BleRange.SignalWindow();
        assert !signal.add(t, t-step, -110);
        assert !signal.add(t, t+step, -58);
        assert !signal.add(t, t-6*step, -58);
        for (int i=0; i<40; i++) {
            assert signal.add(t, t, i%7 == 2 ? -87 : -66);
            assert !signal.add(t, t, -59);
            t+=step;
        }
        assert signal.estimate(t) && signal.sigma >= 5;
        assert !signal.estimate(t);
        assert !signal.calibrate(t,0);
        assert signal.calibrate(t, 2);
        assert !signal.estimate(t);
        for (int i=0; i<20; i++) {
            assert signal.add(t, t, -66);
            t+=step;
        }
        assert signal.estimate(t);
        assert Math.abs(signal.meters-2) < 1e-6;
        assert signal.sigma >= 3 && signal.sigma < 5;
        for (int i=0; i<40; i++) {
            assert signal.add(t, t, i%2==0 ? -40 : -80);
            t+=step;
        }
        assert !signal.estimate(t) && !signal.calibrate(t, 1);
        signal.clear();
        assert !signal.calibrated && !signal.estimate(t);
        System.out.println("PASS: RSSI freshness, dedup, outlier median, fit at 2m, uncertainty, update spacing, unstable signal, session reset");
    }
}