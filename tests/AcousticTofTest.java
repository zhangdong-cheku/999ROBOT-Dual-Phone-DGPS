package com.robot999.dgps;

import java.util.Random;

public final class AcousticTofTest {
    private static void emit(short[] data, int t, boolean up, double gain) {
        short[] signal = AcousticTof.chirp(up);
        for (int i = 0; i < signal.length; i++) data[t + i] += (short) (gain * signal[i]);
    }

    private static short[] noise(int seed) {
        Random r = new Random(seed);
        short[] pcm = new short[36000];
        for (int i = 0; i < pcm.length; i++) pcm[i] = (short) (r.nextGaussian() * 60);
        return pcm;
    }

    public static void main(String[] args) {
        int rate = AcousticTof.RATE;
        assert AcousticTof.continuousClock(24005, 500_000_000L);
        assert !AcousticTof.continuousClock(23760, 500_000_000L);
        assert !AcousticTof.continuousClock(0, 0);
        for (double meters : new double[]{.50, 2.1, 6.7}) {
            for (double gap : new double[]{.23, .37, .50}) {
                short[] rover = noise(7), base = noise(33);
                int a = 2851, b = 4729; // independent record starts
                double dt = (meters - .08) / 343;
                emit(rover, a, true, 1.8);
                emit(rover, a + (int) Math.round(rate * (gap + dt) * 1.00012), false, .12);
                emit(base, b, true, -.17);
                emit(base, b + (int) Math.round(rate * (gap - dt) * .9999), false, 1.2);
                AcousticTof.Estimate est = AcousticTof.solve(AcousticTof.interval(rover, rover.length),
                        AcousticTof.interval(base, base.length));
                assert est != null && Math.abs(est.meters - meters) < .04 && est.sigma >= .20;
            }
        }
        short[] pcm = noise(17);
        assert AcousticTof.interval(pcm, pcm.length) == null;
        emit(pcm, 3110, true, 1);
        assert AcousticTof.interval(pcm, pcm.length) == null;
        emit(pcm, 18000, false, 1);
        emit(pcm, 18270, false, .95); // severe reflection
        assert AcousticTof.interval(pcm, pcm.length) == null;
        // An earlier weak direct signal followed by a dominant reflection.
        short[] shadow = noise(23);
        emit(shadow, 3000, true, .46);
        emit(shadow, 3240, true, 1);
        emit(shadow, 21000, false, 1);
        AcousticTof.Interval amb = AcousticTof.interval(shadow, shadow.length);
        assert amb == null : "false gap " + amb.samples + " samples (direct 18000)";
        // A *later* weak echo does not hide the first arrival.
        short[] clear = noise(23);
        emit(clear, 3000, true, 1);
        emit(clear, 3240, true, .46);
        emit(clear, 21000, false, 1);
        AcousticTof.Interval reliable = AcousticTof.interval(clear, clear.length);
        assert reliable != null && Math.abs(reliable.samples - 18000) <= 1;
        assert AcousticTof.solve(new AcousticTof.Interval(12800, .84), new AcousticTof.Interval(17000, .78)) == null;
        assert AcousticTof.solve(new AcousticTof.Interval(21000, .84), new AcousticTof.Interval(16000, .78)) == null;
        assert AcousticTof.solve(new AcousticTof.Interval(17000, .84), new AcousticTof.Interval(16500, Double.NaN)) == null;
        System.out.println("[PASS] Acoustic ToF: clocks, jitter, room echo, noise and distance gates");
    }
}
