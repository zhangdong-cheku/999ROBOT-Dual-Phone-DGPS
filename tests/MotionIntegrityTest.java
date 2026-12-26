package com.robot999.dgps;

import java.util.Locale;
import static com.robot999.dgps.MotionIntegrity.*;

/** Deterministic regressions with synthetic observations, not phone accuracy claims. */
public final class MotionIntegrityTest {
    private static final long MS = 1_000_000L, T = 10_000 * MS;

    private static void quiet() {
        QuietWindow gate = new QuietWindow();
        FusionEngine moving = new FusionEngine(), stationary = new FusionEngine();
        moving.origin(T, 2, 0, 0);
        stationary.origin(T, 2, 0, 0);
        stationary.speed(T, 0, 0, .1);
        int old = 0, current = 0;
        long since = 0;
        for (int i = 0; i < 100; i++) {
            long t = T + i*20*MS;
            double a = .060 + .005*Math.sin(i), w = .019;
            // Legacy continuous low-vibration test on the same 50 Hz samples.
            if (a > .12 || w > .045) since = 0;
            else if (since == 0) since = t;
            if (since > 0 && t - since >= 600*MS) old++;
            if (gate.accept(t, a, w)) current++;
        }
        assert old == 70 && current == 0;
        System.out.printf("Motion: quiet flags during synthetic slow turn %d -> %d / 100%n", old, current);
        gate.clear();
        for (int i = 0; i <= 50; i++) {
            long t = T + i*20*MS;
            boolean quiet = gate.accept(t, .02, .003);
            assert quiet == (i >= 30);
            moving.motion(t, 0, 0, 0, .02, quiet, 0);
            stationary.motion(t, 0, 0, 0, .02, quiet, 0);
        }
        assert !moving.features().contains("零速");
        assert stationary.features().contains("零速");
        assert !gate.accept(T+1200*MS, .02, .003);
        assert !gate.accept(T+1220*MS, .02, Double.NaN);
        for (int i = 1; i <= 3000; i++) {
            boolean quiet = gate.accept(T+(1220+i)*MS, .02, .003);
            assert quiet == (i >= 601);
        }
        assert !gate.accept(T+4230*MS, .13, 0);
        assert !gate.accept(T+4250*MS, .01, 0);
    }

    private static float[] field(double strength, double dip) {
        return new float[]{0, (float)(strength*Math.cos(Math.toRadians(dip))),
                (float)(-strength*Math.sin(Math.toRadians(dip)))};
    }

    private static void magnetic() {
        MagneticGate gate = new MagneticGate();
        gate.model(50, 40);
        float[] up = {0, 0, 9.81f}, clean = field(50, 40), disturbed = field(50, 65);
        int old = 0, current = 0;
        for (int i = 0; i <= 50; i++) {
            long t = T + i*50*MS;
            boolean bad = i >= 20 && i < 40;
            float[] b = bad ? disturbed : clean;
            boolean ok = gate.accept(t, true, b, up, 0);
            if (bad) {
                double total = Math.hypot(b[1], b[2]);
                if (total >= 18 && total <= 80 && Math.abs(total-50) < .30*50) old++;
                if (ok) current++;
            }
            assert ok == ((i >= 10 && i < 20) || i == 50);
        }
        assert old == 20 && current == 0;
        System.out.printf("Motion: accepted disturbed magnetic samples %d -> %d / 20%n", old, current);
        // Same true field after rotating the handset 90 degrees.
        float[] sideways = {clean[2], clean[1], 0};
        assert gate.accept(T+2550*MS, true, sideways, new float[]{0,0,0,0,0,0,1,0,0}, 6);
        assert !gate.accept(T+2600*MS, true, field(58, 40), up, 0);
        assert !gate.ready();
        gate.clear();
        for (int i = 0; i <= 10; i++)
            assert gate.accept(T+i*50*MS, true, clean, up, 0) == (i == 10);
        for (int i = 11; i < 50; i++)
            assert !gate.accept(T+i*50*MS, true, disturbed, up, 0);
        assert !gate.accept(T+2500*MS, false, clean, up, 0);
        assert !gate.accept(T+2550*MS, true, clean, null, 0);
        assert !gate.accept(T+3000*MS, true, clean, up, 0);
    }

    private static double pressureReplay(boolean filtered, boolean spikes) {
        FusionEngine fusion = new FusionEngine();
        PressureGate base = new PressureGate(), rover = new PressureGate();
        double sum = 0;
        for (int i = 0; i <= 60; i++) {
            long t = T + i*100*MS;
            double b = 1000 + .012*Math.sin(i*.8);
            double r = 1001 + .015*Math.sin(i*1.2);
            if (spikes && (i == 20 || i == 40)) b += .44;
            if (spikes && (i == 31 || i == 51)) r -= .55;
            if (filtered) {
                b = base.accept(t, b);
                r = rover.accept(t, r);
            }
            if (i%5 == 0 && Double.isFinite(b)) fusion.baseBarometer(t, b);
            if (Double.isFinite(r)) fusion.barometer(t, r);
            if (i == 10) fusion.origin(t, 0, 2, .5);
            if (i > 10) {
                double err = fusion.snapshot(t).upM - .5;
                sum += err*err;
            }
        }
        assert fusion.features().contains("差压");
        return Math.sqrt(sum/50);
    }

    private static void pressure() {
        PressureGate gate = new PressureGate();
        for (int i = 0; i < 4; i++) assert Double.isNaN(gate.accept(T+i*100*MS, 1000));
        assert Double.isNaN(gate.accept(T+400*MS, 1002));
        assert Double.isNaN(gate.accept(T+400*MS, 1000));
        assert gate.accept(T+500*MS, 1000) == 1000;
        assert Double.isNaN(gate.accept(T+600*MS, 999));
        assert Double.isNaN(gate.accept(T+700*MS, 999));
        assert gate.accept(T+800*MS, 999) == 999;
        assert Double.isNaN(gate.accept(T+900*MS, Double.NaN));
        assert Double.isNaN(gate.accept(T+3000*MS, 999));
        gate.clear();
        for (int i = 0; i < 20; i++) {
            double p = 1000 - i*.02;
            double accepted = gate.accept(T+i*100*MS, p);
            assert i < 4 ? Double.isNaN(accepted) : accepted == p;
        }
        double legacy = pressureReplay(false, true), robust = pressureReplay(true, true);
        double clean = pressureReplay(false, false), cleanRobust = pressureReplay(true, false);
        System.out.printf(Locale.ROOT,
                "Motion: fusion height RMSE (m) spikes %.4f -> %.4f, clean %.4f -> %.4f%n",
                legacy, robust, clean, cleanRobust);
        assert legacy > .10 && robust < .05 && robust < legacy/3;
        assert Math.abs(clean - cleanRobust) < .02;
    }

    public static void main(String[] args) {
        quiet();
        magnetic();
        pressure();
        System.out.println("PASS: inertial energy, external speed, magnetic dip and dual pressure gates");
    }
}
