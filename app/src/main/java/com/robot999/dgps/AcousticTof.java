package com.robot999.dgps;

/** Two-way acoustic time of flight. A (up sweep) is emitted by Rover, B by Base. */
final class AcousticTof {
    static final int RATE = 48000;
    static final int LENGTH = 1152; // 24 ms, gentle raised-cosine edges
    private static final short[] A = chirp(true), B = chirp(false);

    static boolean continuousClock(long frames, long nanos) {
        if (nanos < 150_000_000L || frames <= 0) return false;
        double expected = RATE * (nanos * 1e-9);
        return Math.abs(frames - expected) <= expected * .001 + 2;
    }

    static short[] chirp(boolean up) {
        short[] data = new short[LENGTH];
        double start = up ? 1600 : 6400, stop = up ? 6400 : 1600;
        for (int i = 0; i < LENGTH; i++) {
            double edge = Math.min(1, Math.min(i, LENGTH - 1 - i) / 144.0);
            double phase = 2 * Math.PI * i / RATE * (start + .5 * (stop - start) * i / LENGTH);
            data[i] = (short) Math.round(3900 * (.5 - .5 * Math.cos(Math.PI * edge)) * Math.sin(phase));
        }
        return data;
    }

    private static final class Peak {
        final int sample;
        final double score;
        Peak(int sample, double score) { this.sample = sample; this.score = score; }
    }

    // Local peak-to-mean ratio on the decimated absolute correlation envelope.
    private static double sharpness(double[] scores, int center) {
        final int radius = 16;
        double sum = 0;
        for (int i = center - radius; i <= center + radius; i++) sum += scores[i];
        return scores[center] * (2 * radius + 1) / sum;
    }

    private static Peak match(short[] pcm, int count, short[] ref) {
        // Decimated normalized matched filter. 16 kHz remains above twice the sweep bandwidth.
        final int step = 3;
        double energy = 0;
        for (int i = 0; i < LENGTH; i += step) energy += ref[i] * ref[i];
        double best = 0;
        int index = -1;
        double[] strengths = new double[(count - LENGTH) / step + 1];
        for (int t = 0; t + LENGTH <= count; t += step) {
            long dot = 0, power = 0;
            for (int i = 0; i < LENGTH; i += step) {
                int x = pcm[t+i];
                dot += x * ref[i];
                power += x * x;
            }
            if (power < (LENGTH / step) * 12 * 12) continue;
            double score = Math.abs(dot) / Math.sqrt(power * energy);
            strengths[t / step] = score;
            if (score > best) { best = score; index = t; }
        }
        if (best < .29 || index < 96 || index + LENGTH + 96 > count) return null;
        // A comparable delayed or earlier copy cannot identify the direct path reliably.
        double minSharpness = .85 * sharpness(strengths, index / step);
        for (int i = 0; i < strengths.length; i++) {
            if (Math.abs(i * step - index) > 36 && strengths[i] > .66 * best) return null;
            // BeepBeep §5.2: the strongest echo can arrive after a weaker direct peak.
            // Veto the ambiguity instead of inventing a corrected arrival timestamp.
            if (i * step >= 96 && i * step < index - 36 && strengths[i] >= Math.max(.29, .38 * best)
                    && strengths[i] >= strengths[i-1] && strengths[i] >= strengths[i+1]
                    && sharpness(strengths, i) >= minSharpness) return null;
        }
        int clipped = 0;
        for (int i = index; i < index + LENGTH; i++) if (Math.abs((int) pcm[i]) >= 32500) clipped++;
        if (clipped > LENGTH / 100) return null;
        int refined = index;
        long highest = 0;
        for (int t = index - 6; t <= index + 6; t++) {
            long dot = 0;
            for (int i = 0; i < LENGTH; i++) dot += pcm[t+i] * ref[i];
            if (Math.abs(dot) > highest) { highest = Math.abs(dot); refined = t; }
        }
        return new Peak(refined, best);
    }

    static final class Interval {
        final int samples;
        final double quality;
        Interval(int samples, double quality) { this.samples = samples; this.quality = quality; }
        boolean valid() {
            return samples >= RATE * .13 && samples <= RATE * .60 && quality >= .29 && quality <= 1.00001;
        }
    }

    static Interval interval(short[] data, int count) {
        if (data == null || count > data.length || count < RATE / 5 || count > 2 * RATE) return null;
        Peak a = match(data, count, A);
        if (a == null) return null;
        Peak b = match(data, count, B);
        if (b == null) return null;
        Interval result = new Interval(b.sample - a.sample, Math.min(a.score, b.score));
        return result.valid() ? result : null;
    }

    static final class Estimate {
        final double meters, sigma;
        Estimate(double meters, double sigma) { this.meters = meters; this.sigma = sigma; }
    }

    static Estimate solve(Interval rover, Interval base) {
        if (rover == null || base == null || !rover.valid() || !base.valid()) return null;
        // Both intervals contain the same *actual* emission gap, including playback latency.
        // Correct for the mean local speaker-to-mic path using an uncertain 8 cm prior.
        double meters = .08 + 343.0 * (rover.samples - base.samples) / (2 * RATE);
        if (!(meters >= .25 && meters <= 9)) return null;
        double gap = Math.max(rover.samples, base.samples) / (double) RATE;
        double drift = 343 * gap * .001; // allowance for opposing ±1000 ppm clocks
        double confidence = Math.min(rover.quality, base.quality);
        // Engineering floor, not a measured confidence interval. Unknown path, temperature and echoes.
        return new Estimate(meters, Math.hypot(.20 + .16 * (1 - confidence), drift + .035 * meters));
    }
}
