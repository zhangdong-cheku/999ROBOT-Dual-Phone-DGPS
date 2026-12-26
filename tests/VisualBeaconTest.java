package com.robot999.dgps;

import java.nio.ByteBuffer;
import java.util.Random;

/** Synthetic Y planes with stride padding, subpixel centres, blur, perspective and noise. */
public final class VisualBeaconTest {
    private static final int W = 320, H = 240;
    private static final double[] TARGET = {.14, .32, .60, .80, 1.0};

    private static VisualBeacon.Hit scene(double cx, double cy, double d, double aspect,
                                           int offset, int contrast, int pixel, int defect) {
        int stride = W * pixel + 8;
        ByteBuffer y = ByteBuffer.allocate(stride * H + 4);
        y.position(4);
        Random random = new Random(8331);
        for (int row = 0; row < H; row++) {
            for (int x = 0; x < W; x++) {
                double dx = (x - cx) * 2 / d, dy = (row - cy) * 2 / d;
                double radius = Math.hypot(dx, dy / aspect);
                double white = 0;
                for (int j = 0; j < 5; j++) {
                    double edge = TARGET[j];
                    if (defect == 1 && j == 2) edge = .46;
                    double q = Math.max(0, Math.min(1, .5 + (radius - edge) * d / 4));
                    white += (j % 2 == 0 ? q : -q);
                }
                if (defect == 2 && x > cx && row < cy) white = 1;
                int lum = (int) (offset + contrast * white + random.nextGaussian() * 4);
                y.put(4 + row * stride + x * pixel, (byte) Math.max(0, Math.min(255, lum)));
            }
        }
        return VisualBeacon.detect(y, W, H, stride, pixel);
    }

    public static void main(String[] args) {
        for (int d : new int[]{52, 63, 88, 120, 160}) {
            for (int[] l : new int[][]{{14, 220}, {8, 111}, {120, 105}}) {
                VisualBeacon.Hit hit = scene(164.4, 117.2, d, .98, l[0], l[1], 2, 0);
                assert hit != null : "missed d=" + d + " contrast=" + l[1];
                assert Math.abs(hit.diameter - d) < 1.4;
                assert Math.hypot(hit.x - 164.4, hit.y - 117.2) < 1.5;
                assert Math.abs(hit.range(Double.NaN, 960, .05) - 48.0 / d) < .023;
            }
        }
        assert scene(160, 120, 34, 1, 12, 207, 1, 0) == null; // too small
        assert scene(160, 120, 80, .81, 12, 207, 1, 0) == null; // tilted
        assert scene(160, 120, 80, 1, 12, 35, 1, 0) == null; // poor contrast
        assert scene(160, 120, 80, 1, 12, 207, 1, 1) == null; // different coding
        assert scene(160, 120, 80, 1, 12, 207, 1, 2) == null; // occlusion
        assert scene(35, 120, 80, 1, 12, 207, 1, 0) == null; // partial/out of axis
        assert VisualBeacon.detect(ByteBuffer.allocate(8), W, H, W, 1) == null;
        Random noise = new Random(2193);
        byte[] pixels = new byte[W * H];
        for (int i = 0; i < 12; i++) {
            noise.nextBytes(pixels);
            assert VisualBeacon.detect(ByteBuffer.wrap(pixels), W, H, W, 1) == null;
        }

        double seed=0, refined=0;
        Random centres=new Random(197);
        int count=0;
        for (int i=0;i<60;i++) {
            double cx=130+centres.nextDouble()*60, cy=100+centres.nextDouble()*40;
            VisualBeacon.Hit h=scene(cx,cy,60+centres.nextDouble()*80,.975+.025*centres.nextDouble(),18,125,i%2+1,0);
            if(h==null) continue;
            seed+=Math.pow(h.seedX-cx,2)+Math.pow(h.seedY-cy,2);
            refined+=Math.pow(h.x-cx,2)+Math.pow(h.y-cy,2);
            count++;
        }
        System.out.printf(java.util.Locale.US,"Rings paired %d/60, centre RMSE %.4f -> %.4f px%n",
                count,Math.sqrt(seed/count),Math.sqrt(refined/count));
        assert count>=56 && refined<seed;
        VisualBeacon.Hit near = scene(160, 120, 120, 1, 15, 205, 1, 0);
        VisualBeacon.Hit far = scene(160, 120, 60, 1, 15, 205, 1, 0);
        VisualBeacon.Track track = new VisualBeacon.Track();
        assert !track.accept(near, 100_000_000L);
        assert !track.accept(near, 200_000_000L);
        assert track.accept(near, 300_000_000L);
        assert Double.isNaN(track.calibratedScale(.4, 300_000_001L));
        assert track.accept(near, 400_000_000L);
        double scale = track.calibratedScale(.4, 430_000_000L);
        assert Math.abs(far.range(scale, Double.NaN, 0) - .8) < .01;
        assert Double.isNaN(far.range(Double.NaN, Double.NaN, .05));
        assert Double.isNaN(track.calibratedScale(.4, 800_000_000L));
        assert !track.accept(far, 850_000_000L);
        assert !track.accept(null, 900_000_000L);
        for (int i = 0; i < 8; i++) {
            track.accept(new VisualBeacon.Hit(160, 120, 90 + i * 3, .99), 1_000_000_000L + i * 100_000_000L);
        }
        assert Double.isNaN(track.calibratedScale(.4, 1_720_000_000L)); // moving
        double[] rear = VisualBeacon.deviceRay(.1, .05, 90, false);
        double[] front = VisualBeacon.deviceRay(.1, .05, 270, true);
        assert rear[0] < 0 && rear[1] < 0 && rear[2] < 0;
        assert front[0] < 0 && front[1] > 0 && front[2] > 0;
        assert Math.abs(Math.hypot(Math.hypot(rear[0], rear[1]), rear[2]) - 1) < 1e-9;
        assert VisualBeacon.deviceRay(.1, .2, 12, true) == null;
        assert VisualBeacon.deviceRay(.4, .2, 0, false) == null;
        System.out.println("[PASS] Visual beacon: Y planes, shape gates, range, calibration, rays");
    }
}
