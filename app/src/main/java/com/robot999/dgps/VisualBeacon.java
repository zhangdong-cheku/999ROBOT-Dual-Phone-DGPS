package com.robot999.dgps;

import java.nio.ByteBuffer;

/** Foreground-only ring target. All dimensions refer to the outer black diameter. */
public final class VisualBeacon {
    private VisualBeacon() {}

    // Inner to outer radii. The unequal band widths identify this specific target.
    static final double[] EDGES = {.14, .32, .60, .80, 1.0};
    private static final double[] CROSSINGS = {.10, .20, .34, .43, .57, .66, .80, .90};
    private static final int[] LEVELS = {130, 76, 182};
    private static final int RAYS = 16;

    static final class Hit {
        final double x, y, diameter, axisRatio, fitErrorPx;
        final double seedX, seedY;
        Hit(double x, double y, double diameter, double axisRatio) {
            this(x,y,diameter,axisRatio,0,x,y);
        }
        Hit(double x, double y, double diameter, double axisRatio, double error, double seedX, double seedY) {
            this.fitErrorPx=error;
            this.seedX=seedX;
            this.seedY=seedY;
            this.x = x;
            this.y = y;
            this.diameter = diameter;
            this.axisRatio = axisRatio;
        }

        double range(double scale, double focalPixels, double widthM) {
            double value = (Double.isFinite(scale) ? scale : focalPixels * widthM) / diameter;
            return value >= .10 && value <= 10 ? value : Double.NaN;
        }
    }

    /** Scan the luminance plane in-place. No conversion to RGB or network transfer. */
    static Hit detect(ByteBuffer plane, int w, int h, int stride, int pixel) {
        if (plane == null || w < 64 || h < 64 || pixel < 1 || stride < (long) w * pixel ||
                (long) (h - 1) * stride + (long) (w - 1) * pixel >= plane.remaining()) return null;
        ByteBuffer y = plane.slice();
        int[] edges = new int[10];
        int checks = 0;
        int shortSide = Math.min(w, h);
        // The optical-axis restriction also keeps radial distortion small.
        for (int level : LEVELS) {
            for (int row = h / 2 - shortSide / 5; row < h / 2 + shortSide / 5; row += 2) {
                int base = row * stride;
                boolean dark = false;
                int n = 0;
                for (int x = 0; x < w; x++) {
                    boolean next = (y.get(base + x * pixel) & 255) < level;
                    if (next == dark) continue;
                    dark = next;
                    if (n == 10) {
                        System.arraycopy(edges, 2, edges, 0, 8);
                        n = 8;
                    }
                    edges[n++] = x;
                    if (n != 10) continue;
                    int d = x - edges[0];
                    if (d < 48 || d > .80 * shortSide) continue;
                    double cx = (edges[0] + x - 1) * .5;
                    if (Math.abs(cx - (w - 1) * .5) > shortSide * .20) continue;
                    int i = 0;
                    while (i < 8 && Math.abs(edges[i + 1] - edges[0] - d * CROSSINGS[i]) < 1 + d * .025) i++;
                    if (i < 8) continue;
                    // Recenter on the black core using a perpendicular scan.
                    int col = (int) Math.round(cx) * pixel;
                    int a = row, b = row;
                    while (a > 0 && row - a < d / 5 && (y.get(a * stride + col) & 255) < level) a--;
                    while (b < h - 1 && b - row < d / 5 && (y.get(b * stride + col) & 255) < level) b++;
                    if (Math.abs(b - a - 1 - .14 * d) > 1 + .035 * d) continue;
                    if (++checks > 48) return null;
                    Hit hit = validate(y, stride, pixel, w, h, cx, .5 * (a + b), d * .5);
                    if (hit != null) return hit;
                }
            }
        }
        return null;
    }

    private static double sample(ByteBuffer y, int stride, int pixel, double x, double row) {
        int left = (int) x, top = (int) row;
        double u = x - left, v = row - top;
        int i = top * stride + left * pixel;
        return (1 - v) * ((1 - u) * (y.get(i) & 255) + u * (y.get(i + pixel) & 255))
                + v * ((1 - u) * (y.get(i + stride) & 255) + u * (y.get(i + stride + pixel) & 255));
    }

    private static Hit validate(ByteBuffer y, int stride, int pixel, int w, int h, double x, double cy, double r) {
        // Keep the full search, white margin and bilinear neighbours inside the image.
        double limit = 1.26 * r + 2;
        if (x < limit || x + limit >= w || cy < limit || cy + limit >= h) return null;
        double[] radii = new double[RAYS];
        double[][] crossings=new double[RAYS][EDGES.length];
        double mean = 0, min = Double.MAX_VALUE, max = 0, c2 = 0, s2 = 0;
        for (int i = 0; i < RAYS; i++) {
            double angle = 2 * Math.PI * i / RAYS;
            double u = Math.cos(angle), v = Math.sin(angle);
            double black = sample(y, stride, pixel, x + .46 * r * u, cy + .46 * r * v);
            double white = sample(y, stride, pixel, x + .23 * r * u, cy + .23 * r * v);
            if (white - black < 60) return null;
            double level = .5 * (black + white);
            // Find a dark-to-light edge on each ray with subpixel interpolation.
            double last = 255, radius = 0;
            for (double t = .81 * r; t <= 1.15 * r; t += .5) {
                double lum = sample(y, stride, pixel, x + t * u, cy + t * v);
                if (last < level && lum >= level) {
                    radius = t - .5 * (lum - level) / (lum - last);
                    break;
                }
                last = lum;
            }
            if (radius == 0) return null;
            // White margin, all internal transitions and polarity must be present.
            for (int j = 0; j < EDGES.length; j++) {
                double lo = (EDGES[j] - .065) * radius;
                double hi = (EDGES[j] + .065) * radius;
                double a = sample(y, stride, pixel, x + lo * u, cy + lo * v);
                double b = sample(y, stride, pixel, x + hi * u, cy + hi * v);
                if ((j % 2 == 0 ? b - a : a - b) < 32 || (a-level)*(b-level)>0) return null;
                // Sub-pixel edge on every ring, not just the outer silhouette.
                double left=lo, right=hi;
                for (int step=0;step<7;step++) {
                    double mid=(left+right)*.5;
                    double z=sample(y,stride,pixel,x+mid*u,cy+mid*v);
                    if ((z<level)==(a<level)) left=mid; else right=mid;
                }
                crossings[i][j]=(left+right)*.5;
            }
            radii[i] = radius;
            if (i < RAYS / 2) continue;
            if (Math.abs(radius - radii[i - RAYS / 2]) > 1.8 + r * .04) return null;
            double diameter = radius + radii[i - RAYS / 2];
            min = Math.min(min, diameter);
            max = Math.max(max, diameter);
            mean += diameter;
            c2 += diameter * Math.cos(2 * angle);
            s2 += diameter * Math.sin(2 * angle);
        }
        if (min / max < .90) return null;
        // Frontal disk projection: the major axis is less sensitive to mild tilt.
        mean *= 2.0 / RAYS;
        double amplitude = Math.hypot(c2, s2) * 4.0 / RAYS;
        double ratio = (mean - amplitude) / (mean + amplitude);
        if (ratio < .93 || mean + amplitude < 48) return null;
        // Weak-perspective approximation for the existing near-frontal target.
        // Midpoints move approximately with radius squared. Regress to zero
        // radius to separate the centre from a small perspective displacement.
        double dx=0, dy=0, sumError=0;
        for (int i=0;i<RAYS/2;i++) {
            double sx=0,sy=0,sxx=0,sxy=0;
            for (int j=0;j<EDGES.length;j++) {
                double a=crossings[i][j], b=crossings[i+RAYS/2][j];
                double dev=(a+b)-(radii[i]+radii[i+RAYS/2])*EDGES[j];
                if (Math.abs(dev)>1.45+.013*mean) return null;
                sumError+=dev*dev;
                double v=EDGES[j]*EDGES[j], m=(a-b)*.5;
                sx+=v; sy+=m; sxx+=v*v; sxy+=v*m;
            }
            double z=(sy*sxx-sx*sxy)/(EDGES.length*sxx-sx*sx);
            dx+=z*Math.cos(2*Math.PI*i/RAYS)*4/RAYS;
            dy+=z*Math.sin(2*Math.PI*i/RAYS)*4/RAYS;
        }
        if (Math.hypot(dx,dy)>1.6+.02*r) return null;
        double error=Math.sqrt(sumError*2/(RAYS*EDGES.length));
        if (error>.85+.008*mean) return null;
        return new Hit(x+dx,cy+dy,mean+amplitude,ratio,error,x,cy);
    }

    /** Android sensor axes in the natural orientation. YUV frames are not mirrored. */
    static double[] deviceRay(double u, double v, int orientation, boolean front) {
        if (orientation < 0 || orientation >= 360 || orientation % 90 != 0 ||
                !Double.isFinite(u) || !Double.isFinite(v) || Math.hypot(u, v) > .24) return null;
        double a = Math.toRadians(orientation);
        double x = Math.cos(a) * u - Math.sin(a) * v;
        double y = Math.sin(a) * u + Math.cos(a) * v;
        double k = 1 / Math.sqrt(1 + x * x + y * y);
        return new double[]{(front ? -x : x) * k, -y * k, front ? k : -k};
    }

    /** Reject transient detections, long gaps and stale calibration attempts. */
    static final class Track {
        private long lastNs;
        private int count, still;
        private double lastD, lastX, lastY, averageD;

        boolean accept(Hit hit, long ns) {
            if (hit == null || ns <= lastNs) {
                count = 0;
                return false;
            }
            if (ns - lastNs > 450_000_000L || Math.abs(lastD - hit.diameter) > .12 * hit.diameter ||
                    Math.hypot(lastX - hit.x, lastY - hit.y) > .5 * hit.diameter) count = 0;
            if (count == 0 || Math.abs(lastD - hit.diameter) > .015 * hit.diameter ||
                    Math.hypot(lastX - hit.x, lastY - hit.y) > .06 * hit.diameter) still = 0;
            still++;
            averageD = still == 1 ? hit.diameter : .5 * (averageD + hit.diameter);
            lastNs = ns;
            lastD = hit.diameter;
            lastX = hit.x;
            lastY = hit.y;
            return ++count >= 3;
        }

        double calibratedScale(double distanceM, long nowNs) {
            if (count < 4 || still < 4 || nowNs < lastNs || nowNs - lastNs > 350_000_000L ||
                    !(distanceM >= .10 && distanceM <= 10) ||
                    Math.abs(averageD - lastD) > .012 * lastD) return Double.NaN;
            return distanceM * averageD;
        }
    }
}
