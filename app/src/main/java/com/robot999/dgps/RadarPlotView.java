package com.robot999.dgps;

import android.content.Context;
import android.graphics.*;
import android.view.View;
import java.util.*;

/**
 * Custom 2D East-North metric radar plot rendering:
 * - Auto-scaled metric range rings (0.2m up to 100m)
 * - Base Station origin [0, 0] crosshair
 * - Rover trajectory breadcrumb path
 * - Live Rover position + oriented 95% Horizontal Confidence Error Ellipse (R95 / semiMajor95 / semiMinor95)
 */
public final class RadarPlotView extends View {
    private final Paint bgPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint gridPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint textPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint pathPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint ellipseFillPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint ellipseStrokePaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint dotPaint = new Paint(Paint.ANTI_ALIAS_FLAG);

    private final Deque<float[]> trailEnu = new ArrayDeque<>();
    private static final int MAX_TRAIL = 240;
    private RawGnssTypes.BaselineSolution latest;

    public RadarPlotView(Context context) {
        super(context);
        float d = context.getResources().getDisplayMetrics().density;
        bgPaint.setColor(0xFFFFFFFF);
        gridPaint.setStyle(Paint.Style.STROKE);
        gridPaint.setStrokeWidth(1.0f * d);
        gridPaint.setColor(0xFFD5E1EC);

        textPaint.setColor(0xFF587086);
        textPaint.setTextSize(11.0f * d);
        textPaint.setTypeface(Typeface.MONOSPACE);

        pathPaint.setStyle(Paint.Style.STROKE);
        pathPaint.setStrokeWidth(2.0f * d);
        pathPaint.setColor(0xFF2563EB);

        ellipseFillPaint.setStyle(Paint.Style.FILL);
        ellipseStrokePaint.setStyle(Paint.Style.STROKE);
        ellipseStrokePaint.setStrokeWidth(1.5f * d);
    }

    public void pushSolution(RawGnssTypes.BaselineSolution sol) {
        this.latest = sol;
        if (sol != null && Double.isFinite(sol.eastM) && Double.isFinite(sol.northM)) {
            if (trailEnu.size() >= MAX_TRAIL) trailEnu.pollFirst();
            trailEnu.addLast(new float[]{(float) sol.eastM, (float) sol.northM});
        }
        invalidate();
    }

    public void clearTrail() {
        trailEnu.clear();
        latest = null;
        invalidate();
    }

    @Override
    protected void onDraw(Canvas c) {
        super.onDraw(c);
        int w = getWidth(), h = getHeight();
        float d = getResources().getDisplayMetrics().density;
        RectF card = new RectF(0, 0, w, h);
        c.drawRoundRect(card, 18 * d, 18 * d, bgPaint);

        float cx = w * 0.5f;
        float cy = h * 0.52f;
        float maxRadiusPx = Math.min(w, h) * 0.40f;

        // Auto-range metric span from trail + 95% confidence ellipse
        double maxSpanM = 0.5;
        for (float[] pt : trailEnu) {
            maxSpanM = Math.max(maxSpanM, Math.max(Math.abs(pt[0]), Math.abs(pt[1])) * 1.25);
        }
        if (latest != null) {
            maxSpanM = Math.max(maxSpanM, Math.hypot(latest.eastM, latest.northM) + latest.semiMajor95M * 1.3);
        }
        double[] niceRanges = {0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 25.0, 50.0, 100.0, 250.0, 500.0};
        double spanM = Math.max(maxSpanM, niceRanges[niceRanges.length - 1]);
        for (double nr : niceRanges) {
            if (maxSpanM <= nr) {
                spanM = nr;
                break;
            }
        }
        float pxPerMeter = (float) (maxRadiusPx / spanM);

        // Draw axes & concentric metric rings
        c.drawLine(cx - maxRadiusPx, cy, cx + maxRadiusPx, cy, gridPaint);
        c.drawLine(cx, cy - maxRadiusPx, cx, cy + maxRadiusPx, gridPaint);
        c.drawCircle(cx, cy, maxRadiusPx * 0.5f, gridPaint);
        c.drawCircle(cx, cy, maxRadiusPx, gridPaint);

        c.drawText("N (+北)", cx + 4 * d, cy - maxRadiusPx + 11 * d, textPaint);
        c.drawText("E (+东)", cx + maxRadiusPx - 42 * d, cy - 5 * d, textPaint);
        c.drawText(String.format(Locale.US, "量程 ±%.1fm", spanM), 12 * d, 18 * d, textPaint);

        // Base station origin marker [0, 0]
        dotPaint.setColor(0xFF112A40);
        c.drawCircle(cx, cy, 4.0f * d, dotPaint);
        c.drawText("Base(0,0)", cx + 6 * d, cy + 13 * d, textPaint);

        // Draw Rover breadcrumb trail
        if (trailEnu.size() >= 2) {
            Path path = new Path();
            boolean first = true;
            for (float[] pt : trailEnu) {
                float px = cx + pt[0] * pxPerMeter;
                float py = cy - pt[1] * pxPerMeter;
                if (first) {
                    path.moveTo(px, py);
                    first = false;
                } else {
                    path.lineTo(px, py);
                }
            }
            c.drawPath(path, pathPaint);
        }

        // Draw live Rover position + 95% confidence ellipse
        if (latest != null) {
            float rx = cx + (float) latest.eastM * pxPerMeter;
            float ry = cy - (float) latest.northM * pxPerMeter;
            int gradeColor = latest.grade.badgeColor;

            ellipseFillPaint.setColor((gradeColor & 0x00FFFFFF) | 0x26000000);
            ellipseStrokePaint.setColor(gradeColor);

            float aPx = Math.min(maxRadiusPx, Math.max(3 * d, (float) latest.semiMajor95M * pxPerMeter));
            float bPx = Math.min(maxRadiusPx, Math.max(3 * d, (float) latest.semiMinor95M * pxPerMeter));

            c.save();
            c.translate(rx, ry);
            // Azimuth is clockwise from North (-Y axis); rotate so +Y/-Y aligns with major axis
            c.rotate((float) latest.ellipseAzimuthDeg);
            RectF oval = new RectF(-bPx, -aPx, bPx, aPx);
            c.drawOval(oval, ellipseFillPaint);
            c.drawOval(oval, ellipseStrokePaint);
            c.restore();

            dotPaint.setColor(gradeColor);
            c.drawCircle(rx, ry, 5.5f * d, dotPaint);
        } else {
            c.drawText("等待有效位置观测或已知起点", 12 * d, h - 14 * d, textPaint);
        }
    }
}
