package com.robot999.dgps;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.view.View;

/** Display at full size. Changing screen size or window size requires a new calibration. */
public final class BeaconView extends View {
    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);

    public BeaconView(Context context) {
        super(context);
        setKeepScreenOn(true);
        setBackgroundColor(Color.WHITE);
        setContentDescription("基站视觉靶。量取黑圈外径，点击返回");
    }

    @Override protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        float cx = getWidth() * .5f, cy = getHeight() * .5f;
        float radius = Math.min(cx, cy) * .82f;
        for (int i = VisualBeacon.EDGES.length - 1; i >= 0; i--) {
            paint.setColor((i & 1) == 0 ? Color.BLACK : Color.WHITE);
            canvas.drawCircle(cx, cy, (float) (radius * VisualBeacon.EDGES[i]), paint);
        }
        if (cy > radius * 1.65f) {
            paint.setTextAlign(Paint.Align.CENTER);
            paint.setTextSize(cx * .075f);
            paint.setColor(0xFF263E55);
            canvas.drawText("测量最外黑圈直径 · 正对镜头", cx, cy - radius * 1.32f, paint);
            canvas.drawText("999ROBOT  ·  点击返回", cx, cy + radius * 1.4f, paint);
        }
    }
}
