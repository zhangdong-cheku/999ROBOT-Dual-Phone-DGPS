package com.robot999.dgps;

import android.content.Context;
import android.graphics.*;
import android.view.View;
import java.util.*;

/** Local keyframe cloud and track. Coordinates never silently acquire a compass heading. */
final class VioPlot extends View {
    private final float dp;
    private final Paint pen=new Paint(Paint.ANTI_ALIAS_FLAG);
    private final ArrayDeque<float[]> trail=new ArrayDeque<>();
    private VioCamera.Cloud cloud;
    private VioTracker.Fix fix;
    private float scale,cx,cy;
    private boolean orb,relative;
    void setMode(boolean orb,boolean metric) {
        this.orb=orb;
        relative=orb && !metric;
        setContentDescription(orb?(relative?"纯视觉 X、Z 相对轨迹":"视觉惯性 X、Y 水平轨迹"):
                "地面视觉特征地图。青色轨迹，黄色关键帧，灰蓝色地面特征");
    }
    VioPlot(Context owner) {
        super(owner);
        dp=getResources().getDisplayMetrics().density;
        setBackgroundColor(0xff102a3d);
        setContentDescription("地面视觉特征地图。青色轨迹，黄色关键帧，灰蓝色地面特征");
    }
    void clear() { cloud=null; fix=null; trail.clear(); invalidate(); }
    void expire() { fix=null; invalidate(); }
    void drawFix(VioTracker.Fix f,VioCamera.Cloud updated) {
        fix=f;
        if(updated!=null) cloud=updated;
        if(f.measured()) {
            if(f.state==VioTracker.State.RELOCALIZED) trail.clear();
            if(trail.size()>=900) trail.removeFirst();
            trail.add(new float[]{(float)f.x,(float)f.y});
        }
        invalidate();
    }
    private float x(double a) { return getWidth()*.5f+((float)a-cx)*scale; }
    private float y(double a) { return getHeight()*.5f-((float)a-cy)*scale; }
    private void ink(int color,float width) { pen.setColor(color);pen.setStrokeWidth(width*dp); }
    @Override protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        int w=getWidth(),h=getHeight();
        if(w==0 || h==0) return;
        double l=-.3,r=.3,b=-.3,t=.3;
        if(cloud!=null) for(int i=0;i<cloud.keys.length;i+=2) {
            l=Math.min(l,cloud.keys[i]);r=Math.max(r,cloud.keys[i]);
            b=Math.min(b,cloud.keys[i+1]);t=Math.max(t,cloud.keys[i+1]);
        }
        boolean show=fix!=null && fix.usable();
        for(float[] q:trail) {
            l=Math.min(l,q[0]);r=Math.max(r,q[0]);b=Math.min(b,q[1]);t=Math.max(t,q[1]);
        }
        cx=(float)((l+r)*.5);cy=(float)((b+t)*.5);
        scale=(float)Math.min((w-36*dp)/(r-l+.20),(h-54*dp)/(t-b+.20));
        if(!(scale>0)) return;
        double step=Math.pow(10,Math.floor(Math.log10(75*dp/scale)));
        if(step*scale<15*dp)step*=5; else if(step*scale<28*dp)step*=2;
        ink(0xff214358,.65f);
        for(float z=x(0)%((float)step*scale);z<w;z+=step*scale)canvas.drawLine(z,0,z,h,pen);
        for(float z=y(0)%((float)step*scale);z<h;z+=step*scale)canvas.drawLine(0,z,w,z,pen);
        if(cloud!=null) {
            float[] dots=new float[cloud.points.length];
            for(int i=0;i<dots.length;i+=2){dots[i]=x(cloud.points[i]);dots[i+1]=y(cloud.points[i+1]);}
            ink(0x90699eb4,1.3f); canvas.drawPoints(dots,pen);
            ink(0xfff7bb65,1);
            for(int i=0;i<cloud.keys.length;i+=2) canvas.drawCircle(x(cloud.keys[i]),y(cloud.keys[i+1]),2.6f*dp,pen);
        }
        ink(0xff48dfc5,2);
        float[] prev=null;
        for(float[] a:trail) {
            if(prev!=null)canvas.drawLine(x(prev[0]),y(prev[1]),x(a[0]),y(a[1]),pen);
            prev=a;
        }
        ink(Color.WHITE,1); pen.setTextSize(11*dp);
        canvas.drawCircle(x(0),y(0),2*dp,pen);
        canvas.drawText("O",x(0)+4*dp,y(0)-4*dp,pen);
        if(show) {
            float px=x(fix.x),py=y(fix.y);
            ink(fix.measured()?0xff57f6d4:0xffffb151,3);
            if(Double.isFinite(fix.yaw))
                canvas.drawLine(px,py,px-(float)Math.sin(fix.yaw)*15*dp,py-(float)Math.cos(fix.yaw)*15*dp,pen);
            canvas.drawCircle(px,py,5*dp,pen);
        }
        ink(0xe6102a3d,1);canvas.drawRect(0,0,w,22*dp,pen);
        ink(0xfff7bb65,1);canvas.drawText(orb?"ORB-SLAM3":"● 关键帧",9*dp,15*dp,pen);
        ink(0xff57f6d4,1);canvas.drawText("━ 轨迹",74*dp,15*dp,pen);
        ink(0xffd2e8f0,1);canvas.drawText(relative?"相对坐标  +Z ↑":"局部坐标  +Y ↑",w-98*dp,15*dp,pen);
        canvas.drawText("每格 "+java.math.BigDecimal.valueOf(step).stripTrailingZeros().toPlainString()+(relative?" 相对单位":" m"),8*dp,h-6*dp,pen);
    }
}
