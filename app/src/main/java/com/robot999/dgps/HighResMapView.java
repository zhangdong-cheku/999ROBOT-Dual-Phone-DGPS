package com.robot999.dgps;

import android.content.Context;
import android.graphics.*;
import android.util.LruCache;
import android.view.*;
import java.io.IOException;
import java.util.*;
import java.util.concurrent.Executor;
import static com.robot999.dgps.RawGnssTypes.BaselineSolution;

/** Draw only visible pyramid tiles. Disk and PNG decoding stay off the main thread. */
final class HighResMapView extends View {
    private static final int BLUE=0xff155ced, TEAL=0xff007866, INK=0xff143145;
    private final Executor io;
    private final Paint pen=new Paint(Paint.ANTI_ALIAS_FLAG|Paint.FILTER_BITMAP_FLAG);
    private final LruCache<String,Bitmap> tiles=new LruCache<String,Bitmap>(16*1024*1024) {
        @Override protected int sizeOf(String key,Bitmap b) { return b.getAllocationByteCount(); }
    };
    private final Set<String> pending=new HashSet<>(), broken=new HashSet<>();
    private final ArrayDeque<double[]> trail=new ArrayDeque<>();
    private final ScaleGestureDetector pinch;
    private final GestureDetector drag;
    private MapArchive source;
    private volatile OnlineTiles online;
    private volatile Set<String> visibleKeys=Collections.emptySet();
    private volatile boolean foreground;
    private SiteMap m;
    private double cx,cy,scale,fit;
    private double east,north,r95;
    private boolean located,follow;
    private RouteMatcher.Result result;
    private final float dp;

    HighResMapView(Context ctx,Executor executor) {
        super(ctx);
        io=executor;
        dp=getResources().getDisplayMetrics().density;
        setBackgroundColor(0xffe4ecf1);
        setContentDescription("离线高清地图。双指缩放，拖动平移，双击放大");
        pinch=new ScaleGestureDetector(ctx,new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override public boolean onScale(ScaleGestureDetector s) {
                zoom(s.getScaleFactor(),s.getFocusX(),s.getFocusY()); return true;
            }
        });
        drag=new GestureDetector(ctx,new GestureDetector.SimpleOnGestureListener() {
            @Override public boolean onDown(MotionEvent e) {return true;}
            @Override public boolean onScroll(MotionEvent a,MotionEvent b,float dx,float dy) {
                if(!pinch.isInProgress() && scale>0) { follow=false; cx+=dx/scale; cy+=dy/scale; clamp(); }
                return true;
            }
            @Override public boolean onDoubleTap(MotionEvent e) { zoom(2,e.getX(),e.getY()); return true; }
        });
    }
    @Override public boolean onTouchEvent(MotionEvent e) {
        if(m==null) return false;
        int a=e.getActionMasked();
        getParent().requestDisallowInterceptTouchEvent(a!=MotionEvent.ACTION_UP && a!=MotionEvent.ACTION_CANCEL);
        pinch.onTouchEvent(e); drag.onTouchEvent(e);
        return true;
    }
    private void zoom(double factor,float x,float y) {
        if(scale<=0) return;
        double next=Math.max(fit,Math.min(Math.max(8,fit*2),scale*factor));
        cx+=(x-getWidth()*.5)*(1/scale-1/next);
        cy+=(y-getHeight()*.5)*(1/scale-1/next);
        scale=next; follow=false; clamp();
    }
    private void clamp() {
        if(m==null) return;
        cx=Math.max(0,Math.min(cx,m.width)); cy=Math.max(0,Math.min(cy,m.height));
        invalidate();
    }
    @Override protected void onWindowVisibilityChanged(int v) {
        super.onWindowVisibilityChanged(v);
        foreground=v==VISIBLE;
        if(foreground) invalidate();
    }
    @Override public void onVisibilityAggregated(boolean visible) {
        super.onVisibilityAggregated(visible);
        foreground=visible;
        if(!visible) visibleKeys=Collections.emptySet();
        else invalidate();
    }
    void setMap(MapArchive src,OnlineTiles net) {
        visibleKeys=Collections.emptySet();
        online=net; source=src; m=net!=null?net.map:src==null?null:src.map;
        tiles.evictAll(); pending.clear(); broken.clear();
        reset(); overview();
    }
    void retry() { broken.clear(); invalidate(); }
    void reset() {
        trail.clear(); located=false; result=null; follow=false;
        invalidate();
    }
    void overview() {
        if(m==null || getWidth()==0 || getHeight()==0) return;
        fit=.99*Math.min((double)getWidth()/m.width,(double)getHeight()/m.height);
        scale=fit; cx=m.width*.5; cy=m.height*.5; follow=false; invalidate();
    }
    void center() {
        if(m==null) return;
        follow=true;
        cx=located?m.px(east):m.baseX; cy=located?m.py(north):m.baseY;
        scale=Math.max(scale,Math.min(4,getWidth()*m.mpp/8.0));
        clamp();
    }
    @Override protected void onSizeChanged(int w,int h,int oldW,int oldH) { overview(); }

    void plot(BaselineSolution sol,RouteMatcher.Result out,boolean fresh) {
        located=sol!=null && m!=null && !m.demo && m.contains(sol.eastM,sol.northM);
        result=out;
        if(located) {
            east=sol.eastM; north=sol.northM; r95=sol.r95HorizontalM;
            if(follow) { cx=m.px(east); cy=m.py(north); }
            if(fresh) {
                while(trail.size()>=500) trail.removeFirst();
                trail.add(new double[]{east,north,out.east,out.north});
            }
        } else if(!trail.isEmpty()) trail.clear();
        invalidate();
    }
    private Bitmap fetch(int l,int x,int y) {
        String key=SiteMap.tile(l,x,y);
        Bitmap cached=tiles.get(key);
        if(cached!=null || pending.size()>=40 || broken.contains(key) || !pending.add(key)) return cached;
        final MapArchive src=source;
        final OnlineTiles net=online;
        io.execute(()->{
            if(net!=null && (net!=online || !foreground || !visibleKeys.contains(key))) {
                post(()->{ if(net==online) { pending.remove(key); if(foreground) invalidate(); } });
                return;
            }
            Bitmap decoded=null;
            try { decoded=net!=null?net.load(l,x,y):src.load(l,x,y); } catch(IOException | RuntimeException ignored) {}
            final Bitmap tile=decoded;
            post(()->{
                if(src!=source || net!=online) return;
                pending.remove(key);
                if(tile==null) broken.add(key); else tiles.put(key,tile);
                postInvalidateOnAnimation();
            });
        });
        return null;
    }

    private float x(double e) { return (float)(getWidth()*.5+(m.px(e)-cx)*scale); }
    private float y(double n) { return (float)(getHeight()*.5+(m.py(n)-cy)*scale); }
    private void ink(int color,float width) {
        pen.setColor(color); pen.setStrokeWidth(width*dp);
        pen.setStyle(width==0?Paint.Style.FILL:Paint.Style.STROKE);
    }
    private void dot(Canvas c,double e,double n,int color,float r) {
        ink(Color.WHITE,0); c.drawCircle(x(e),y(n),(r+1.5f)*dp,pen);
        ink(color,0); c.drawCircle(x(e),y(n),r*dp,pen);
    }
    private void text(Canvas c,String s,float x,float y) {
        pen.setTextSize(11*dp);
        ink(0xeaffffff,0);
        c.drawRoundRect(x-5*dp,y-13*dp,x+pen.measureText(s)+5*dp,y+4*dp,4*dp,4*dp,pen);
        ink(INK,0); c.drawText(s,x,y,pen);
    }
    private void track(Canvas c,int i,int color) {
        ink(color,2);
        double[] prev=null;
        for(double[] p:trail) {
            if(!Double.isFinite(p[i])) { prev=null; continue; }
            if(prev!=null) c.drawLine(x(prev[i]),y(prev[i+1]),x(p[i]),y(p[i+1]),pen);
            prev=p;
        }
    }
    @Override protected void onDraw(Canvas c) {
        super.onDraw(c);
        if(m==null || scale<=0 || (online!=null && !foreground)) return;
        int w=getWidth(),h=getHeight(),level=0;
        while(level<m.level && ((2<<level)*scale<=1 ||
                (2+w/((256<<level)*scale))*(2+h/((256<<level)*scale))>40)) level++;
        if(online!=null) level=Math.min(level,OnlineTiles.MAX_LEVEL);
        int size=256<<level;
        double left=cx-w*.5/scale,top=cy-h*.5/scale;
        int x0=Math.max(0,(int)(left/size)),y0=Math.max(0,(int)(top/size));
        int x1=Math.min(m.columns(level),(int)Math.ceil((left+w/scale)/size));
        int y1=Math.min(m.rows(level),(int)Math.ceil((top+h/scale)/size));
        if(online!=null) {
            Set<String> next=new HashSet<>();
            for(int i=x0;i<x1;i++) for(int j=y0;j<y1;j++) next.add(SiteMap.tile(level,i,j));
            visibleKeys=next;
        }
        c.save();
        c.clipRect((float)(-left*scale),(float)(-top*scale),(float)((m.width-left)*scale),(float)((m.height-top)*scale));
        ink(Color.WHITE,0);
        for(int i=x0;i<x1;i++) for(int j=y0;j<y1;j++) {
            Bitmap tile=fetch(level,i,j);
            if(tile==null) continue;
            float l=(float)((i*size-left)*scale),t=(float)((j*size-top)*scale);
            c.drawBitmap(tile,null,new RectF(l,t,l+(float)(size*scale)+.35f,t+(float)(size*scale)+.35f),pen);
        }
        for(SiteMap.Route route:m.routes) {
            Path path=new Path();
            path.moveTo(x(route.points[0][0]),y(route.points[0][1]));
            for(int i=1;i<route.points.length;i++) path.lineTo(x(route.points[i][0]),y(route.points[i][1]));
            ink(0x28856b00,(float)Math.max(1,route.width*scale/m.mpp/dp)); c.drawPath(path,pen);
            ink(0xcead7000,1); c.drawPath(path,pen);
        }
        track(c,0,BLUE); track(c,2,TEAL);
        if(located) {
            float radius=(float)Math.min(4.0*w,r95*scale/m.mpp);
            ink(0x25155ced,0); c.drawCircle(x(east),y(north),radius,pen);
            ink(0x90155ced,1); c.drawCircle(x(east),y(north),radius,pen);
        }
        dot(c,0,0,INK,5);
        text(c,m.demo?"示例原点":"基站",x(0)+8*dp,y(0)-7*dp);
        if(located) {
            dot(c,east,north,BLUE,5);
            if(result!=null && result.matched()) dot(c,result.east,result.north,TEAL,4);
        }
        c.restore();
        double meters=68*dp*m.mpp/scale;
        double unit=Math.pow(10,Math.floor(Math.log10(meters)));
        meters=unit*(meters/unit>=5?5:meters/unit>=2?2:1);
        float len=(float)(meters*scale/m.mpp);
        text(c,meters<1?Math.round(meters*100)+" cm":Math.round(meters)+" m",12*dp,h-14*dp);
        ink(Color.WHITE,5); c.drawLine(8*dp,h-7*dp,8*dp+len,h-7*dp,pen);
        ink(INK,2); c.drawLine(8*dp,h-7*dp,8*dp+len,h-7*dp,pen);
        if(online!=null || source.attribution.contains("OpenStreetMap")) {
            String credit="© OpenStreetMap contributors";
            text(c,credit,w-pen.measureText(credit)-9*dp,h-10*dp);
        }
        text(c,"↑ 北",w-36*dp,21*dp);
        text(c,m.demo?"示例 · 无现场定位":broken.isEmpty()?"蓝  原轨迹    绿  约束后":"部分瓦片不可用",12*dp,21*dp);
    }
}
