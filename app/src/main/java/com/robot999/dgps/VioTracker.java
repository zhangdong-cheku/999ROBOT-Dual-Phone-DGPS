package com.robot999.dgps;

import java.util.Arrays;
import static com.robot999.dgps.VioMap.*;

/**
 * Metric SE(2) visual-inertial odometry for a rigid downward-looking camera.
 * All state lives on the camera worker. No magnetic heading, beacon or satellite
 * fix is required. World yaw is relative to the first frame, positive CCW.
 */
final class VioTracker {
    enum State { INIT, TRACK, COAST, LOST, VERIFY, RELOCALIZED, LOOP }
    static final class Fix {
        final State state;
        final long ns;
        final double x,y,yaw,sigma;
        final int inliers,features,keys,loops,relocks;
        final String message;
        Fix(State state,long ns,double x,double y,double yaw,double sigma,int inliers,int features,
            int keys,int loops,int relocks,String message) {
            this.state=state; this.ns=ns; this.x=x; this.y=y; this.yaw=yaw; this.sigma=sigma;
            this.inliers=inliers; this.features=features; this.keys=keys; this.loops=loops;
            this.relocks=relocks; this.message=message;
        }
        boolean measured() { return state==State.TRACK || state==State.LOOP || state==State.RELOCALIZED; }
        boolean usable() { return measured() || state==State.COAST; }
    }

    private final double height;
    final VioMap map;
    private final boolean extend;
    private Frame last,key,proposal;
    private VioImu.Pose lastImu,proposalImu;
    private long stamp,seen,proposedAt,lastLoopSearch;
    private int loops,relocks,fixedUntil;
    private double vx,vy,path;
    private double loopX,loopY,loopAngle;
    private long loopAt;
    private boolean freshStart;
    int revision;

    VioTracker(double height,VioMap map,boolean extend) {
        if(!(height>=.08 && height<=2.5) || map==null || (!extend && map.size()==0))
            throw new IllegalArgumentException("镜头高度或地图无效");
        this.height=height; this.map=map; this.extend=extend;
        fixedUntil=map.size(); freshStart=map.size()==0;
    }

    static double wrap(double a) { return Math.IEEEremainder(a,2*Math.PI); }
    private static double dist(double x,double y,Frame k) { return Math.hypot(x-k.x,y-k.y); }
    private static Frame frame(Match m,Feature[] p) { return new Frame(m.x,m.y,m.yaw,p); }
    private double uncertainty() {
        // Conservative model, not a surveyed error bound. A relock does not
        // erase the accumulated registration uncertainty of an existing map.
        return .045+.025*path+.001*map.size();
    }
    private Fix result(State state,long ns,double x,double y,double yaw,int n,int count,String msg) {
        return new Fix(state,ns,x,y,wrap(yaw),uncertainty(),n,count,map.size(),loops,relocks,msg);
    }
    private Fix none(State state,long ns,int count,String message) {
        return result(state,ns,Double.NaN,Double.NaN,Double.NaN,0,count,message);
    }
    void interrupt() {
        last=key=proposal=null; lastImu=proposalImu=null;
        loopAt=0; fixedUntil=map.size(); vx=vy=0;
        freshStart=map.size()==0;
    }

    static Feature[] project(VioFeatures.Point[] image,VioImu.Pose imu,int orientation,
                             double fx,double fy,double cx,double cy,double height) {
        Feature[] points=new Feature[Math.min(320,image.length)];
        int count=0;
        if(!(fx>0 && fy>0 && height>=.08 && height<=2.5)) return new Feature[0];
        for(VioFeatures.Point q:image) {
            double[] a=imu.ground((q.x-cx)/fx,(q.y-cy)/fy,orientation,height);
            if(a==null || !(Math.hypot(a[0],a[1])<2.5*height)) continue;
            points[count++]=new Feature(a[0],a[1],q.bits);
            if(count==points.length) break;
        }
        return Arrays.copyOf(points,count);
    }

    Fix update(long t,VioImu.Pose imu,Feature[] p) {
        int n=p.length;
        if(t<=seen || imu==null || (imu.ns!=0 && Math.abs(t-imu.ns)>2_000_000L)) {
            return none(State.LOST,t,n,"时间未对齐");
        }
        seen=t;
        if(last!=null && (t-stamp>480_000_000L || lastImu.segment!=imu.segment)) interrupt();
        if(last==null) {
            if(!freshStart) return recover(t,imu,p);
            if(n<28) return none(State.INIT,t,n,"请对准有纹理的地面");
            key=last=new Frame(0,0,0,p);
            lastImu=imu; stamp=t;
            return none(State.INIT,t,n,"静候第二帧确认");
        }

        // Rebase preintegration in the map frame on each visual observation.
        double dt=(t-stamp)*1e-9, angle=last.yaw-lastImu.yaw;
        double c=Math.cos(angle),s=Math.sin(angle);
        double dx=imu.px-lastImu.px-lastImu.vx*dt,dy=imu.py-lastImu.py-lastImu.vy*dt;
        double dvx=imu.vx-lastImu.vx,dvy=imu.vy-lastImu.vy;
        double ex=last.x+vx*dt+c*dx-s*dy,ey=last.y+vy*dt+s*dx+c*dy;
        double yaw=wrap(last.yaw+imu.yaw-lastImu.yaw);
        Match m=n<8?null:match(key,p);
        if(!consistent(m,ex,ey,yaw,dt) && last!=key && n>=8) m=match(last,p);
        if(!consistent(m,ex,ey,yaw,dt)) {
            if(freshStart) {
                interrupt();
                return none(State.INIT,t,n,"起点不稳定，请静止或增加纹理");
            }
            if(dt<=.32 && Math.hypot(ex-last.x,ey-last.y)<=.45 && Math.abs(wrap(yaw-last.yaw))<.8)
                return result(State.COAST,t,ex,ey,yaw,0,n,"短时惯推 · 暂停建图");
            interrupt();
            return recover(t,imu,p);
        }
        if(freshStart) {
            map.add(key); revision++; fixedUntil=1; freshStart=false;
        }
        double gain=Math.max(.70,Math.min(.97,.82+.004*m.inliers-2*m.rms));
        if(stamp==0 || dt>.2) gain=.96;
        double x=ex+gain*(m.x-ex),y=ey+gain*(m.y-ey);
        yaw=wrap(yaw+.38*wrap(m.yaw-yaw));
        double speedGain=dt>=.025?.45:.10;
        vx=(1-speedGain)*(vx+c*dvx-s*dvy)+speedGain*(x-last.x)/dt;
        vy=(1-speedGain)*(vy+s*dvx+c*dvy)+speedGain*(y-last.y)/dt;
        double speed=Math.hypot(vx,vy);
        if(speed>2) { vx*=2/speed; vy*=2/speed; }
        path+=dist(x,y,last);
        State phase=State.TRACK;
        String message=extend?"跟踪建图":"地图跟踪";
        boolean add=dist(x,y,key)>Math.max(.04,.25*height) || Math.abs(wrap(yaw-key.yaw))>.34;

        // Match non-neighbour keyframes. Never accept a loop from a single image.
        int limit=extend?Math.max(fixedUntil,map.size()-4):map.size();
        if(limit>=1 && (loopAt!=0 || t-lastLoopSearch>=360_000_000L)) {
            lastLoopSearch=t;
            Match global=map.locate(p,limit);
            if(global!=null && global.inliers>=12 && Math.hypot(global.x-x,global.y-y)<Math.min(.65,.08+.08*path)
                    && Math.abs(wrap(global.yaw-yaw))<.22) {
                double ox=global.x-x,oy=global.y-y,da=wrap(global.yaw-yaw);
                if(loopAt!=0 && t-loopAt<350_000_000L && Math.hypot(ox-loopX,oy-loopY)<.045
                        && Math.abs(wrap(da-loopAngle))<.055) {
                    boolean revisit=global.index>=0 && global.index<map.size()-4 && extend && map.size()>fixedUntil;
                    if(revisit) {
                        adjustChain(x,y,ox,oy,da);
                        phase=State.LOOP; message="回环已校正"; loops++;
                    }
                    x=global.x; y=global.y; yaw=global.yaw;
                    key=map.get(global.index);
                    add=false; loopAt=0; path=0;
                } else {
                    loopX=ox; loopY=oy; loopAngle=da; loopAt=t;
                }
            } else loopAt=0;
        }
        last=new Frame(x,y,yaw,p); stamp=t; lastImu=imu;
        if(add) {
            key=last;
            if(extend && n>=24 && m.inliers>=10 && loopAt==0 && !covered(x,y,yaw)
                    && map.size()<MAX_FRAMES) {
                map.add(key); revision++;
            }
        }
        if(extend && map.size()>=MAX_FRAMES) message="图满 · 仅跟踪";
        return result(phase,t,x,y,yaw,m.inliers,n,message);
    }

    private boolean consistent(Match m,double x,double y,double yaw,double dt) {
        return m!=null && m.inliers>=8 && m.rms<=Math.min(.045,.01+.022*height)
                && Math.abs(wrap(m.yaw-yaw))<.08+.16*dt
                && Math.hypot(m.x-x,m.y-y)<.055+dt*(freshStart?1.8:1.3)
                && dist(m.x,m.y,last)<.045+2*dt;
    }
    private boolean covered(double x,double y,double yaw) {
        for(int i=map.size()-1;i>=0;i--) {
            Frame k=map.get(i);
            if(dist(x,y,k)<.16*height && Math.abs(wrap(yaw-k.yaw))<.30) return true;
        }
        return false;
    }
    private Fix recover(long t,VioImu.Pose imu,Feature[] p) {
        Match g=p.length>=16?map.locate(p):null;
        if(g==null) {
            proposal=null;
            return none(State.LOST,t,p.length,"跟踪中断 · 回到已建图区域");
        }
        if(proposal!=null && t-proposedAt<500_000_000L && proposalImu.segment==imu.segment) {
            Match local=match(proposal,p);
            if(local!=null && local.inliers>=10 && Math.hypot(g.x-local.x,g.y-local.y)<.05
                    && Math.abs(wrap(g.yaw-local.yaw))<.06 && dist(g.x,g.y,proposal)<.045+1.8*(t-proposedAt)*1e-9
                    && Math.abs(wrap(g.yaw-proposal.yaw-imu.yaw+proposalImu.yaw))<.08) {
                key=last=frame(g,p); lastImu=imu; stamp=t;
                proposal=null; vx=vy=path=0; relocks++; fixedUntil=map.size();
                return result(State.RELOCALIZED,t,g.x,g.y,g.yaw,g.inliers,p.length,"已重定位");
            }
        }
        proposal=frame(g,p); proposalImu=imu; proposedAt=t;
        return none(State.VERIFY,t,p.length,"匹配候选 · 等待几何复核");
    }
    // Distribute a bounded SE(2) closure across the newly added chain only.
    // Keep the prior session and all previously closed segments immutable.
    private void adjustChain(double x,double y,double dx,double dy,double angle) {
        int len=map.size()-fixedUntil;
        for(int i=fixedUntil;i<map.size();i++) {
            Frame k=map.get(i);
            double w=(double)(i+1-fixedUntil)/(len+1),a=angle*w,c=Math.cos(a),s=Math.sin(a);
            double ex=x+c*(k.x-x)-s*(k.y-y)+w*dx,ey=y+s*(k.x-x)+c*(k.y-y)+w*dy;
            if(dist(ex,ey,k)>.65) continue;
            map.replacePose(i,ex,ey,wrap(k.yaw+a));
        }
        fixedUntil=map.size(); revision++;
    }
}
