package com.robot999.dgps;

import java.util.ArrayDeque;

/**
 * Magnetometer-free inertial propagation for a rigid, downward-looking camera.
 * Every time is elapsed realtime in ns. A segment starts with a stationary
 * alignment. An interruption invalidates the integral, not just the latest sample.
 */
final class VioImu {
    private static final double G = 9.80665;
    private static final long GAP = 60_000_000L, MAX_AGE = 500_000_000L;
    private static final int CAPACITY = 160;

    /** Immutable snapshot. x,y are horizontal axes in the initial levelled device frame. */
    static final class Pose {
        final long ns;
        final int segment;
        final double yaw, ax, ay;
        // For consecutive poses a,b use b.p-a.p-a.v*dt. Not standalone odometry.
        final double vx, vy, px, py;
        private final double nx, ny, nz, horizontal;

        Pose(double yaw, double ax, double ay) {
            this(yaw,ax,ay,0,0,1);
        }

        Pose(double yaw, double ax, double ay, double nx, double ny, double nz) {
            this(0,0,yaw,ax,ay,0,0,0,0,new Vec(nx,ny,nz).unit());
        }

        private Pose(long t, int segment, double yaw, double ax, double ay,
                     double vx, double vy, double px, double py, Vec up) {
            this.ns=t;
            this.segment=segment;
            this.yaw=yaw;
            this.ax=ax;
            this.ay=ay;
            this.vx=vx;
            this.vy=vy;
            this.px=px;
            this.py=py;
            nx=up.x; ny=up.y; nz=up.z;
            horizontal=Math.hypot(ny,nz);
        }

        /**
         * Original back camera YUV axes (u right, v down), normalized with the
         * matching intrinsics. No display rotation and no additional yaw here.
         * Returns [right,forward] metres relative to the lens's vertical foot.
         */
        double[] ground(double u, double v, int sensorOrientation, double height) {
            if (!(nz >= .40 && horizontal > .39 && Math.abs(u) <= 2 && Math.abs(v) <= 2
                    && height >= .03 && height <= 10)) return null;
            double x,y;
            switch (sensorOrientation) {
                case 0: x=u; y=-v; break;
                case 90: x=-v; y=-u; break;
                case 180: x=-u; y=v; break;
                case 270: x=v; y=u; break;
                default: return null;
            }
            // Intersect ray (x,y,-1) with n·p=-height. Suppress near-horizon
            // rays because their distances diverge under tiny pitch errors.
            double down=nz-nx*x-ny*y;
            if (!(down > .36*Math.sqrt(1+x*x+y*y))) return null;
            double k=height/(down*horizontal);
            // Right = normalized projection of device +X. Forward = up cross right.
            return new double[]{(x+nx*down)*k,(nz*y+ny)*k};
        }
    }

    private static final class Vec {
        static final Vec ZERO=new Vec(0,0,0);
        final double x,y,z;
        Vec(double x,double y,double z) { this.x=x; this.y=y; this.z=z; }
        Vec add(Vec other, double scale) {
            return new Vec(x+other.x*scale,y+other.y*scale,z+other.z*scale);
        }
        Vec scale(double s) { return new Vec(x*s,y*s,z*s); }
        double dot(Vec b) { return x*b.x+y*b.y+z*b.z; }
        double norm() { return Math.sqrt(dot(this)); }
        Vec unit() {
            double n=norm();
            if (!(n>1e-10 && Double.isFinite(n))) throw new IllegalArgumentException("无效单位向量");
            return scale(1/n);
        }
        Vec cross(Vec b) { return new Vec(y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x); }

        // Change world basis vectors expressed in device axes by Exp(-omega*dt).
        Vec advance(Vec omega, double dt) {
            double speed=omega.norm();
            if (speed<1e-10) return this;
            Vec axis=omega.scale(1/speed);
            double angle=speed*dt, c=Math.cos(angle);
            return scale(c).add(axis.cross(this),-Math.sin(angle)).add(axis,(1-c)*axis.dot(this));
        }
    }

    private static final class Sample {
        final long t;
        final Vec v;
        Sample(long t,Vec v) { this.t=t; this.v=v; }
    }
    // Independent delivery order, including small sensor batches, is allowed.
    private final ArrayDeque<Sample> accelQ=new ArrayDeque<>(), gyroQ=new ArrayDeque<>();
    private Sample leftAccel;
    private long accelTime,gyroTime;
    private Vec sumA, sumW;
    private double sumA2,sumW2;
    private int samples,segment;
    private long start;
    private Vec up,worldX,bias,lastRate;
    private final Pose[] history=new Pose[CAPACITY];
    private int count,next;

    synchronized void reset() {
        accelQ.clear(); gyroQ.clear();
        leftAccel=null;
        accelTime=gyroTime=0;
        resetTrack();
    }

    private void resetTrack() {
        up=null; count=next=samples=0;
    }

    synchronized void accel(long t,double x,double y,double z) {
        if (t<=accelTime) return;
        Vec a=new Vec(x,y,z);
        double n=a.norm();
        if (!(n>2 && n<25)) { reset(); return; }
        if ((accelTime!=0 && t-accelTime>GAP) || accelQ.size()>=32) reset();
        accelTime=t;
        accelQ.addLast(new Sample(t,a));
        align();
    }

    synchronized void gyro(long t,double x,double y,double z) {
        if (t<=gyroTime) return;
        Vec w=new Vec(x,y,z);
        if (!(w.norm()<10)) { reset(); return; }
        if ((gyroTime!=0 && t-gyroTime>GAP) || gyroQ.size()>=32) reset();
        gyroTime=t;
        gyroQ.addLast(new Sample(t,w));
        align();
    }

    private void align() {
        while (!gyroQ.isEmpty() && !accelQ.isEmpty()) {
            Sample w=gyroQ.peekFirst();
            while (!accelQ.isEmpty() && accelQ.peekFirst().t<=w.t)
                leftAccel=accelQ.removeFirst();
            if (leftAccel==null) { gyroQ.removeFirst(); continue; }
            Vec a=leftAccel.v;
            if (leftAccel.t<w.t) {
                if (accelQ.isEmpty()) return;
                Sample right=accelQ.peekFirst();
                double f=(w.t-leftAccel.t)/(double)(right.t-leftAccel.t);
                a=a.scale(1-f).add(right.v,f);
            }
            gyroQ.removeFirst();
            integrate(w.t,a,w.v);
        }
    }

    private void initialize(long t,Vec a,Vec w) {
        if (Math.abs(a.norm()-G)>.6 || w.norm()>.045 || a.z/a.norm()<.40) {
            samples=0;
            return;
        }
        if (samples==0) {
            sumA=sumW=Vec.ZERO;
            sumA2=sumW2=0;
            start=t;
        }
        sumA=sumA.add(a,1); sumW=sumW.add(w,1);
        sumA2+=a.dot(a); sumW2+=w.dot(w);
        samples++;
        if (samples<16 || t-start<450_000_000L) return;
        Vec ma=sumA.scale(1.0/samples), mw=sumW.scale(1.0/samples);
        if (sumA2/samples-ma.dot(ma)>.19*.19 || sumW2/samples-mw.dot(mw)>.012*.012) {
            samples=0;
            return;
        }
        bias=mw;
        lastRate=w;
        up=ma.unit();
        worldX=new Vec(1,0,0).add(up,-up.x).unit();
        push(new Pose(t,++segment,0,0,0,0,0,0,0,up));
    }

    private void integrate(long t,Vec a,Vec rate) {
        if (up==null) { initialize(t,a,rate); return; }
        Pose p=at(0);
        if (t<=p.ns) return;
        if (t-p.ns>GAP) { resetTrack(); initialize(t,a,rate); return; }
        double dt=(t-p.ns)*1e-9;
        Vec w=rate.add(lastRate,1).scale(.5).add(bias,-1);
        lastRate=rate;
        up=up.advance(w,dt);
        worldX=worldX.advance(w,dt);

        // Weak gravity correction only. Vehicle acceleration must not masquerade as tilt.
        double magnitude=a.norm();
        if (Math.abs(magnitude-G)<.35 && w.norm()<.30) {
            double ratio=a.cross(up).norm()/.24;
            double k=(1-Math.exp(-dt/2.5))/(1+ratio*ratio*ratio*ratio);
            up=up.scale(1-k).add(a,k/magnitude);
        }
        up=up.unit();
        if (up.z<.40) { resetTrack(); return; }
        worldX=worldX.add(up,-worldX.dot(up)).unit();
        Vec worldY=up.cross(worldX);
        double raw=Math.atan2(worldY.x,worldX.x);
        double yaw=p.yaw+Math.IEEEremainder(raw-p.yaw,2*Math.PI);
        double ax=worldX.dot(a),ay=worldY.dot(a);
        if (Math.hypot(ax,ay)>8) { resetTrack(); return; }
        push(propagate(p,t,yaw,ax,ay,up));
    }

    // Exact integral for acceleration assumed linear over a short sensor interval.
    private static Pose propagate(Pose p,long t,double yaw,double ax,double ay,Vec up) {
        double dt=(t-p.ns)*1e-9;
        return new Pose(t,p.segment,yaw,ax,ay,
                p.vx+(p.ax+ax)*dt*.5,p.vy+(p.ay+ay)*dt*.5,
                p.px+p.vx*dt+(2*p.ax+ax)*dt*dt/6,
                p.py+p.vy*dt+(2*p.ay+ay)*dt*dt/6,up);
    }

    private Pose at(int back) { return history[(next-1-back+CAPACITY)%CAPACITY]; }
    private void push(Pose pose) {
        history[next]=pose;
        next=(next+1)%CAPACITY;
        if(count<CAPACITY) count++;
    }

    synchronized Pose pose(long t) {
        if (count==0 || t<=0 || t>at(0).ns || at(0).ns-t>MAX_AGE) return null;
        for(int i=0;i<count;i++) {
            Pose a=at(i);
            if (a.ns==t) return a;
            if (a.ns<t) {
                Pose b=at(i-1);
                double f=(t-a.ns)/(double)(b.ns-a.ns);
                Vec n=new Vec(a.nx,a.ny,a.nz).scale(1-f)
                        .add(new Vec(b.nx,b.ny,b.nz),f).unit();
                return propagate(a,t,a.yaw+(b.yaw-a.yaw)*f,
                        a.ax+(b.ax-a.ax)*f,a.ay+(b.ay-a.ay)*f,n);
            }
        }
        return null;
    }
}
