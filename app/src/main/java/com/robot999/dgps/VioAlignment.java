package com.robot999.dgps;

/** Session-only metric SE(2) registration. Never infer true north from the image or IMU alone. */
final class VioAlignment {
    private final double[][] pairs=new double[10][5];
    private int count;
    private long epoch;
    private boolean known,manual;
    private double c,s,ox,oy,baseStd,angleStd,centerX,centerY;

    void reset() { known=manual=false; count=0; epoch=0; }
    boolean ready() { return known; }
    boolean manual() { return manual; }
    void anchor(double x,double y,double yaw,double east,double north,double headingDeg) {
        if(!(Math.hypot(east,north)<5000 && Math.abs(headingDeg)<=360 && Math.hypot(x,y)<5000
                && Double.isFinite(yaw))) throw new IllegalArgumentException();
        double a=-Math.toRadians(headingDeg)-yaw;
        c=Math.cos(a); s=Math.sin(a); centerX=x; centerY=y;
        ox=east-c*x+s*y; oy=north-s*x-c*y;
        baseStd=.08; angleStd=Math.toRadians(2); known=manual=true;
    }
    // Independent calibrated differential fixes only. No EKF or map-matched feedback.
    boolean pair(long ns,double x,double y,double e,double n,double r95) {
        if(known || ns<=epoch || !(Math.hypot(x,y)<5000 && Math.hypot(e,n)<5000 && r95>0 && r95<=.28))
            return false;
        if(ns-epoch>4_000_000_000L) count=0;
        epoch=ns;
        if(count>0 && Math.hypot(x-pairs[count-1][0],y-pairs[count-1][1])<.20) return false;
        if(count==pairs.length) {
            System.arraycopy(pairs,1,pairs,0,count-1);
            count--;
        }
        pairs[count++]=new double[]{x,y,e,n,r95};
        if(count<5) return false;
        double ax=0,ay=0,ae=0,an=0,max=0;
        for(int i=0;i<count;i++) {
            double[] p=pairs[i]; ax+=p[0]; ay+=p[1]; ae+=p[2]; an+=p[3]; max=Math.max(max,p[4]);
        }
        ax/=count; ay/=count; ae/=count; an/=count;
        double dot=0,cross=0,spread=0,dist=0;
        for(int i=0;i<count;i++) {
            double[] p=pairs[i];
            double u=p[0]-ax,v=p[1]-ay,a=p[2]-ae,b=p[3]-an;
            dot+=u*a+v*b; cross+=u*b-v*a; spread+=u*u+v*v; dist+=a*a+b*b;
        }
        double norm=Math.hypot(dot,cross);
        if(spread/count<.65 || Math.abs(Math.sqrt(dist/spread)-1)>.065 || !(norm>0)) return false;
        double co=dot/norm,si=cross/norm,err=0;
        for(int i=0;i<count;i++) {
            double[] p=pairs[i];
            double r=Math.hypot(co*(p[0]-ax)-si*(p[1]-ay)+ae-p[2],si*(p[0]-ax)+co*(p[1]-ay)+an-p[3]);
            if(r>.18) return false;
            err+=r*r;
        }
        if(Math.sqrt(err/count)>.10) return false;
        c=co; s=si; ox=ae-c*ax+s*ay; oy=an-s*ax-c*ay;
        centerX=ax; centerY=ay; baseStd=Math.max(.08,max);
        angleStd=Math.max(.02,baseStd/Math.sqrt(spread));
        known=true; return true;
    }
    double[] project(double x,double y,double sigma) {
        if(!known || !(sigma>0 && Double.isFinite(sigma))) return null;
        double std=Math.hypot(Math.hypot(sigma,baseStd),angleStd*Math.hypot(x-centerX,y-centerY));
        return new double[]{ox+c*x-s*y,oy+s*x+c*y,std};
    }
}
