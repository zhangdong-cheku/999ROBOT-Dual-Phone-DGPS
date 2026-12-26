package com.robot999.dgps;

import java.util.Locale;

/** Validates JNI Twc snapshots and isolates each continuous local coordinate frame. */
final class OrbTrack {
    final boolean inertial;
    private long previousNs,sessionNs;
    private int good;
    private double path;
    private double[] previous;
    private boolean alignedScale;
    int segment;
    OrbTrack(boolean inertial) { this.inertial=inertial; }

    final class Sample {
        final VioTracker.Fix fix;
        final boolean metric,calibrated;
        final int segment;
        final long cameraNs;
        final double[] data;
        Sample(VioTracker.Fix f,boolean metric,boolean calibrated,int segment,long cameraNs,double[] data) {
            this.fix=f; this.metric=metric; this.calibrated=calibrated;
            this.segment=segment; this.cameraNs=cameraNs; this.data=data;
        }
        // No monocular or initialization coordinates are observations for FusionEngine.
        boolean canRegister() { return metric && fix.measured(); }
        boolean canAnchor() { return canRegister() && calibrated && Double.isFinite(fix.yaw); }
        String coordinates() {
            if(!fix.measured()) return fix.message;
            return String.format(Locale.US,"X %+.3f   Y %+.3f   Z %+.3f %s",
                    data[7],data[8],data[9],metric?"m":"相对单位");
        }
        String json(boolean registered) {
            String pose=fix.measured()?String.format(Locale.US,
                    ",\"twc\":[%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f]",
                    data[7],data[8],data[9],data[10],data[11],data[12],data[13]):"";
            return "{\"role\":\"orb_slam3\",\"session_ns\":"+sessionNs+",\"elapsed_ns\":"+fix.ns+",\"camera_ns\":"+cameraNs
                    +",\"mode\":\""+(inertial?"imu_mono":"mono")+"\",\"state\":\""+fix.state
                    +"\",\"tracking_state\":"+(int)data[0]+",\"imu_initialized\":"+(data[1]==1)
                    +",\"metric\":"+metric+",\"calibrated\":"+calibrated+",\"measured\":"+fix.measured()
                    +",\"registered\":"+(registered && canRegister())+",\"segment\":"+segment
                    +",\"map_id\":"+(long)data[2]+",\"revision\":"+(int)data[3]+",\"keyframes\":"+fix.keys
                    +",\"points\":"+fix.inliers+",\"features\":"+fix.features+pose+"}";
        }
    }
    void interrupt() {
        if(previous!=null) segment++;
        previous=null; good=0; path=0;
    }
    private static boolean validPose(double[] d) {
        double norm=0;
        for(int i=7;i<14;i++) {
            if(!Double.isFinite(d[i]) || Math.abs(d[i])>10000) return false;
            if(i>=10) norm+=d[i]*d[i];
        }
        return Math.abs(norm-1)<.001;
    }
    // +Z camera optical axis in the world, counterclockwise from local +Y.
    // A vertically pointing camera has no such azimuth.
    private static double yaw(double[] d,boolean metric) {
        double x=d[10],y=d[11],z=d[12],w=d[13];
        double dx=2*(x*z+w*y),dy=metric?2*(y*z-w*x):1-2*(x*x+y*y);
        return Math.hypot(dx,dy)<.25?Double.NaN:Math.atan2(-dx,dy);
    }
    Sample update(long now,long ns,long cameraNs,double[] d,boolean calibrated) {
        if(d==null || d.length!=14 || ns<=0 || cameraNs<=0 || ns<=previousNs || ns>now)
            throw new IllegalArgumentException("无效的跟踪数据或时钟");
        for(int i=0;i<7;i++)
            if(d[i]!=Math.rint(d[i]) || d[i]<(i==0?-1:0) || d[i]>Integer.MAX_VALUE)
                throw new IllegalArgumentException("无效的跟踪状态");
        int state=(int)d[0],maps=(int)d[4],points=(int)d[5],features=(int)d[6];
        boolean metric=inertial && d[1]==1;
        long dt=ns-previousNs;
        if(previousNs==0) sessionNs=ns;
        previousNs=ns;
        VioTracker.State quality=VioTracker.State.LOST;
        String message;
        if(now-ns>350_000_000L) message="帧已过期，等待实时画面";
        else if(state<=1) {
            quality=VioTracker.State.INIT; message="建图中 · 对准静态细节并缓慢横移";
        } else if(state!=2) message="跟踪中断 · 返回已观察区域";
        else if(!validPose(d) || points<15 || points>features || maps<2) message="有效跟踪点不足或位姿异常";
        else if(inertial && !metric) {
            quality=VioTracker.State.INIT; message="等待惯性尺度 · 适度变速并绕两轴转动";
        } else {
            double dist=0;
            if(previous!=null) {
                dist=Math.hypot(Math.hypot(d[7]-previous[7],d[8]-previous[8]),d[9]-previous[9]);
                if(previous[2]!=d[2] || previous[3]!=d[3] || alignedScale!=metric ||
                        dt>400_000_000L || (metric && dist>.12+4*dt*1e-9)) {
                    interrupt(); dist=0;
                }
            }
            previous=d; alignedScale=metric; good++; path+=dist;
            boolean confirmed=good>=3;
            quality=confirmed?VioTracker.State.TRACK:VioTracker.State.VERIFY;
            message=confirmed?(metric?"惯性尺度已初始化":"纯视觉 · 尺度未知"):"复核新坐标系";
            // IMU-monocular gravity points along world -Z. Mono uses the initial
            // camera's X/Z plane for display only, with no claim that it is level.
            double sigma=metric?(calibrated?.15:.30)+.02*path:Double.NaN;
            VioTracker.Fix f=new VioTracker.Fix(quality,ns,d[7],metric?d[8]:d[9],yaw(d,metric),
                    sigma,points,features,maps,0,segment,message);
            return new Sample(f,metric,calibrated,segment,cameraNs,d);
        }
        interrupt();
        VioTracker.Fix f=new VioTracker.Fix(quality,ns,Double.NaN,Double.NaN,Double.NaN,
                Double.NaN,points,features,maps,0,segment,message);
        return new Sample(f,false,calibrated,segment,cameraNs,d);
    }
}
