package com.robot999.dgps;
import java.util.Deque;

/** Estimate a stable tape endpoint, excluding partial tracking or drift during a stop. */
final class VioScale {
    static double[] stationary(Deque<VioTracker.Fix> frames,long now) {
        return stationary(frames,now,true);
    }
    // A vertical optical axis has no azimuth. The ORB tape uses only XY.
    static double[] stationary(Deque<VioTracker.Fix> frames,long now,boolean checkYaw) {
        VioTracker.Fix end=frames.peekLast();
        if(end==null || end.ns>now || now-end.ns>300_000_000L) return null;
        long first=end.ns, previous=0;
        int count=0;
        double x=0,y=0;
        for(VioTracker.Fix f:frames) {
            if(end.ns-f.ns>950_000_000L) continue;
            if(!f.measured() || !Double.isFinite(f.x+f.y) || (checkYaw && !Double.isFinite(f.yaw))
                    || (previous!=0 && (f.ns<=previous || f.ns-previous>300_000_000L))
                    || Math.hypot(end.x-f.x,end.y-f.y)>.018
                    || (checkYaw && Math.abs(VioTracker.wrap(f.yaw-end.yaw))>.04) || end.relocks!=f.relocks) return null;
            first=Math.min(first,f.ns); previous=f.ns;
            x+=f.x; y+=f.y; count++;
        }
        if(count<4 || end.ns-first<550_000_000L) return null;
        return new double[]{x/count,y/count};
    }
}
