package com.robot999.dgps;

import java.util.*;
import static com.robot999.dgps.RawGnssTypes.*;

/**
 * Loosely coupled local ENU EKF. All times here are Rover monotonic nanoseconds.
 * Six states [E,N,U,vE,vN,vU]. GNSS handles its own ambiguities and never
 * propagates the same IMU samples. All public inputs run on the activity thread.
 */
final class FusionEngine {
    enum Source {
        DD("双差"), SYSTEM("双机系统位置"), ORIGIN("已知点"), VISION("视觉方位"), VIO("视觉惯性"), UWB_VECTOR("UWB 方位"),
        IMU("惯导"), SPEED("地速"), ZUPT("零速"), BARO("差压"), LOCAL_BARO("单机气压"),
        OPTICAL("视觉距离"), ACOUSTIC("声学"), UWB("UWB"), RTT("Wi-Fi RTT"), CS("蓝牙 CS"), RSSI("蓝牙 RSSI");
        final String text;
        Source(String text) { this.text = text; }
    }
    private static final long S = 1000000000L;
    private final double[] x = new double[6], bias = new double[3];
    private final double[][] p = new double[6][6];
    private final EnumMap<Source, Long> used = new EnumMap<>(Source.class);
    private final EnumMap<Source, Long> samples = new EnumMap<>(Source.class);
    private long clock, anchorTime, lastMotion, lastBaro, lastSpeed, refTime, lastLocalPressure;
    private boolean quiet, stopped, ready, vertical;
    private long lastNonQuiet;
    private Source anchor;
    private double refHeight, refLocal, refBase, localPressure, basePressure;
    private long basePressureTime;
    private BaselineSolution dd;
    int rejected, downweighted;
    private final RangeIntegrity rangeIntegrity=new RangeIntegrity();
    private long lastFineSystem;
    private double lastFineEast,lastFineNorth,lastFineStd;
    String lastReject = "";
    double lastRange;
    long lastRangeTime;
    Source rangeSource;

    static boolean recent(long now, long then, double seconds) {
        return then > 0 && now >= then && now - then <= seconds * S;
    }
    private boolean live(Source source, double seconds) {
        return recent(clock, used.getOrDefault(source, 0L), seconds);
    }
    private void mark(Source source) { used.put(source, clock); }
    private boolean reject(Source src) {
        lastReject = src.text; rejected++; return false;
    }
    String features() {
        List<String> result = new ArrayList<>();
        for (Source s : Source.values()) if (live(s, 1.8)) result.add(s.text);
        return result.isEmpty() ? "等待有效观测" : String.join(" · ", result);
    }
    String mode() {
        if (!ready) return "等待定位";
        if (clock - anchorTime > 1600000000L || anchor == Source.ORIGIN) return "短时推算";
        if (anchor == Source.DD) return "双差融合";
        if (anchor == Source.VIO) return age()<=.32?"配准 VIO":"短时推算";
        if (anchor == Source.UWB_VECTOR) return "UWB 融合";
        return anchor == Source.VISION ? "视觉融合" : "粗定位";
    }
    private boolean acceptTime(Source source, long t, long spacing, double maxAge) {
        if (t <= 0 || t <= samples.getOrDefault(source, 0L)
                || (samples.containsKey(source) && t - samples.get(source) < spacing)
                || (clock - t) > maxAge * S) return false;
        advance(t);
        samples.put(source, t);
        return true;
    }
    private static double sq(double a) { return a * a; }
    private static boolean finite(double... values) {
        for (double v : values) if (!Double.isFinite(v)) return false;
        return true;
    }
    private static boolean pressureOk(double hPa) { return hPa > 300 && hPa < 1100; }

    /** A scalar range or height observation does not renew the horizontal anchor. */
    void advance(long now) {
        if (now <= clock) return;
        double dt = (now - clock) / 1e9;
        clock = now;
        if (ready && (clock - anchorTime > 6*S || dt > 6 || (anchor==Source.VIO && now-anchorTime>650_000_000L))) {
            ready = false; dd = null; used.clear();
        }
        if (!ready) return;
        // F P F' + Q, white acceleration process noise. Gaps cost more than live IMU.
        double q = recent(now, lastMotion, .18) ? .26 : 1.2;
        for (int i = 0; i < 3; i++) {
            x[i] += dt*x[i+3];
            for (int j = 0; j < 6; j++) p[i][j] += dt*p[i+3][j];
        }
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 6; j++) p[j][i] += dt*p[j][i+3];
            p[i][i] += q*dt*dt*dt/3;
            p[i][i+3] += q*dt*dt/2;
            p[i+3][i] += q*dt*dt/2;
            p[i+3][i+3] += q*dt;
        }
    }

    void motion(long t, double e, double n, double u, double dt, boolean still, double turn) {
        if (t <= lastMotion || t < clock - 100000000L || !(dt > 0 && dt <= .20)) return;
        advance(t);
        quiet = still && (!Double.isFinite(turn) || Math.abs(turn) < .05);
        if (!quiet && (Math.hypot(e,n)>.22 || Math.abs(u)>.3 || Math.abs(turn)>.1)) lastNonQuiet=t;
        if (!finite(e,n,u) || Math.hypot(e,n) > 9 || Math.abs(u) > 8) return;
        lastMotion = t;
        mark(Source.IMU);
        if (!ready || anchor==Source.VIO) return; // tracker already preintegrated the same IMU
        boolean zupt = quiet && stopped && recent(t, lastSpeed, 1.3) && Math.hypot(x[3],x[4]) < .27;
        double[] a = {e,n,u};
        for (int i = 0; i < 3; i++) {
            if (zupt && Math.abs(a[i]) < .45) bias[i] += .025 * (a[i] - bias[i]);
            double corrected = zupt ? 0 : a[i] - bias[i];
            x[i] += .5 * corrected*dt*dt;
            x[i+3] += corrected*dt;
        }
        if (zupt && !live(Source.ZUPT, .20)) {
            for (int i = 3; i < 6; i++) scalar(unit(i), 0, .048);
            mark(Source.ZUPT);
        }
    }

    private static double[] unit(int i) {
        double[] h = new double[6]; h[i] = 1; return h;
    }
    private double residual(double[] h, double z) {
        for (int i = 0; i < 6; i++) z -= h[i]*x[i];
        return z;
    }
    private double variance(double[] h, double sigma) {
        double s = sq(sigma);
        for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) s += h[i]*p[i][j]*h[j];
        return s;
    }
    private void scalar(double[] h, double z, double sigma) {
        double v = residual(h,z), s = variance(h,sigma);
        if (!(s > 1e-10) || !finite(s,v)) return;
        // Cap the influence of moderate innovations without shrinking P as if
        // the original observation had been fully trusted.
        double factor = Math.abs(v)/(2.5*Math.sqrt(s));
        if (factor>1) { s*=factor; downweighted++; }
        double[] ph = new double[6];
        for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) ph[i] += p[i][j]*h[j];
        for (int i = 0; i < 6; i++) {
            x[i] += ph[i]*v/s;
            for (int j = 0; j <= i; j++) p[i][j] = p[j][i] = p[i][j] - ph[i]*ph[j]/s;
            p[i][i] = Math.max(1e-9,p[i][i]);
        }
    }

    void origin(long t, double e, double n, double u) {
        if (t<=0 || !finite(e,n,u) || Math.hypot(e,n) > 5000 || Math.abs(u) > 500) throw new IllegalArgumentException();
        advance(t);
        dd = null; used.clear(); samples.clear(); rangeIntegrity.reset(); lastFineSystem=0;
        refTime = 0;
        seed(Source.ORIGIN, new double[]{e,n,u}, new double[]{.04,.04,.06});
        referencePressure(u);
    }

    private void seed(Source source, double[] xyz, double[] std) {
        for (double[] row : p) Arrays.fill(row, 0);
        Arrays.fill(x, 0);
        for (int i = 0; i < 3; i++) {
            x[i] = Double.isFinite(xyz[i]) ? xyz[i] : 0;
            p[i][i] = sq(std[i]);
            p[i+3][i+3] = source == Source.ORIGIN ? .02 : 1.0;
        }
        vertical=Double.isFinite(xyz[2]);
        ready = true; anchorTime = clock; anchor = source; mark(source);
    }

    // Project a delayed position observation onto x(t) - lag*v(t). Do not
    // silently substitute packet arrival time for the GNSS measurement time.
    private boolean position(Source src, long t, double[] xyz, double[] std) {
        if (ready && t<anchorTime && src!=Source.DD) return false;
        double lag = Math.max(0, (clock-t)*1e-9);
        boolean initialize = !ready || (src != Source.SYSTEM && anchor == Source.SYSTEM
                && Math.max(std[0],std[1]) < Math.sqrt(Math.min(p[0][0],p[1][1]))*.5);
        for (int i=0;i<3;i++) std[i] = Math.hypot(std[i], initialize ? 1.2*lag : .45*lag*lag);
        if (initialize) {
            seed(src,xyz,std);
            anchorTime = t;
            return true;
        }
        double[][] h = {unit(0),unit(1),unit(2)};
        for (int i=0;i<3;i++) h[i][i+3] = -lag;
        double a=variance(h[0],std[0]), d=variance(h[1],std[1]);
        double b=p[0][1]-lag*(p[3][1]+p[0][4])+lag*lag*p[3][4];
        double r=residual(h[0],xyz[0]), q=residual(h[1],xyz[1]);
        if (!(a*d>b*b && d*r*r-2*b*r*q+a*q*q<25*(a*d-b*b))) return reject(src);
        for (int i=0;i<3;i++) {
            if (!Double.isFinite(xyz[i]) || (i==2 && sq(residual(h[i],xyz[i])) > 25*variance(h[i],std[i]))) continue;
            scalar(h[i],xyz[i],std[i]);
            if (i==2) vertical=true;
        }
        anchorTime = t; anchor = src; mark(src);
        return true;
    }

    boolean differential(long t, BaselineSolution s) {
        if (s == null || !(s.hdop>0 && s.vdop>0 && s.r95HorizontalM>0 && s.ageOfDiffSec>=0 && s.unitWeightSigma0>=0) || s.commonSignalCount < 4 || !(s.hdop <= 8 && s.vdop <= 15)
                || !(s.ageOfDiffSec <= .50 && s.unitWeightSigma0 <= 5 && s.r95HorizontalM <= 30)
                || !finite(s.eastM,s.northM,s.upM) || s.baselineLength3dM() > 5000
                || !acceptTime(Source.DD,t,50000000L,1.45)) return false;
        if ((live(Source.VISION,1.5) || live(Source.UWB_VECTOR,1.5)) && s.r95HorizontalM > 2*Math.sqrt(p[0][0]+p[1][1])) return false;
        double[] std = new double[3];
        for (int i=0;i<3;i++) {
            if (!(s.covEnu[i][i] > 0 && s.covEnu[i][i] < 1e6)) return reject(Source.DD);
            // Conservative diagonal bound for correlated coordinates, plus alignment noise.
            double bound = s.covEnu[i][i];
            for (int j=0;j<3;j++) if (j!=i) bound += Math.abs(s.covEnu[i][j]);
            if (!Double.isFinite(bound)) return reject(Source.DD);
            double floor = s.carrierLockedCount >= 4 ? .025 : .9;
            std[i] = Math.sqrt(Math.max(sq(floor),bound) + sq(.20*s.ageOfDiffSec));
        }
        if (!position(Source.DD,t,new double[]{s.eastM,s.northM,s.upM},std)) return false;
        dd = s;
        if (s.tdcpUsedCount >= 3 && finite(s.velEastMps,s.velNorthMps,s.velUpMps)
                && Math.hypot(s.velEastMps,s.velNorthMps) < 8 && Math.abs(s.velUpMps) < 4) {
            double[] velocity = {s.velEastMps,s.velNorthMps,s.velUpMps};
            for (int i=0;i<3;i++) if (Math.abs(velocity[i]-x[i+3]) < 2.5)
                scalar(unit(i+3),velocity[i],Math.max(i==2 ? .38 : .19,std[i]));
        }
        if (s.v95VerticalM < .50 && !recent(clock,refTime,30)) referencePressure(x[2]);
        return true;
    }

    boolean vioAnchor() { return ready && anchor==Source.VIO; }
    void disconnectVio() {
        used.remove(Source.VIO);
        if (vioAnchor()) {
            ready=false; dd=null; used.clear(); refTime=0;
        }
    }
    // VIO is allowed only in an independently registered local ENU. Temporal
    // correlation prevents successive visual poses from averaging away the origin error.
    boolean vio(long t,double e,double n,double sigma) {
        if(!(Math.hypot(e,n)<5000 && sigma>0 && sigma<=1.2) || !acceptTime(Source.VIO,t,85_000_000L,.30)) return false;
        if(live(Source.DD,1.1) && dd!=null && dd.r95HorizontalM<=Math.max(.25,2.83*sigma)) return false;
        if(live(Source.ORIGIN,1) || live(Source.VISION,.45) || live(Source.UWB_VECTOR,.45)) return false;
        sigma=Math.max(.09,sigma);
        boolean ok=position(Source.VIO,t,new double[]{e,n,Double.NaN},new double[]{sigma,sigma,100});
        if(ok) for(int i=0;i<2;i++) p[i][i]=Math.max(p[i][i],sq(sigma));
        return ok;
    }

    boolean system(long t, AuxFrame b, double lat, double lon, double alt, double acc, double vacc, boolean network) {
        if (b==null || !b.hasFix() || !(Math.abs(lat)<=90 && Math.abs(lon)<=180 && acc>0 && acc<=100)
                || (b.flags & AuxFrame.MOVING)!=0) return false;
        boolean weak=network || (b.flags & AuxFrame.NETWORK_FIX)!=0;
        // A network update must not consume the sample slot for the GPS fix.
        if ((weak && recent(t,lastFineSystem,4)) || !acceptTime(Source.SYSTEM,t,800000000L,2)) return false;
        if (live(Source.VIO,.55) || live(Source.DD,2.2) || live(Source.VISION,1.8) || live(Source.UWB_VECTOR,1.8) || live(Source.ORIGIN,3)) return false;
        // WGS84 meridional & prime vertical radii, short baseline only.
        double phi = Math.toRadians(b.lat), w = 1 - .00669437999*sq(Math.sin(phi));
        double e = Math.toRadians(Math.IEEEremainder(lon-b.lon,360))*6378137*Math.cos(phi)/Math.sqrt(w);
        double n = Math.toRadians(lat-b.lat)*6335439.327/Math.pow(w,1.5);
        if (Math.hypot(e,n)>5000) return reject(Source.SYSTEM);
        double h = Math.max(weak ? 20 : 3,Math.hypot(acc,b.accuracy));
        h=Math.hypot(h,1.2*b.age);
        if (!weak && recent(t,lastFineSystem,4)
                && Math.hypot(e-lastFineEast,n-lastFineNorth)>8*(t-lastFineSystem)*1e-9+3*Math.hypot(h,lastFineStd))
            return reject(Source.SYSTEM);
        boolean height = Math.abs(alt-b.alt)<500 && vacc>0 && b.verticalAccuracy>0
                && vacc<100 && b.verticalAccuracy<100;
        double v = height ? Math.max(5,Math.hypot(vacc,b.verticalAccuracy)) : 100;
        boolean accepted = position(Source.SYSTEM,t,new double[]{e,n,height ? alt-b.alt : Double.NaN},new double[]{h,h,v});
        if (accepted) { // shared provider biases do not average to zero at 1 Hz
            if (!weak) { lastFineSystem=t; lastFineEast=e; lastFineNorth=n; lastFineStd=h; }
            for (int i=0;i<2;i++) p[i][i] = Math.max(p[i][i],sq(.60*h));
        }
        return accepted;
    }

    void speed(long t, double speed, double bearing, double sigma) {
        if (!(speed>=0 && speed<8 && sigma>0 && sigma<=1.5) || !acceptTime(Source.SPEED,t,200000000L,1.2)) return;
        lastSpeed=t; stopped=speed<.08 && sigma<.22;
        if (!ready || speed<.30 || !Double.isFinite(bearing)) return;
        double a=Math.toRadians(bearing), noise=Math.max(.22,Math.hypot(sigma,.18*speed));
        double e=speed*Math.sin(a), n=speed*Math.cos(a);
        if (sq(e-x[3])/(p[3][3]+sq(noise)) + sq(n-x[4])/(p[4][4]+sq(noise)) > 16) { reject(Source.SPEED); return; }
        scalar(unit(3),e,noise); scalar(unit(4),n,noise);
        mark(Source.SPEED);
    }

    void baseBarometer(long t, double value) {
        if (!pressureOk(value) || t <= basePressureTime) return;
        advance(t);
        basePressure = recent(t,basePressureTime,2) ? .65*basePressure+.35*value : value;
        basePressureTime = t;
        if (refTime>0 && !pressureOk(refBase) && recent(clock,lastLocalPressure,1) && ready && p[2][2]<.16)
            referencePressure(x[2]);
    }

    private void referencePressure(double u) {
        if (!recent(clock,lastLocalPressure,1.5)) return;
        refTime=clock; refHeight=u; refLocal=localPressure;
        refBase=recent(clock,basePressureTime,1.5) ? basePressure : Double.NaN;
    }

    void barometer(long t, double value) {
        if (!pressureOk(value) || t <= lastLocalPressure || t < clock-500000000L) return;
        advance(t);
        localPressure=recent(t,lastLocalPressure,1) ? .80*localPressure+.20*value : value;
        lastLocalPressure=t;
        if (!ready || recent(t,lastBaro,.45)) return;
        if (refTime==0 && (live(Source.ORIGIN,.75) || (live(Source.DD,1) && p[2][2]<.10))) referencePressure(x[2]);
        if (!recent(clock,refTime,120)) return;
        boolean dual=pressureOk(refBase) && recent(clock,basePressureTime,1.5);
        double height=refHeight+8434.5*Math.log(refLocal/localPressure);
        if (dual) height-=8434.5*Math.log(refBase/basePressure);
        double noise=(dual ? .48 : 1.10) + (clock-refTime)*1e-9*(dual ? .005 : .025);
        lastBaro=t;
        Source src=dual ? Source.BARO : Source.LOCAL_BARO;
        if (Math.abs(height-x[2])>Math.min(5,4*Math.sqrt(p[2][2]+sq(noise)))) { reject(src); return; }
        scalar(unit(2),height,noise);
        mark(src);
    }

    boolean optical(long t, double distance, double sigma, double[] towardsBase) {
        return directional(Source.VISION,t,distance,sigma,towardsBase);
    }

    /** Raw UWB angles relative to the normal to the back of the handset.
     * Use only a forward, high-confidence cone with both angular coordinates. */
    static double[] uwbRay(double azDeg,double elevationDeg) {
        if (!(Math.abs(azDeg)<=65 && Math.abs(elevationDeg)<=50)) return null;
        double a=Math.toRadians(azDeg), e=Math.toRadians(elevationDeg);
        return new double[]{Math.sin(a)*Math.cos(e),Math.sin(e),-Math.cos(a)*Math.cos(e)};
    }
    boolean directional(Source src,long t,double distance,double sigma,double[] towardsBase) {
        boolean radio=src==Source.UWB_VECTOR;
        if (!radio && src!=Source.VISION) return false;
        Source radialSource=radio ? Source.UWB : Source.OPTICAL;
        if (!(distance>.03 && distance<30 && sigma>0 && sigma<5)) return false;
        if (towardsBase==null || towardsBase.length!=3 || !finite(towardsBase)
                || Math.abs(sq(towardsBase[0])+sq(towardsBase[1])+sq(towardsBase[2])-1)>.04)
            return range(radialSource,t,distance,sigma);
        if (!acceptTime(src,t,125000000L,.50)) return false;
        if (radio) {
            sigma=rangeIntegrity.adjust(src,t,distance,Math.max(.12,sigma));
            if(!Double.isFinite(sigma)) return reject(src);
        }
        lastRange=distance; rangeSource=radialSource; lastRangeTime=t;
        // Test range independently of the heading allowance. Otherwise a distant
        // misidentified circle gains an angular variance large enough to admit itself.
        if (ready && anchor!=Source.SYSTEM) {
            double lag=(clock-t)*1e-9;
            double r=Math.hypot(Math.hypot(x[0]-lag*x[3],x[1]-lag*x[4]),x[2]-lag*x[5]);
            double var=p[0][0]+p[1][1]+p[2][2]+sq(sigma)+sq(.10+lag);
            if (sq(distance-r)>16*var) return reject(src);
        }
        double[] xyz = new double[3];
        for (int i=0;i<3;i++) xyz[i]=-towardsBase[i]*distance;
        // ~12 degree heading allowance plus handset camera/antenna lever arm.
        // Use one vector observation, not vector plus range from the same image.
        double h=Math.hypot(sigma,(radio ? .30 : .21)*distance+.075);
        double v=Math.hypot(sigma,(radio ? .22 : .10)*distance+.075);
        if ((live(Source.DD,1.4) && dd != null && dd.r95HorizontalM < 2*h) || (radio && live(Source.VISION,.55))) {
            return radial(radialSource,t,distance,Math.hypot(sigma,.08));
        }
        boolean ok=position(src,t,xyz,new double[]{h,h,v});
        if (ok) {
            for (int i=0;i<3;i++) p[i][i]=Math.max(p[i][i],sq(.7*(i==2?v:h)));
        }
        return ok;
    }

    boolean range(Source src, long t, double meters, double sigma) {
        if (!(meters>.03 && meters<300 && sigma>0 && sigma<100)) return false;
        double floor;
        switch (src) {
            case UWB: floor=.12; break;
            case ACOUSTIC: floor=.20; break;
            case CS: floor=.40; break;
            case RTT: floor=.80; break;
            case OPTICAL: floor=.08; break;
            case RSSI: floor=Math.max(3,.65*meters); break;
            default: return false;
        }
        if (!acceptTime(src,t,src==Source.RSSI ? S : 125000000L,src==Source.ACOUSTIC ? 1.5 : .80)) return false;
        lastRange=meters; rangeSource=src; lastRangeTime=t;
        if (src==Source.ACOUSTIC && (recent(clock,lastNonQuiet,1.8)
                || (ready && Math.hypot(x[3],x[4])>.20))) return reject(src);
        if (src==Source.RSSI && (live(Source.ACOUSTIC,2) || live(Source.DD,2) || live(Source.VISION,2) || live(Source.UWB_VECTOR,2) || live(Source.UWB,2)
                || live(Source.CS,2) || live(Source.RTT,2) || live(Source.OPTICAL,2))) return false;
        sigma=rangeIntegrity.adjust(src,t,meters,Math.max(floor,sigma));
        if (!Double.isFinite(sigma)) return reject(src);
        return radial(src,t,meters,sigma);
    }
    private boolean radial(Source src, long t, double meters, double sigma) {
        if (!ready) return false;
        double lag=Math.max(0,(clock-t)*1e-9);
        double[] h=new double[6];
        double norm=0;
        for (int i=0;i<3;i++) { h[i]=x[i]-lag*x[i+3]; norm+=sq(h[i]); }
        norm=Math.sqrt(norm);
        // No arbitrary bearing from a single sphere around the Base.
        if (norm<.065 || p[0][0]+p[1][1]>4*sq(norm) || p[2][2]>4*sq(norm)) return false;
        for (int i=0;i<3;i++) { h[i]/=norm; h[i+3]=-lag*h[i]; }
        sigma=Math.hypot(sigma,.45*lag*lag);
        if (sq(meters-norm)>16*variance(h,sigma)) return reject(src);
        scalar(h,meters,sigma);
        mark(src);
        return true;
    }

    BaselineSolution snapshot(long now) {
        advance(now);
        if (!ready || !finite(x)) return null;
        boolean differential=anchor==Source.DD && dd!=null && recent(clock,anchorTime,1.6);
        BaselineSolution g=differential ? dd : null;
        double[][] cov=new double[3][3];
        for (int i=0;i<3;i++) System.arraycopy(p[i],0,cov[i],0,3);
        // Retain systematic floor from the last independent horizontal observation.
        double floor=g==null ? .08 : Math.max(.025,g.r95HorizontalM/Math.sqrt(8));
        cov[0][0]=Math.max(cov[0][0],sq(floor));
        cov[1][1]=Math.max(cov[1][1],sq(floor));
        double a=cov[0][0], b=cov[0][1], d=cov[1][1], gap=Math.hypot(a-d,2*b);
        double major=Math.sqrt((a+d+gap)*.5), minor=Math.sqrt(Math.max(0,(a+d-gap)*.5));
        double r95=2*Math.sqrt(a+d), angle=Math.toDegrees(.5*Math.atan2(2*b,d-a));
        if (!finite(r95,major,minor,cov[2][2])) return null;
        PrecisionGrade grade=g==null ? PrecisionGrade.DEGRADED : PrecisionJudge.classifyGrade(
                r95,g.commonSignalCount,g.carrierLockedCount,g.ambiguityFixedOrCalibrated,g.hdop,g.unitWeightSigma0);
        if (g!=null && grade.level>g.grade.level) grade=g.grade;
        if (grade==PrecisionGrade.CM_GRADE && (g.ageOfDiffSec>.12 || clock-anchorTime>300000000L))
            grade=PrecisionGrade.DM_HIGH;
        return new BaselineSolution(g==null ? Double.NaN : g.gpsTowSec,
                x[0],x[1],x[2],x[3],x[4],x[5],cov,g==null ? 0:g.commonSignalCount,
                g==null ? 0:g.carrierLockedCount,g==null ? 0:g.dualFreqUsedCount,g==null ? 0:g.tdcpUsedCount,
                g!=null && g.ambiguityFixedOrCalibrated,g==null ? 0:g.ambiguityRatio,
                g==null ? Double.NaN:g.ageOfDiffSec,g==null ? Double.NaN:g.unitWeightSigma0,
                g==null ? Double.NaN:g.hdop,g==null ? Double.NaN:g.vdop,g==null ? Double.NaN:g.rdop,
                .5887*(major+minor),r95,1.96*Math.sqrt(cov[2][2]),2.4477*major,2.4477*minor,
                angle<0 ? angle+180 : angle,grade,mode()+" · "+features());
    }

    boolean hasHeight() { return ready && vertical; }
    double age() { return ready ? (clock-anchorTime)*1e-9 : Double.NaN; }
    long anchorTimestamp() { return anchorTime; }
    boolean mapEligible(boolean trueNorth) {
        return measured() && age()<=.85 && (anchor==Source.DD || anchor==Source.VIO || (trueNorth && anchor!=Source.SYSTEM));
    }
    boolean measured() { return ready && anchor!=Source.ORIGIN && age()<=(anchor==Source.VIO?.32:1.6); }
}
