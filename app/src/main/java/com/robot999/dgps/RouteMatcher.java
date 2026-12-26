package com.robot999.dgps;

import java.util.*;

/**
 * Online, bounded route hypothesis filter. Only new anchor times advance
 * the trellis. Output is a separate soft lateral estimate, never EKF input.
 */
final class RouteMatcher {
    static final class Result {
        final String status,route;
        final double east,north,delta;
        Result(String status) {
            this.status=status; route=null; east=north=delta=Double.NaN;
        }
        Result(String id,double e,double n,double d) {
            status="横向约束"; route=id; east=e; north=n; delta=d;
        }
        boolean matched() { return route!=null; }
    }

    private static final class Edge {
        final SiteMap.Route route;
        final int index;
        final double x,y,tx,ty,length,offset,var;
        Edge(SiteMap.Route r,int i,double offset,double sigma) {
            this.route=r; this.index=i; this.offset=offset;
            double[] a=r.points[i], b=r.points[i+1];
            x=a[0]; y=a[1]; length=Math.hypot(b[0]-x,b[1]-y);
            tx=(b[0]-x)/length; ty=(b[1]-y)/length;
            var=sigma*sigma+r.width*r.width/12;
        }
        boolean duplicate(Edge other) {
            return route==other.route && Math.abs(index-other.index)<=1 && tx*other.tx+ty*other.ty>.96;
        }
    }

    private static final class Candidate {
        final Edge edge;
        final double along,lateral,normalVar,emission;
        final boolean beyond,heading;
        double score;
        Candidate(Edge edge,double projection,double lateral,double normalVar,
                  double emission,boolean beyond,boolean heading) {
            this.edge=edge; this.along=edge.offset+projection; this.lateral=lateral;
            this.normalVar=normalVar; this.emission=emission;
            this.beyond=beyond; this.heading=heading;
        }
    }
    private final SiteMap map;
    private final List<Edge> edges=new ArrayList<>();
    private List<Candidate> previous=Collections.emptyList();
    private Candidate winner;
    private double lastE,lastN;
    private long last;
    private int streak;

    RouteMatcher(SiteMap map) {
        this.map=map;
        for(SiteMap.Route r:map.routes) {
            double offset=0;
            for(int i=0;i<r.points.length-1;i++) {
                Edge edge=new Edge(r,i,offset,map.sigma);
                edges.add(edge); offset+=edge.length;
            }
        }
    }
    void reset() {
        previous=Collections.emptyList(); winner=null; last=0; streak=0;
    }
    private Result skip(String status) { reset(); return new Result(status); }

    // Horizontal covariance [a,b;b,d] of the raw solution. Duplicate UI ticks
    // can display a projection but never accumulate extra temporal evidence.
    Result update(long anchor,boolean eligible,double e,double n,double ve,double vn,double a,double b,double d) {
        if(map.demo) return skip("示例地图");
        // A 1 Hz observation can briefly age out between 4 Hz display ticks.
        // Withhold output but keep history until the next independent anchor.
        if(!eligible && last>0 && anchor==last) return new Result("等待独立观测");
        if(!eligible || anchor<=0 || anchor<last) return skip("等待独立观测");
        if(!map.contains(e,n)) return skip("图外");
        if(!(a>0 && d>0 && a*d>=b*b && a+d<=.72 && map.sigma<=.75))
            return skip("定位或配准误差过大");
        if(last>0 && anchor-last>2_200_000_000L) reset();
        double travel=Math.hypot(e-lastE,n-lastN), speed=Math.hypot(ve,vn);
        if(!Double.isFinite(speed) || speed>8) return skip("速度无效");
        if(last>0 && travel>8*(anchor-last)*1e-9+Math.max(.6,3*Math.sqrt(a+d)))
            return skip("位移跳变");
        List<Candidate> active=new ArrayList<>();
        for(Edge edge:edges) {
            double along=(e-edge.x)*edge.tx+(n-edge.y)*edge.ty;
            double end=Math.max(-along,along-edge.length);
            if(end>.25) continue;
            double lateral=(n-edge.y)*edge.tx-(e-edge.x)*edge.ty;
            double normalVar=a*edge.ty*edge.ty-2*b*edge.ty*edge.tx+d*edge.tx*edge.tx;
            double s=normalVar+edge.var;
            if(Math.abs(lateral)>Math.min(1.25,3*Math.sqrt(s))) continue;
            boolean badHeading=speed>.40 && Math.abs(ve*edge.tx+vn*edge.ty)<.75*speed;
            double cost=.5*((lateral*lateral+Math.pow(Math.max(0,end),2))/s+Math.log(s));
            Candidate c=new Candidate(edge,along,lateral,normalVar,cost,end>0,badHeading);
            double transition=previous.isEmpty()?0:3.0;
            for(Candidate old:previous) {
                if(old.edge.route!=edge.route) continue;
                double excess=Math.abs(Math.abs(old.along-c.along)-travel);
                transition=Math.min(transition,old.score+excess/(.20+Math.sqrt(a+d)));
            }
            c.score=cost+transition+(badHeading?3:0)+(end>0?2:0);
            active.add(c);
            if(active.size()>24) return skip("路网过密");
        }
        if(active.isEmpty()) return skip("偏离路线");
        active.sort(Comparator.comparingDouble(c->c.score));
        Candidate best=active.get(0);
        Edge line=best.edge;
        if(best.beyond) return skip("路线端点外");
        if(best.heading) return skip("航向不符");
        // Ambiguous geometry overrides even a strong history near crossings.
        for(int i=1;i<active.size();i++) {
            Candidate other=active.get(i);
            if(!line.duplicate(other.edge) && (other.emission-best.emission<1.4 || other.score-best.score<1.4))
                return skip("路口或平行路线");
        }
        if(last!=anchor) {
            boolean continuous=winner!=null && winner.edge.route==line.route
                    && Math.abs(best.along-winner.along)<=travel+.45+2*Math.sqrt(a+d);
            streak=continuous ? streak+1 : 1;
            double min=best.score;
            for(Candidate c:active) c.score-=min;
            previous=active; winner=best; lastE=e; lastN=n; last=anchor;
        }
        if(streak<3 || winner==null || !line.duplicate(winner.edge)) return new Result("等待连续匹配");
        double shift=best.lateral*best.normalVar/(best.normalVar+line.var);
        if(!(Math.abs(shift)<=.50)) return skip("修正过大");
        double outE=e+line.ty*shift, outN=n-line.tx*shift;
        if(!map.contains(outE,outN)) return skip("图外");
        return new Result(line.route.id,outE,outN,Math.abs(shift));
    }
}
