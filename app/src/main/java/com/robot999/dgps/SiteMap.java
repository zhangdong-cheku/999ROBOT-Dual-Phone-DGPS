package com.robot999.dgps;

import java.util.*;

/** North-up orthophoto/floor plan. The base antenna is the ENU origin. */
final class SiteMap {
    final String name;
    final boolean demo;
    final int width,height,level;
    final double mpp,baseX,baseY,sigma,lon,lat;
    final List<Route> routes;

    static final class Route {
        final String id;
        final double width;
        final double[][] points;
        Route(String id,double width,double[][] points) {
            require(label(id,64) && width>=.1 && width<=50 && points.length>=2);
            this.id=id; this.width=width; this.points=points;
        }
    }

    private static boolean label(String s,int limit) {
        return s!=null && !s.trim().isEmpty() && s.length()<=limit && !s.matches("(?s).*\\p{Cntrl}.*");
    }
    static void require(boolean ok) {
        if (!ok) throw new IllegalArgumentException("请检查地图格式、比例尺、基站与路线范围");
    }
    SiteMap(String name, boolean demo, int width, int height, double mpp,
            double baseX, double baseY, double sigma, double[] origin,List<Route> routes) {
        require(label(name,96) && width>=1 && height>=1 && Math.max(width,height)<=65536
                && mpp>=.001 && mpp<=100 && baseX>=0 && baseX<width && baseY>=0 && baseY<height
                && sigma>=.01 && sigma<=100 && routes.size()<=256);
        this.name=name; this.demo=demo; this.width=width; this.height=height;
        this.mpp=mpp; this.baseX=baseX; this.baseY=baseY; this.sigma=sigma;
        require(origin==null || (origin.length==2 && Math.abs(origin[0])<=180 && Math.abs(origin[1])<=85));
        lon=origin==null?Double.NaN:origin[0]; lat=origin==null?Double.NaN:origin[1];
        int max=0;
        while ((256<<max)<Math.max(width,height)) max++;
        level=max;
        int count=0;
        Set<String> ids=new HashSet<>();
        for (Route r:routes) {
            count+=r.points.length-1;
            require(count<=4096 && ids.add(r.id));
            double[] prev=null;
            for(double[] p:r.points) {
                require(p.length==2 && contains(p[0],p[1]));
                if(prev!=null) require(Math.hypot(p[0]-prev[0],p[1]-prev[1])>.001);
                prev=p;
            }
        }
        this.routes=Collections.unmodifiableList(new ArrayList<>(routes));
    }
    double px(double east) { return baseX+east/mpp; }
    double py(double north) { return baseY-north/mpp; }
    boolean contains(double east,double north) {
        return Math.hypot(east,north)<=5000 && px(east)>=0 && px(east)<width && py(north)>=0 && py(north)<height;
    }
    // A phone fix is only a broad wrong-site check. Never translate the map
    // or refine its registration using fluctuating system GPS coordinates.
    boolean plausibleBase(double baseLon,double baseLat,double accuracy) {
        if (!Double.isFinite(lat) || !(accuracy>0 && accuracy<=100)) return true;
        double phi=Math.toRadians(lat);
        double e=Math.toRadians(Math.IEEEremainder(baseLon-lon,360))*6378137*Math.cos(phi);
        double n=Math.toRadians(baseLat-lat)*6378137;
        return Math.hypot(e,n)<=Math.max(35,5*accuracy);
    }
    // First order local tangent approximation, inverse of the packer's lon/lat conversion.
    double[] wgs84(double east,double north) {
        if (!Double.isFinite(lat) || !contains(east,north)) return null;
        double phi=Math.toRadians(lat), w=1-.00669437999014*Math.pow(Math.sin(phi),2);
        double x=lon+Math.toDegrees(east*Math.sqrt(w)/(6378137*Math.cos(phi)));
        return new double[]{Math.IEEEremainder(x,360),lat+Math.toDegrees(north*Math.pow(w,1.5)/6335439.327)};
    }
    int columns(int l) { return 1+(width-1)/(256<<l); }
    int rows(int l) { return 1+(height-1)/(256<<l); }
    static String tile(int l,int x,int y) { return "tiles/"+l+"/"+x+"/"+y+".png"; }
}
