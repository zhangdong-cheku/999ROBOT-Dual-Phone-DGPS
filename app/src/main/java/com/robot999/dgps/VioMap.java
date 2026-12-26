package com.robot999.dgps;

import java.io.*;
import java.nio.ByteBuffer;
import java.util.Arrays;
import java.util.zip.CRC32;
import java.util.zip.CheckedInputStream;
import java.util.zip.CheckedOutputStream;

/**
 * Bounded metric keyframe map for a downward-looking camera on a level floor.
 * Local points are expressed in metres, x right and y forward. Frame poses
 * transform local points to the map with a counterclockwise rotation.
 * One SLAM worker owns all writes. Point/descriptor arrays are immutable by convention.
 */
final class VioMap {
    static final int MAX_FRAMES = 192, MAX_POINTS = 320;
    private static final int MIN = 7, GLOBAL_MIN = 12;
    private static final int MAX_DISTANCE = 76, SHORTLIST = 12;
    private static final int WORD_BITS = 14, WORDS = 16;
    private static final int MAGIC = 0x56494f4d, FORMAT = 1;
    private final Frame[] frames = new Frame[MAX_FRAMES];
    private int size;

    static final class Feature {
        final double x, y;
        final long[] bits;
        Feature(double x, double y, long[] bits) {
            if (!(Math.abs(x)<=100 && Math.abs(y)<=100) || bits==null || bits.length!=4)
                throw new IllegalArgumentException("无效的地面特征");
            this.x=x; this.y=y; this.bits=bits.clone();
        }
    }

    static final class Frame {
        final double x, y, yaw;
        final Feature[] points;
        Frame(double x, double y, double yaw, Feature[] points) {
            if (!(Math.abs(x)<=100000 && Math.abs(y)<=100000 && Math.abs(yaw)<=1000000)
                    || !valid(points)) throw new IllegalArgumentException("无效的视觉关键帧");
            this.x=x; this.y=y; this.yaw=wrap(yaw);
            this.points=points.clone();
        }
    }

    static final class Match {
        final double x, y, yaw, rms;
        final int inliers, pairs, index;
        private Match(Frame ref, double tx, double ty, double angle, double rms, int n, int pairs, int index) {
            double c=Math.cos(ref.yaw), s=Math.sin(ref.yaw);
            this.x=ref.x+c*tx-s*ty;
            this.y=ref.y+s*tx+c*ty;
            this.yaw=wrap(ref.yaw+angle);
            this.rms=rms; this.inliers=n; this.pairs=pairs; this.index=index;
        }
    }

    private static double wrap(double a) { return Math.atan2(Math.sin(a),Math.cos(a)); }

    private static boolean valid(Feature[] points) {
        if (points==null || points.length>MAX_POINTS) return false;
        for (Feature f:points) if (f==null) return false;
        return true;
    }

    int size() { return size; }

    Frame get(int i) {
        if (i<0 || i>=size) throw new IndexOutOfBoundsException();
        return frames[i];
    }

    void replacePose(int i,double x,double y,double yaw) {
        frames[i]=new Frame(x,y,yaw,get(i).points);
    }

    void add(Frame frame) {
        if (size>=MAX_FRAMES || frame==null || frame.points.length<MIN) return;
        frames[size]=frame;
        if (head!=null) index(size);
        size++;
    }

    private static int distance(Feature a, Feature b) {
        long[] x=a.bits,y=b.bits;
        return Long.bitCount(x[0]^y[0])+Long.bitCount(x[1]^y[1])
                +Long.bitCount(x[2]^y[2])+Long.bitCount(x[3]^y[3]);
    }

    // A low mount sees only a few centimetres of floor. Tighten distance
    // tolerances together with the required baseline, using the entire image
    // footprint so a tiny matched patch in a broad scene still fails.
    private static double footprint(Feature[] points) {
        double sx=0,sy=0,sq=0;
        for (Feature p:points) { sx+=p.x; sy+=p.y; sq+=p.x*p.x+p.y*p.y; }
        int n=points.length;
        double variance=sq/n-(sx*sx+sy*sy)/(n*(double)n);
        return Math.max(.35,Math.min(1,Math.sqrt(Math.max(0,variance))/.16));
    }

    /** Mutual nearest neighbours with a ratio test in both directions, including tie rejection. */
    private static final class Pairs {
        final Feature[] src, dst;
        final double[] gate2;
        final double scale;
        int n;
        Pairs(Feature[] current,Feature[] reference) {
            scale=Math.min(footprint(current),footprint(reference));
            int nc=current.length, nr=reference.length;
            int[] back=new int[nr], first=new int[nr], second=new int[nr], forward=new int[nc];
            Arrays.fill(first,257);
            Arrays.fill(second,257);
            for (int i=0;i<nc;i++) {
                int at=-1,best=257,next=257;
                for (int j=0;j<nr;j++) {
                    int d=distance(current[i],reference[j]);
                    if (d<best) { next=best; best=d; at=j; }
                    else if (d<next) next=d;
                    if (d<first[j]) { second[j]=first[j]; first[j]=d; back[j]=i; }
                    else if (d<second[j]) second[j]=d;
                }
                forward[i]=(best<=MAX_DISTANCE && 100*best<85*next) ? at : -1;
            }
            src=new Feature[nc]; dst=new Feature[nc]; gate2=new double[nc];
            for (int i=0;i<nc;i++) {
                int j=forward[i];
                if (j<0 || back[j]!=i || 100*first[j]>=85*second[j]) continue;
                Feature p=src[n]=current[i], q=dst[n]=reference[j];
                // Ground projection is more sensitive to tilt for distant points.
                double gate=Math.min(.055,.019*scale+.013*Math.max(Math.hypot(p.x,p.y),Math.hypot(q.x,q.y)));
                gate2[n++]=gate*gate;
            }
        }

        double error(int i,double c,double s,double tx,double ty) {
            Feature p=src[i], q=dst[i];
            double x=c*p.x-s*p.y+tx-q.x, y=s*p.x+c*p.y+ty-q.y;
            return x*x+y*y;
        }
    }

    static Match match(Frame reference, Feature[] current) {
        if (!valid(current) || current.length<MIN || reference==null || reference.points.length<MIN) return null;
        return solve(reference,current,-1);
    }

    private static Match solve(Frame reference,Feature[] current,int index) {
        boolean global=index>=0;
        Pairs a=new Pairs(current,reference.points);
        int minimum=Math.max(global ? GLOBAL_MIN : MIN, (int)Math.ceil(a.n*(global?.60:.51)));
        if (a.n<minimum) return null;
        int best=0;
        double cost=Double.POSITIVE_INFINITY, c=1, s=0, tx=0, ty=0;
        int combinations=a.n*(a.n-1)/2;
        int seed=0x125f3977, left=0, right=1;
        // Two-point rigid hypothesis. Enumerate small sets, bound work for larger sets.
        for (int k=0;k<Math.min(128,combinations);k++) {
            int i,j;
            if (combinations<=128) {
                i=left; j=right;
                if (++right==a.n) { left++; right=left+1; }
            } else {
                seed=1664525*seed+1013904223;
                i=(seed>>>8)%a.n;
                seed=1664525*seed+1013904223;
                j=(seed>>>8)%(a.n-1);
                if (j>=i) j++;
            }
            Feature u=a.src[i], v=a.src[j], p=a.dst[i], q=a.dst[j];
            double dx=v.x-u.x, dy=v.y-u.y, ex=q.x-p.x, ey=q.y-p.y;
            double r=Math.hypot(dx,dy), d=Math.hypot(ex,ey);
            if (r<.05*a.scale || d<.05*a.scale || Math.abs(r-d)>.055*a.scale) continue;
            double co=(dx*ex+dy*ey)/(r*d), si=(dx*ey-dy*ex)/(r*d);
            double x=.5*(p.x+q.x-co*(u.x+v.x)+si*(u.y+v.y));
            double y=.5*(p.y+q.y-si*(u.x+v.x)-co*(u.y+v.y));
            int count=0;
            double e=0;
            for (int m=0;m<a.n;m++) {
                double err=a.error(m,co,si,x,y);
                if (err<=a.gate2[m]) { count++; e+=err; }
            }
            if (count>best || (count==best && e<cost)) {
                best=count; cost=e; c=co; s=si; tx=x; ty=y;
                if (best==a.n) break;
            }
        }
        if (best<minimum) return null;

        // Reclassify and fit SE(2) by centred cross-covariance. No scale freedom.
        boolean[] keep=new boolean[a.n];
        for (int pass=0;pass<4;pass++) {
            int n=0;
            double u=0,v=0,p=0,q=0;
            boolean changed=false;
            for (int i=0;i<a.n;i++) {
                boolean good=a.error(i,c,s,tx,ty)<=a.gate2[i];
                if (good!=keep[i]) changed=true;
                keep[i]=good;
                if (!good) continue;
                u+=a.src[i].x; v+=a.src[i].y; p+=a.dst[i].x; q+=a.dst[i].y;
                n++;
            }
            if (n<minimum) return null;
            u/=n; v/=n; p/=n; q/=n;
            double xx=0,yy=0,xy=0,dot=0,cross=0;
            for (int i=0;i<a.n;i++) if (keep[i]) {
                double dx=a.src[i].x-u, dy=a.src[i].y-v, ex=a.dst[i].x-p, ey=a.dst[i].y-q;
                xx+=dx*dx; yy+=dy*dy; xy+=dx*dy;
                dot+=dx*ex+dy*ey; cross+=dx*ey-dy*ex;
            }
            double scatter=xx+yy, minor=.5*(scatter-Math.hypot(xx-yy,2*xy));
            double norm=Math.hypot(dot,cross);
            // Compact and nearly linear support, or a large apparent change in camera height.
            if (scatter<n*a.scale*a.scale*(global ? .0036 : .0016)
                    || minor<n*a.scale*a.scale*(global ? .0004 : .000144)
                    || Math.abs(norm/scatter-1)>(global?.05:.08)) return null;
            c=dot/norm; s=cross/norm; tx=p-c*u+s*v; ty=q-s*u-c*v;
            if (changed && pass<3) continue;
            double total=0;
            for (int i=0;i<a.n;i++) if (keep[i]) {
                double error=a.error(i,c,s,tx,ty);
                if (error>a.gate2[i]) return null;
                total+=error;
            }
            double rms=Math.sqrt(total/n);
            if (rms>a.scale*(global ? .025 : .032) || rms*Math.hypot(u,v)/Math.sqrt(scatter)>.055) return null;
            return new Match(reference,tx,ty,Math.atan2(s,c),rms,n,a.n,index);
        }
        return null;
    }

    // Inverted index over short descriptor substrings. Each posting carries a
    // keyframe/point id. Avoid allocating it for very small maps. Derived, never persisted.
    private int[] head;
    private final int[][] next=new int[MAX_FRAMES][];

    private static int key(Feature p,int w) {
        int bits=(int)(p.bits[w>>2] >>> ((w&3)*16));
        return (w<<WORD_BITS) | (bits & ((1<<WORD_BITS)-1));
    }

    private void index(int frame) {
        Feature[] points=frames[frame].points;
        int[] links=next[frame]=new int[points.length*WORDS];
        for (int i=0;i<points.length;i++) for (int w=0;w<WORDS;w++) {
            int k=key(points[i],w);
            links[i*WORDS+w]=head[k];
            head[k]=1+frame*MAX_POINTS+i;
        }
    }

    private int[] votes(Feature[] current,int limit) {
        if (head==null) {
            head=new int[WORDS<<WORD_BITS];
            for (int i=0;i<size;i++) index(i);
        }
        int[] votes=new int[limit], nearest=new int[limit];
        for (int i=0;i<current.length;i++) {
            Feature p=current[i];
            Arrays.fill(nearest,MAX_DISTANCE+1);
            int best=MAX_DISTANCE+1;
            for (int w=0;w<WORDS;w++) {
                int id=head[key(p,w)];
                for (int k=0;id>0 && k<384;k++) {
                    int f=(id-1)/MAX_POINTS, j=(id-1)%MAX_POINTS;
                    if (f<limit && nearest[f]>0) {
                        int d=distance(p,frames[f].points[j]);
                        if (d<nearest[f]) nearest[f]=d;
                        if (d<best) best=d;
                    }
                    id=next[f][j*WORDS+w];
                }
            }
            if (best>MAX_DISTANCE) continue;
            // A ubiquitous texture must not cast a full vote for every frame.
            // Share its budget across near ties; prefer genuinely close descriptors.
            int cut=Math.min(MAX_DISTANCE,best+Math.max(5,best/4));
            int frequency=0;
            for (int d:nearest) if (d<=cut) frequency++;
            int weight=Math.max(1,(MAX_DISTANCE+1-best)/frequency);
            for (int f=0;f<limit;f++) if (nearest[f]<=cut) votes[f]+=weight;
        }
        return votes;
    }

    Match locate(Feature[] current) { return locate(current,size); }

    /** limit is exclusive; tracking may exclude a tail of recent keyframes during loop search. */
    Match locate(Feature[] current,int limit) {
        if (limit<=0 || limit>size || !valid(current) || current.length<GLOBAL_MIN) return null;
        int[] votes=limit>SHORTLIST ? votes(current,limit) : null;
        Match[] candidates=new Match[Math.min(limit,SHORTLIST)];
        int best=-1, bestVotes=0;
        for (int k=0;k<candidates.length;k++) {
            int f=k;
            if (votes!=null) {
                f=0;
                for (int j=1;j<limit;j++) if (votes[j]>votes[f]) f=j;
                if (votes[f]<3) break;
            }
            Match m=candidates[k]=solve(frames[f],current,f);
            if (m!=null && (best<0 || m.inliers>candidates[best].inliers
                    || (m.inliers==candidates[best].inliers && m.rms<candidates[best].rms))) {
                best=k;
                if (votes!=null) bestVotes=votes[f];
            }
            if (votes!=null) votes[f]=-1;
        }
        if (best<0) return null;
        // Don't silently discard strong unchecked hypotheses when the shortlist overflows.
        if (votes!=null) for (int v:votes) if (v>=3 && 5*v>=4*bestVotes) return null;
        Match winner=candidates[best];
        for (Match m:candidates) {
            if (m==null || m==winner || 4*m.inliers<3*winner.inliers) continue;
            if (Math.hypot(winner.x-m.x,winner.y-m.y)>.18
                    || Math.abs(wrap(winner.yaw-m.yaw))>Math.toRadians(12)) return null;
        }
        return winner;
    }

    /** Compact, bounded, big-endian payload with CRC32. Streams remain owned by the caller. */
    void write(OutputStream stream) throws IOException {
        CRC32 crc=new CRC32();
        DataOutputStream out=new DataOutputStream(new BufferedOutputStream(new CheckedOutputStream(stream,crc)));
        out.writeInt(MAGIC); out.writeShort(FORMAT); out.writeShort(size);
        for (int i=0;i<size;i++) {
            Frame f=frames[i];
            out.writeDouble(f.x); out.writeDouble(f.y); out.writeDouble(f.yaw);
            out.writeShort(f.points.length);
            for (Feature p:f.points) {
                out.writeDouble(p.x); out.writeDouble(p.y);
                for (long bits:p.bits) out.writeLong(bits);
            }
        }
        out.flush();
        DataOutputStream end=new DataOutputStream(stream);
        end.writeInt((int)crc.getValue());
        end.flush();
    }

    static VioMap read(InputStream stream) throws IOException {
        CRC32 crc=new CRC32();
        DataInputStream in=new DataInputStream(new CheckedInputStream(stream,crc));
        if (in.readInt()!=MAGIC || in.readUnsignedShort()!=FORMAT) throw new IOException("视觉地图版本不匹配");
        int count=in.readUnsignedShort();
        if (count>MAX_FRAMES) throw new IOException("视觉地图超出关键帧容量");
        VioMap map=new VioMap();
        ByteBuffer buf=ByteBuffer.allocate(48*MAX_POINTS);
        long[] bits=new long[4];
        try {
            for (int i=0;i<count;i++) {
                double x=in.readDouble(),y=in.readDouble(),yaw=in.readDouble();
                int n=in.readUnsignedShort();
                if (n<MIN || n>MAX_POINTS) throw new IOException("关键帧特征数量错误");
                in.readFully(buf.array(),0,n*48);
                buf.position(0);
                Feature[] points=new Feature[n];
                for (int j=0;j<n;j++) {
                    double u=buf.getDouble(),v=buf.getDouble();
                    for (int k=0;k<4;k++) bits[k]=buf.getLong();
                    points[j]=new Feature(u,v,bits);
                }
                map.add(new Frame(x,y,yaw,points));
            }
        } catch (IllegalArgumentException bad) {
            throw new IOException("视觉地图含无效特征或坐标",bad);
        }
        if (new DataInputStream(stream).readInt()!=(int)crc.getValue()) throw new IOException("视觉地图校验失败");
        return map;
    }
}
