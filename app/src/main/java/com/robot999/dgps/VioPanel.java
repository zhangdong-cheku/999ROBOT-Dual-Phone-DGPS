package com.robot999.dgps;

import android.Manifest;
import android.app.*;
import android.content.pm.PackageManager;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.SystemClock;
import android.text.InputType;
import android.view.*;
import android.widget.*;
import java.io.File;
import java.text.SimpleDateFormat;
import java.util.*;
import java.util.function.*;
import static com.robot999.dgps.RawGnssTypes.BaselineSolution;

/** Rover-local map controls. GPS-less operation never assumes that local X,Y are east,north. */
final class VioPanel extends LinearLayout implements VioCamera.Listener,OrbClient.Listener {
    static final int REQUEST=109;
    private static final int BLUE=0xff215dcc,TEAL=0xff00766a,INK=0xff16384a,RED=0xffbf3f34;
    private final Activity owner;
    private final VioCamera camera;
    private final VioPlot plot;
    private final TextView info,start,open,align,tape,orbButton;
    private final boolean installed;
    private OrbClient orb;
    private OrbTrack track;
    private OrbTrack.Sample sample;
    private boolean requestOrb,requestImu;
    private int referenceGeneration;
    private BaselineSolution pendingDd;
    private long pendingDdNs;
    private double[] tapeStart;
    private final BooleanSupplier prepare;
    private final Supplier<FusionEngine> fusion;
    private final VioAlignment transform=new VioAlignment();
    private final ArrayDeque<VioTracker.Fix> fixes=new ArrayDeque<>();
    private final File dir;
    private boolean pending,running,foreground;
    private File selected;
    private double height;
    private boolean load,extend;
    private VioTracker.Fix latest;
    private long drawn,logged,lastEvent;
    private String event="";
    private int knownLoops,knownRelocks;

    VioPanel(Activity owner,BooleanSupplier prepare,Supplier<FusionEngine> fusion) {
        super(owner);
        this.owner=owner; this.prepare=prepare; this.fusion=fusion;
        dir=new File(owner.getFilesDir(),"visual-maps");
        camera=new VioCamera(owner,this);
        setOrientation(VERTICAL);
        setBackgroundColor(0xffffffff);setPadding(dp(6),dp(6),dp(6),dp(5));
        LinearLayout bar=new LinearLayout(owner); addView(bar);
        start=action(bar,"新建视觉地图",TEAL,()->{ if(running) stop(); else configure(null,true); });
        open=action(bar,"加载重定位",BLUE,this::choose);
        installed=OrbClient.installed(owner);
        orbButton=action(bar,"ORB-SLAM3",TEAL,this::chooseOrb);
        align=action(bar,"对齐场地",BLUE,this::register);
        tape=action(bar,"标尺起点",TEAL,this::tapeCheck);
        info=new TextView(owner); info.setTextSize(13);info.setTextColor(INK);
        info.setPadding(dp(6),dp(5),dp(6),dp(5));
        info.setText(installed?"向下看地面可建二维地图，面向场景可选 ORB-SLAM3":"地面 VIO · 后摄向下，可独立运行，无需 GPS 或圆靶");
        addView(info);
        plot=new VioPlot(owner);
        addView(plot,new LayoutParams(-1,dp(220)));
        controls();
    }
    private int dp(int n) { return Math.round(getResources().getDisplayMetrics().density*n); }
    private TextView action(LinearLayout bar,String name,int color,Runnable callback) {
        TextView v=new TextView(owner);v.setGravity(Gravity.CENTER);
        v.setTypeface(Typeface.DEFAULT_BOLD);v.setTextSize(13);
        v.setTextColor(0xffffffff);v.setText(name);v.setOnClickListener(b->callback.run());
        GradientDrawable bg=new GradientDrawable();bg.setCornerRadius(dp(8));bg.setColor(color);v.setBackground(bg);
        LayoutParams p=new LayoutParams(0,dp(42),1);p.setMargins(dp(2),0,dp(2),0);
        bar.addView(v,p);return v;
    }
    private void controls() {
        setKeepScreenOn(running);
        boolean metricMode=running && (track==null || track.inertial);
        tapeStart=null;tape.setText("标尺起点");tape.setVisibility(metricMode?VISIBLE:GONE);
        start.setText(running?(orbActive()?"停止 SLAM":"停止 VIO"):"新建视觉地图");
        open.setVisibility(running?GONE:VISIBLE);align.setVisibility(metricMode?VISIBLE:GONE);
        orbButton.setVisibility(installed && !running?VISIBLE:GONE);
        plot.setMode(orbActive(),metricMode);
        plot.setVisibility(running?VISIBLE:GONE);
    }
    private void toast(String msg) { Toast.makeText(owner,msg,Toast.LENGTH_LONG).show(); }
    private static long now() { return SystemClock.elapsedRealtimeNanos(); }
    private void chooseOrb() {
        new AlertDialog.Builder(owner).setTitle("ORB-SLAM3 · 三维跟踪")
            .setMessage("后摄对准有远近层次的静态场景，缓慢横移。地图仅保留到会话结束，首次解压词典需约 145 MB。\n\n单目 + IMU 可估计米制尺度。未提供机型标定时使用估算参数，仅允许通过可靠双差轨迹自动对齐。\n\n纯视觉无需 IMU，只显示相对轨迹。")
            .setPositiveButton("单目 + IMU",(d,i)->request(true,true))
            .setNeutralButton("纯视觉",(d,i)->request(true,false))
            .setNegativeButton("取消",null).show();
    }
    private void request(boolean useOrb,boolean inertial) {
        if(running || pending) return;
        requestOrb=useOrb; requestImu=inertial; pending=true;
        if(owner.checkSelfPermission(Manifest.permission.CAMERA)==PackageManager.PERMISSION_GRANTED) begin();
        else owner.requestPermissions(new String[]{Manifest.permission.CAMERA},REQUEST);
    }
    private void choose() {
        File[] files=dir.listFiles(f->f.isFile() && f.getName().endsWith(".vmap"));
        if(files==null || files.length==0) { toast("尚无已保存的地图，请先新建视觉地图"); return; }
        Arrays.sort(files,(a,b)->b.getName().compareTo(a.getName()));
        String[] names=new String[files.length];
        for(int i=0;i<files.length;i++) names[i]=files[i].getName().replace(".vmap","")+"  ·  "+files[i].length()/1024+" KB";
        new AlertDialog.Builder(owner).setTitle("选择本机地面特征地图").setItems(names,(d,i)->{
            new AlertDialog.Builder(owner).setTitle(names[i])
                .setMessage("恢复建图时的安装高度，回到拍过的地面，静止约一秒。首次匹配需连续两帧复核。")
                .setPositiveButton("只定位",(a,w)->configure(files[i],false))
                .setNeutralButton("继续建图",(a,w)->configure(files[i],true))
                .setNegativeButton("取消",null).show();
        }).show();
    }
    private EditText field(String hint,String value) {
        EditText v=new EditText(owner); v.setHint(hint); v.setSingleLine();
        v.setInputType(InputType.TYPE_CLASS_NUMBER|InputType.TYPE_NUMBER_FLAG_DECIMAL|InputType.TYPE_NUMBER_FLAG_SIGNED);
        v.setText(value);v.selectAll();return v;
    }
    private static double read(EditText v) { return Double.parseDouble(v.getText().toString().trim()); }
    private void configure(File file,boolean mapping) {
        EditText h=field("镜头到地面垂直高度，毫米",file==null?"":file.getName().replaceAll(".*_([0-9]+)mm.*","$1"));
        new AlertDialog.Builder(owner).setTitle(file==null?"新建地面地图":"核对当前安装高度")
                .setMessage("后摄朝下并固定。输入镜头离地垂直高度（毫米），80～2500。选择有纹理的平坦地面，先静止再慢行。\n前台使用相机和 IMU。地图自动保存特征和关键帧位置，不存照片。")
                .setView(h).setNegativeButton("取消",null).setPositiveButton("启动 VIO",(d,w)->{
                    try {
                        double mm=read(h);
                        if(!(mm>=80 && mm<=2500)) throw new NumberFormatException();
                        height=Math.round(mm)/1000.0;
                        if(!dir.isDirectory() && !dir.mkdirs()) { toast("无法创建本机地图目录");return; }
                        load=file!=null;extend=mapping;
                        selected=load?file:new File(dir,new SimpleDateFormat("yyyyMMdd-HHmmss-SSS",Locale.US)
                                .format(new Date())+"_"+Math.round(mm)+"mm.vmap");
                        request(false,true);
                    } catch(NumberFormatException bad) { toast("请输入 80～2500 毫米的实测高度"); }
                }).show();
    }
    void permitted() {
        if(owner.checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED) {
            pending=false; toast("相机未授权，视觉定位未启动");
        } else begin();
    }
    private void begin() {
        if(!pending || !foreground) return;
        pending=false;
        if(!prepare.getAsBoolean()) return;
        info.setTextColor(INK);
        running=true; latest=null;drawn=logged=lastEvent=0;knownLoops=knownRelocks=0;
        if(requestOrb) {
            track=new OrbTrack(requestImu);
            orb=new OrbClient(owner,this,requestImu);
        }
        dropReference();plot.clear();controls();
        if(orbActive()) {
            info.setText("正在启动 ORB-SLAM3");
            orb.start();
            return;
        }
        info.setText("后摄向下，保持静止 · 等待 IMU 初始化");
        camera.start(selected,load,extend,height);
    }
    void resume() {
        foreground=true;
        if(pending && owner.checkSelfPermission(Manifest.permission.CAMERA)==PackageManager.PERMISSION_GRANTED) begin();
    }
    void pause() { foreground=false; if(running) stop(); }
    boolean active() { return running; }
    void stop() {
        pending=false;
        if(!running) return;
        running=false; latest=null;
        if(orb!=null) {
            orb.stop(); orb=null; track=null; sample=null;
            info.setText("ORB-SLAM3 已停止 · 本次三维地图已释放");
        } else {
            camera.stop();
            info.setText("VIO 已关闭 · 已建地图可从“加载重定位”恢复");
        }
        dropReference();controls();plot.clear();
    }
    void release() { stop();camera.release(); }
    void dropReference() {
        referenceGeneration++;
        pendingDd=null;
        transform.reset(); fixes.clear(); fusion.get().disconnectVio();
        if(orbActive()) { tapeStart=null; tape.setText("标尺起点"); }
    }
    private void tapeCheck() {
        double[] q=VioScale.stationary(fixes,now(),!orbActive());
        if(q==null) { toast("请在实测点保持静止并连续跟踪约一秒");return; }
        if(tapeStart==null) {
            tapeStart=q; tape.setText("标尺终点");
            toast("已记录镜头垂足 A，移动到独立测量的 B 点后停稳"); return;
        }
        double measured=Math.hypot(q[0]-tapeStart[0],q[1]-tapeStart[1]);
        EditText distance=field("独立量取 A–B 水平直线距离，米","");
        new AlertDialog.Builder(owner).setTitle("局部标尺核验").setView(distance)
            .setMessage(String.format(Locale.US,"视觉测得直线距离 %.3f m。请填镜头垂足间实际水平距离，建议至少 2 m。",measured))
            .setNegativeButton("取消",null)
            .setNeutralButton("重设起点",(d,i)->{tapeStart=null;tape.setText("标尺起点");})
            .setPositiveButton("核验",(d,i)->{
                try {
                    double truth=read(distance);
                    if(!(truth>=.2 && truth<=1000)) throw new NumberFormatException();
                    double error=measured-truth;
                    tapeStart=null; tape.setText("标尺起点");
                    new AlertDialog.Builder(owner).setTitle("AB 标尺结果")
                        .setMessage(String.format(Locale.US,"实测基准 %.3f m，视觉 %.3f m\n距离偏差 %+.3f m（%+.2f%%）\n\n本次只核对长度。若多次同向偏差，请复测相机标定与安装参数。",truth,measured,error,100*error/truth))
                        .setPositiveButton("完成",null).show();
                } catch(IllegalArgumentException ex) {toast("请输入 0.2～1000 米的实测距离");}
            }).show();
    }
    private void register() {
        if(transform.ready()) {
            new AlertDialog.Builder(owner).setTitle("解除本次场地对齐？")
                .setMessage("保留视觉地图和本地坐标，停止向东北天融合器提供当前配准位置。")
                .setPositiveButton("解除",(d,w)->dropReference()).setNegativeButton("取消",null).show();return;
        }
        if(orbActive() && (sample==null || !sample.canAnchor())) {
            toast("手动对齐需要机型标定、稳定的惯性尺度和接近水平的后摄朝向"); return;
        }
        int generation=referenceGeneration;
        VioTracker.Fix at=latest;
        if(at==null || !at.measured() || now()-at.ns>350_000_000L || VioScale.stationary(fixes,now())==null) { toast("请先在已知点稳定跟踪");return; }
        LinearLayout form=new LinearLayout(owner);form.setOrientation(VERTICAL);
        form.setPadding(dp(18),0,dp(18),0);
        EditText e=field("东偏移，米",""),n=field("北偏移，米",""),a=field(orbActive()?"后摄光轴方位，真北顺时针度数":"手机顶边朝向，真北顺时针度数","");
        form.addView(e);form.addView(n);form.addView(a);
        new AlertDialog.Builder(owner).setTitle("已测控制点 · 本次会话")
            .setMessage("保持静止。填入镜头垂足相对基站或地图原点的东、北坐标和"
                    +(orbActive()?"后摄光轴在水平面投影":"手机自然方向 +Y")+"的方位角。正北 0°，正东 90°。未测量请取消。")
            .setView(form).setNegativeButton("取消",null).setPositiveButton("对齐",(d,w)->{
                VioTracker.Fix f=latest;
                if(generation!=referenceGeneration || transform.ready() || (orbActive() && (sample==null || !sample.canAnchor()))
                        || f==null || !f.measured() || now()-f.ns>350_000_000L || Math.hypot(f.x-at.x,f.y-at.y)>.04
                        || Math.abs(VioTracker.wrap(f.yaw-at.yaw))>.06 || f.relocks!=at.relocks) {
                    toast("已移动或跟踪中断，请重新测量");return;
                }
                try { transform.anchor(f.x,f.y,f.yaw,read(e),read(n),read(a)); toast("已按控制点对齐"); }
                catch(IllegalArgumentException ex) { toast("需填写有效的东、北坐标和方位角"); }
            }).show();
    }
    void differential(long ns,BaselineSolution s) {
        if(!running || s==null || !s.ambiguityFixedOrCalibrated || transform.ready()) return;
        if(orbActive() && (sample==null || !sample.canRegister() || now()-sample.fix.ns>350_000_000L)) return;
        // A slow frame can be delivered after its corresponding independent DD fix.
        // Wait for the first frame at or beyond the epoch before choosing the closer side.
        if(orbActive() && sample.fix.ns<ns) {
            pendingDd=s; pendingDdNs=ns;
            return;
        }
        VioTracker.Fix nearest=null;
        for(VioTracker.Fix f:fixes)
            if(nearest==null || Math.abs(f.ns-ns)<Math.abs(nearest.ns-ns)) nearest=f;
        if(nearest!=null && Math.abs(nearest.ns-ns)<=90_000_000L &&
            transform.pair(ns,nearest.x,nearest.y,s.eastM,s.northM,s.r95HorizontalM))
            toast("视觉地图已自动对齐连续双差轨迹");
    }
    @Override public void status(String text,boolean ended) {
        if(orbActive()) return;
        if(ended) { stop();info.setTextColor(RED); }
        info.setText(text);
    }
    @Override public void frame(VioTracker.Fix f,VioCamera.Cloud cloud,String save) {
        if(!running || !foreground || orbActive()) return;
        long t=now();
        if(t-f.ns>400_000_000L || f.ns>t) return;
        latest=f;
        if(f.relocks!=knownRelocks || f.loops!=knownLoops) {
            event=f.message; lastEvent=t; knownRelocks=f.relocks; knownLoops=f.loops;
        }
        fuse(f,t);
        plot.drawFix(f,cloud);
        if(t-drawn<150_000_000L) return;
        drawn=t;
        info.setTextColor(f.measured()?INK:RED);
        String msg=(t-lastEvent<1_200_000_000L && f.measured() && lastEvent>0?event:f.message)
                +" · "+(transform.ready()?transform.manual()?"控制点对齐":"双差对齐":"局部地图")+" · "+save;
        if(f.usable()) msg+=String.format(Locale.US,"\nX %+.3f   Y %+.3f m   偏航 %+.1f°",f.x,f.y,Math.toDegrees(f.yaw));
        info.setText(msg+"\n内点 "+f.inliers+"/"+f.features+"   关键帧 "+f.keys+"   回环 "+f.loops+"   重定位 "+f.relocks);
    }
    private void fuse(VioTracker.Fix f,long t) {
        if(f.measured()) {
            if(f.state==VioTracker.State.RELOCALIZED || (!fixes.isEmpty() && f.ns-fixes.peekLast().ns>300_000_000L))
                fixes.clear();
            fixes.add(f);while(fixes.size()>32)fixes.removeFirst();
            double[] en=transform.project(f.x,f.y,f.sigma);
            if(en!=null) {
                FusionEngine engine=fusion.get();
                if(f.state==VioTracker.State.RELOCALIZED)engine.disconnectVio();
                engine.advance(t);engine.vio(f.ns,en[0],en[1],en[2]);
            }
        } else {
            fixes.clear();
            if(!f.usable()) fusion.get().disconnectVio();
        }
    }
    boolean orbActive() { return orb!=null; }
    String orbSummary() { return sample==null?info.getText().toString():sample.coordinates(); }
    String orbReference() {
        if(!track.inertial) return "轨迹投影为初始相机 X/Z 平面。纯视觉没有米制尺度，不参与差分融合。";
        return "惯性初始化后，Z 向上。"+(transform.ready()?"已对齐场地，仅向融合器提交水平位置。":
                "X/Y 为局部坐标，场地对齐后才可融合。");
    }
    @Override public void orbStatus(String text,boolean failed) {
        if(!orbActive()) return;
        if(failed) { stop(); info.setTextColor(RED); }
        info.setText(text);
    }
    @Override public void orbFrame(long ns,long cameraNs,double[] raw,boolean calibrated) {
        if(!orbActive() || !foreground) return;
        long t=now();
        int before=track.segment;
        try { sample=track.update(t,ns,cameraNs,raw,calibrated); }
        catch(IllegalArgumentException ex) { orbStatus(ex.getMessage(),true);return; }
        if(track.segment!=before) {
            dropReference();plot.clear();
        }
        VioTracker.Fix f=latest=sample.fix;
        if(sample.canRegister()) {
            fuse(f,t);
            if(pendingDd!=null && ns>=pendingDdNs) {
                BaselineSolution dd=pendingDd; pendingDd=null;
                differential(pendingDdNs,dd);
            }
        }
        plot.drawFix(f,null);
        if(t-drawn<150_000_000L) return;
        drawn=t;
        info.setTextColor(f.state==VioTracker.State.LOST?RED:INK);
        String ref=!track.inertial?"仅相对轨迹":transform.ready()?
                (transform.manual()?"控制点对齐":"双差对齐"):"未对齐";
        info.setText("ORB-SLAM3 · "+(calibrated?"机型标定":"估算参数")+" · "+ref+"\n"
                +f.message+(f.measured()?"\n"+sample.coordinates():"")
                +"\n跟踪点 "+f.inliers+"/"+f.features+"   关键帧 "+f.keys
                +"   地图 "+(int)raw[2]+"   修订 "+(int)raw[3]);
    }
    VioTracker.Fix current(long t) {
        if(!running || latest==null) return null;
        if(t-latest.ns>450_000_000L) {
            if(orbActive()) {
                track.interrupt(); sample=null; dropReference(); plot.clear();
            } else { fixes.clear(); plot.expire(); fusion.get().disconnectVio(); }
            latest=null;
            info.setText("帧已过期 · 等待视觉及 IMU 同步"); return null;
        }
        return latest;
    }
    String json(long t) {
        VioTracker.Fix f=current(t);
        if(f==null || logged==f.ns) return null;
        logged=f.ns;
        if(orbActive()) return sample.json(transform.ready());
        String pose=f.usable()?String.format(Locale.US,",\"x\":%.6f,\"y\":%.6f,\"yaw_rad\":%.6f",f.x,f.y,f.yaw):"";
        return "{\"role\":\"vio\",\"elapsed_ns\":"+f.ns+",\"map\":\""+selected.getName()+"\",\"state\":\""+f.state
                +"\",\"measured\":"+f.measured()+",\"registered\":"+transform.ready()+",\"inliers\":"+f.inliers
                +",\"features\":"+f.features+",\"keyframes\":"+f.keys+",\"loops\":"+f.loops+",\"relocks\":"+f.relocks+pose+"}";
    }
}
