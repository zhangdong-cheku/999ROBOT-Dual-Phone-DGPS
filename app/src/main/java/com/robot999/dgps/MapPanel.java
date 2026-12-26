package com.robot999.dgps;

import android.app.*;
import android.content.Intent;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.Uri;
import android.text.InputType;
import android.view.*;
import android.widget.*;
import org.json.JSONObject;
import java.io.*;
import java.nio.file.*;
import java.util.Locale;
import java.util.concurrent.*;
import java.util.function.Supplier;
import static com.robot999.dgps.RawGnssTypes.BaselineSolution;

/** File import and map output belong to the rover. The filter remains map independent. */
final class MapPanel extends LinearLayout {
    static final int PICK=531;
    private static final int BLUE=0xff245bd6, GREEN=0xff00776c, GRAY=0xff49657c, INK=0xff143145;
    private static final String CREDIT="© OpenStreetMap contributors · ODbL";
    private final Activity owner;
    private final Supplier<AuxFrame> peer;
    private final ExecutorService io=Executors.newSingleThreadExecutor();
    private final TextView info,credit,matchButton,title,retryButton;
    private final HighResMapView view;
    private final LinearLayout controls;
    private MapArchive archive;
    private OnlineTiles online;
    private SiteMap map;
    private RouteMatcher matcher;
    private RouteMatcher.Result out;
    private boolean enabled,loading,closed;
    private long last;
    private final File imported;
    private double[] geographic;

    MapPanel(Activity owner,Supplier<AuxFrame> peer) {
        super(owner);
        this.owner=owner; this.peer=peer;
        imported=new File(owner.getFilesDir(),"site-map.zip");
        setOrientation(VERTICAL);
        setBackgroundColor(0xffffffff);
        setPadding(dp(7),dp(7),dp(7),dp(7));
        LinearLayout row=new LinearLayout(owner);
        addView(row);
        title=action(row,"高清地图 ▾",BLUE,this::choose);
        action(row,"导入 ZIP",GRAY,this::pick);
        action(row,"开放地图",GREEN,this::networkDialog);
        info=label(13); addView(info);
        view=new HighResMapView(owner,io);
        addView(view,new LayoutParams(-1,dp(300)));
        credit=label(12); addView(credit);
        controls=new LinearLayout(owner); addView(controls);
        action(controls,"全图",GRAY,view::overview);
        action(controls,"跟随",GRAY,view::center);
        matchButton=action(controls,"路线约束",GREEN,this::toggle);
        retryButton=action(controls,"重试",GRAY,view::retry);
        action(controls,"关闭",GRAY,()->set(null,null));
        set(null,null);
    }
    private int dp(int n) { return Math.round(getResources().getDisplayMetrics().density*n); }
    private TextView label(int size) {
        TextView v=new TextView(owner);
        v.setTextColor(INK); v.setTextSize(size);
        v.setPadding(dp(4),dp(5),dp(4),dp(5));
        return v;
    }
    private TextView action(LinearLayout row,String s,int color,Runnable handler) {
        TextView t=label(13); t.setText(s);
        t.setTextColor(0xffffffff); t.setGravity(Gravity.CENTER);
        t.setTypeface(Typeface.DEFAULT_BOLD);
        GradientDrawable bg=new GradientDrawable();
        bg.setCornerRadius(dp(7)); bg.setColor(color);
        t.setBackground(bg); t.setOnClickListener(v->handler.run());
        LayoutParams lp=new LayoutParams(0,dp(40),1);
        lp.setMargins(dp(2),0,dp(2),0); row.addView(t,lp);
        return t;
    }
    private void message(String s) { Toast.makeText(owner,s,Toast.LENGTH_LONG).show(); }
    private void choose() {
        if(loading) return;
        new AlertDialog.Builder(owner).setTitle("选择底图")
            .setItems(new String[]{"最近导入的离线地图","室内示例 · 1 cm/像素","杭州西湖 · 开放地图示例","导入离线 ZIP","在线 OpenStreetMap"},
                (d,i)->{
                    if(i==0) {
                        if(imported.isFile()) load(null,null); else pick();
                    } else if(i==1) load(null,"demo.zip");
                    else if(i==2) load(null,"Hangzhou-OSM-demo.zip");
                    else if(i==3) pick();
                    else networkDialog();
                }).show();
    }
    private void pick() {
        if(loading) return;
        Intent intent=new Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE).setType("*/*");
        try { owner.startActivityForResult(intent,PICK); }
        catch(android.content.ActivityNotFoundException e) { message("系统没有文件选择器"); }
    }
    void open(Uri uri) {
        if(!"content".equals(uri.getScheme())) { message("请选择文件提供器中的 ZIP"); return; }
        load(uri,null);
    }
    private static void close(Closeable source) {
        if(source!=null) try {source.close();} catch(IOException ignored) {}
    }
    private void load(Uri uri,String asset) {
        final boolean demo=asset!=null;
        if(loading || closed) return;
        loading=true; title.setText("校验中…");
        io.execute(()->{
            File tmp=null;
            MapArchive opened=null;
            try {
                File chosen=imported;
                if(uri!=null || demo) {
                    tmp=File.createTempFile("map-",".zip",owner.getFilesDir());
                    try(InputStream stream=demo?owner.getAssets().open(asset):owner.getContentResolver().openInputStream(uri);
                        OutputStream dest=new BufferedOutputStream(new FileOutputStream(tmp))) {
                        if(stream==null) throw new IOException("读取失败");
                        byte[] buf=new byte[65536];
                        long total=0;
                        for(int n;(n=stream.read(buf))!=-1;) {
                            if((total+=n)>256L*1024*1024) throw new IOException("地图包超过 256 MiB");
                            dest.write(buf,0,n);
                        }
                    }
                    chosen=tmp;
                }
                opened=new MapArchive(chosen);
                if(demo && !opened.map.demo) throw new IOException("示例标记缺失");
                // Decode the overview before replacing the user's last valid import.
                opened.load(opened.map.level,0,0).recycle();
                if(uri!=null) Files.move(tmp.toPath(),imported.toPath(),StandardCopyOption.ATOMIC_MOVE,StandardCopyOption.REPLACE_EXISTING);
                final MapArchive ready=opened;
                owner.runOnUiThread(()->{
                    if(closed) { close(ready); return; }
                    loading=false; title.setText("高清地图 ▾");
                    set(ready,null);
                });
            } catch(Exception e) {
                close(opened);
                owner.runOnUiThread(()->{
                    if(closed) return;
                    loading=false; title.setText("高清地图 ▾");
                    message("地图加载失败，请检查 ZIP 格式、瓦片及可用空间。"+e.getMessage());
                });
            } finally {
                if(tmp!=null && tmp.exists()) tmp.delete();
            }
        });
    }
    private EditText angle(String hint,double value) {
        EditText box=new EditText(owner);
        box.setHint(hint); box.setSingleLine(true);
        box.setInputType(InputType.TYPE_CLASS_NUMBER|InputType.TYPE_NUMBER_FLAG_DECIMAL|InputType.TYPE_NUMBER_FLAG_SIGNED);
        if(Double.isFinite(value)) box.setText(String.format(Locale.US,"%.8f",value));
        return box;
    }
    private void networkDialog() {
        if(loading) return;
        AuxFrame b=peer.get();
        boolean usable=b!=null && b.hasFix() && (b.flags&AuxFrame.MOVING)==0;
        LinearLayout form=new LinearLayout(owner);
        form.setOrientation(VERTICAL); form.setPadding(dp(20),0,dp(20),0);
        EditText longitude=angle("WGS84 经度",usable?b.lon:Double.NaN);
        EditText latitude=angle("WGS84 纬度",usable?b.lat:Double.NaN);
        form.addView(longitude); form.addView(latitude);
        String msg=(usable?String.format(Locale.US,"已填入基站系统位置，报告精度 %.1f m。",b.accuracy):"请填写基站的 WGS84 坐标。")
                +"地图以该点为固定原点。更换基站后请重新打开。仅作地理参考。\n打开后向 tile.openstreetmap.org 请求可见区域，服务方可推知大致位置。";
        new AlertDialog.Builder(owner).setTitle("开放地图 · 基站坐标").setMessage(msg).setView(form)
                .setNegativeButton("取消",null).setPositiveButton("联网查看",(d,w)->{
                    try {
                        double lon=Double.parseDouble(longitude.getText().toString().trim());
                        double lat=Double.parseDouble(latitude.getText().toString().trim());
                        set(null,new OnlineTiles(owner.getApplicationContext(),lon,lat));
                    } catch(RuntimeException ex) { message("请检查 WGS84 经度及纬度范围"); }
                }).show();
    }
    private void set(MapArchive zip,OnlineTiles net) {
        if(loading) { message("请等待当前导入完成"); return; }
        MapArchive old=archive; OnlineTiles oldNet=online;
        archive=zip; online=net;
        map=net!=null?net.map:zip!=null?zip.map:null;
        matcher=map==null?null:new RouteMatcher(map);
        int visibility=map==null?GONE:VISIBLE;
        view.setVisibility(visibility); controls.setVisibility(visibility);
        String source=net!=null?CREDIT:zip!=null?zip.attribution:"";
        credit.setVisibility(source.isEmpty()?GONE:VISIBLE);
        credit.setText(source);
        credit.setOnClickListener(null);
        if(source.contains("OpenStreetMap")) {
            credit.setTextColor(BLUE);
            credit.setOnClickListener(v->{
                try { owner.startActivity(new Intent(Intent.ACTION_VIEW,Uri.parse("https://www.openstreetmap.org/copyright"))); }
                catch(android.content.ActivityNotFoundException ignored) { message("https://www.openstreetmap.org/copyright"); }
            });
        }
        boolean canMatch=map!=null && !map.demo && !map.routes.isEmpty() && map.sigma<=.75;
        matchButton.setVisibility(canMatch?VISIBLE:GONE);
        retryButton.setVisibility(online==null?GONE:VISIBLE);
        view.setMap(zip,net);
        reset();
        if(old!=null || oldNet!=null) io.execute(()->{close(old); close(oldNet);});
    }
    private void toggle() {
        if(loading) return;
        if(enabled) { reset(); return; }
        final SiteMap selected=map;
        new AlertDialog.Builder(owner).setTitle("确认场地配准")
                .setMessage("请核对基站天线原点、真北、比例尺和实测可通行路线。配准错误会偏移轨迹。\n只在本次会话启用，原始融合坐标和测精结果保留。")
                .setNegativeButton("取消",null).setPositiveButton("已核对，启用",(d,i)->{
                    if(map!=selected || selected==null || selected.demo) return;
                    reset(); enabled=true; matchButton.setText("停用约束"); info.setText(summary()+" · 等待独立观测");
                }).show();
    }
    private String summary() {
        if(map==null) return "室内平面图 · 室外正射图 · OpenStreetMap";
        if(online!=null) return "开放地图 · 基站坐标固定 · 仅供参考";
        return String.format(Locale.US,"%s · %.3f m/px · %d 条路线",map.name,map.mpp,map.routes.size());
    }
    void reset() {
        enabled=false; last=0; out=null; geographic=null;
        if(matcher!=null) matcher.reset();
        view.reset(); matchButton.setText("路线约束");
        info.setText(summary()+(map!=null && map.demo?" · 仅预览":""));
    }
    void update(BaselineSolution sol,long anchor,boolean eligible) {
        if(map==null || map.demo || closed) return;
        if(sol==null) {
            last=0; out=null; geographic=null; matcher.reset(); view.reset();
            info.setText(summary()+" · 等待定位"); return;
        }
        AuxFrame b=peer.get();
        if(b!=null && b.hasFix() && (b.flags&AuxFrame.NETWORK_FIX)==0
                && !map.plausibleBase(b.lon,b.lat,b.accuracy)) {
            if(enabled) reset();
            last=0; geographic=null; view.reset();
            out=new RouteMatcher.Result("基站与地图原点相距过远");
            info.setText(summary()+" · "+out.status);
            return;
        }
        boolean inside=map.contains(sol.eastM,sol.northM);
        double[][] cov=sol.covEnu;
        out=enabled?matcher.update(anchor,eligible,sol.eastM,sol.northM,sol.velEastMps,sol.velNorthMps,
                cov[0][0],cov[0][1],cov[1][1]):new RouteMatcher.Result(inside?"底图叠加":"图外");
        boolean ok=out.matched();
        double e=ok?out.east:sol.eastM, n=ok?out.north:sol.northM;
        geographic=map.wgs84(e,n);
        String msg=summary()+" · "+out.status;
        if(ok) msg+=String.format(Locale.US,"\n%s  东 %+.3f  北 %+.3f m  修正 %.3f m",out.route,e,n,out.delta);
        if(geographic!=null) msg+=String.format(Locale.US,"\nWGS84  经 %.7f  纬 %.7f",geographic[0],geographic[1]);
        info.setText(msg);
        view.plot(sol,out,anchor!=last); last=anchor;
    }
    String json() {
        if(map==null || map.demo || out==null) return "";
        String s=",\"map_name\":"+JSONObject.quote(map.name)+",\"map_status\":"+JSONObject.quote(out.status);
        if(out.matched()) s+=String.format(Locale.US,",\"map_east\":%.5f,\"map_north\":%.5f,\"map_delta\":%.5f,\"map_route\":%s",
                out.east,out.north,out.delta,JSONObject.quote(out.route));
        if(geographic!=null) s+=String.format(Locale.US,",\"map_lon\":%.9f,\"map_lat\":%.9f",geographic[0],geographic[1]);
        return s;
    }
    void release() {
        closed=true; view.setMap(null,null);
        io.execute(()->{close(archive);close(online);});
        io.shutdown();
    }
}
