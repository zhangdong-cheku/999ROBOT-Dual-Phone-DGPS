package com.robot999.dgps;

import android.Manifest;
import android.location.Location;
import android.location.LocationManager;
import static com.robot999.dgps.FusionEngine.recent;
import android.annotation.SuppressLint;
import android.app.*;
import android.content.*;
import android.content.pm.PackageManager;
import android.content.res.ColorStateList;
import android.graphics.*;
import android.graphics.drawable.*;
import android.os.*;
import android.provider.Settings;
import android.text.InputType;
import android.view.*;
import android.widget.*;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;

/** Two roles, one APK. Sensor and network events rendezvous on the main thread. */
@SuppressWarnings("deprecation")
@SuppressLint({"SetTextI18n", "MissingPermission"})
public final class MainActivity extends Activity implements AndroidGnssCollector.Listener, UdpDiffLink.RoverPacketListener, RadioSink {
    private static final int BG = 0xFFF1F5F8, INK = 0xFF112A40, GRAY = 0xFF587086,
            GREEN = 0xFF00776C, BLUE = 0xFF2563EB, AQUA = 0xFFD8F5EE, RED = 0xFFCF3846, WHITE = Color.WHITE;

    private static final int MODE_DIAG = 0, MODE_BASE = 1, MODE_ROVER = 2;
    private int currentMode = MODE_ROVER;

    private AndroidGnssCollector collector;
    private UdpDiffLink udpLink;
    private final DgpsEngine engine = new DgpsEngine();

    private RawGnssTypes.GnssEpoch latestLocalEpoch;
    private RawGnssTypes.BaselineSolution latestSolution;
    private String lastBaseSenderIp = "";

    private RawGnssTypes.HardwareCapabilityReport hardware;
    private final Handler handler = new Handler(Looper.getMainLooper());
    private final PrecisionJudge fusedJudge = new PrecisionJudge();
    private FusionEngine fusion = new FusionEngine();
    private EpochMatcher matcher = new EpochMatcher();
    private BeaconCamera camera;
    private PeerRadios radios;
    private TextView hardwareText, statusText, rangeButton, visualButton, calibrateButton;
    private boolean visible, useRadio, useCamera, baseMoving;
    private String radioStatus="", cameraStatus="", linkError="", targetIp="", localIp="";
    private long lastPeer, baseId, baseSeq, lastAux, pressureTime, motionUntil, lastUiSample;
    private long started, lastTx, lastNetworkCheck, lastCalib, previousSession;
    private long lastConstrainedEpoch;
    private AuxFrame baseFrame;
    private double cameraDiameter, pressure;
    private Location gpsFix, networkFix;
    private static final int REQ_GPS=101, REQ_CAMERA=102, REQ_RADIO=103, REQ_AUDIO=104;
    private TextView audioButton;
    private AcousticRange acoustic;
    private String audioStatus="";
    private long audioUntil;
    private boolean awaitingAudio, foregroundOnly;
    private static long now() { return SystemClock.elapsedRealtimeNanos(); }

    private boolean recordingJsonl = false;
    private BufferedWriter logWriter;
    private File currentLogFile;

    // UI elements
    private TextView gradePill, btnStartStop, tabDiag, tabBase, tabRover;
    private TextView card1Title, card1Body, card2Title, card2Body, footerDiag;
    private RadarPlotView radarView;
    private MapPanel mapPanel;
    private VioPanel vio;
    private LinearLayout roverActionRow;
    private TextView btnOriginCalib, btnTapeVerify, btnTargetIp, btnRecordLog;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        collector = new AndroidGnssCollector(this, this);
        udpLink = new UdpDiffLink(this, this);
        radios = new PeerRadios(this, this);
        camera = new BeaconCamera(this, this::beaconObservation);
        localIp = UdpDiffLink.getLocalIpv4Summary();

        ScrollView scroll = new ScrollView(this);
        scroll.setBackgroundColor(BG);
        scroll.setFillViewport(true);

        LinearLayout page = column();
        page.setBackgroundColor(BG);
        if (Build.VERSION.SDK_INT >= 30) getWindow().setDecorFitsSystemWindows(false);
        getWindow().getDecorView().setSystemUiVisibility(
                View.SYSTEM_UI_FLAG_LIGHT_STATUS_BAR | View.SYSTEM_UI_FLAG_LIGHT_NAVIGATION_BAR);
        page.setOnApplyWindowInsetsListener((v, insets) -> {
            int top = Build.VERSION.SDK_INT >= 30 ? insets.getSystemWindowInsetTop() : dp(20);
            int bot = Build.VERSION.SDK_INT >= 30 ? insets.getSystemWindowInsetBottom() : dp(12);
            v.setPadding(dp(16), top + dp(10), dp(16), bot + dp(14));
            return insets;
        });

        // 1. Header
        LinearLayout head = row();
        ImageView icon = new ImageView(this);
        icon.setImageResource(R.drawable.ic_satellite);
        head.addView(icon, lp(36, 36, 0));
        TextView title = text("999ROBOT 融合定位", 18, INK, true);
        title.setPadding(dp(10), 0, 0, 0);
        head.addView(title, lp(0, -2, 1));
        gradePill = text("待机未启动", 12, WHITE, true);
        gradePill.setPadding(dp(10), dp(5), dp(10), dp(5));
        gradePill.setBackground(fill(GRAY, 14));
        head.addView(gradePill, lp(-2, -2, 0));
        page.addView(head, lp(-1, -2, 0));
        gap(page, 10);

        // 2. Mode Segmented Tabs
        LinearLayout tabs = row();
        tabs.setBackground(fill(WHITE, 16));
        tabs.setPadding(dp(4), dp(4), dp(4), dp(4));
        tabDiag = tabButton("1. 硬件体检", () -> switchMode(MODE_DIAG));
        tabBase = tabButton("2. 基准站 Base", () -> switchMode(MODE_BASE));
        tabRover = tabButton("3. 流动站 Rover", () -> switchMode(MODE_ROVER));
        tabs.addView(tabDiag, lp(0, 38, 1));
        tabs.addView(tabBase, lp(0, 38, 1));
        tabs.addView(tabRover, lp(0, 38, 1));
        page.addView(tabs, lp(-1, 46, 0));
        gap(page, 10);

        // 3. Telemetry Card 1 (Coordinates / Hardware summary)
        LinearLayout c1 = column();
        c1.setBackground(fill(WHITE, 18));
        c1.setPadding(dp(14), dp(10), dp(14), dp(10));
        card1Title = text("相对基准站三维坐标 (ENU)", 13, GRAY, true);
        card1Body = text("点击底部 [启动高精度定位] 开始采集 Android 10+ 原始载波", 15, INK, true);
        card1Body.setTypeface(Typeface.MONOSPACE);
        c1.addView(card1Title, lp(-1, -2, 0));
        gap(c1, 4);
        c1.addView(card1Body, lp(-1, -2, 0));
        page.addView(c1, lp(-1, -2, 0));
        gap(page, 8);

        // 4. Telemetry Card 2 (Precision Judgment R95 / CEP50 / HDOP / Ground-Truth Verifier)
        LinearLayout c2 = column();
        c2.setBackground(fill(WHITE, 18));
        c2.setPadding(dp(14), dp(10), dp(14), dp(10));
        card2Title = text("实时精度判定 (R95 / CEP50 / 误差椭圆 / 标尺真值核验)", 13, GRAY, true);
        card2Body = text("R95=-- cm | CEP50=-- cm | V95=-- cm | 共视=0 载波=0", 13, INK, false);
        card2Body.setTypeface(Typeface.MONOSPACE);
        c2.addView(card2Title, lp(-1, -2, 0));
        gap(c2, 4);
        c2.addView(card2Body, lp(-1, -2, 0));
        page.addView(c2, lp(-1, -2, 0));
        gap(page, 8);

        // 5. 2D ENU Radar & 95% Error Ellipse Scope
        vio=new VioPanel(this,this::prepareVio,()->fusion);
        page.addView(vio,lp(-1,-2,0));
        gap(page,6);
        radarView = new RadarPlotView(this);
        page.addView(radarView, lp(-1, 235, 0));
        gap(page, 6);
        mapPanel=new MapPanel(this,()->recent(now(),lastAux,2.5)?baseFrame:null);
        page.addView(mapPanel,lp(-1,-2,0));
        gap(page, 8);

        // 6. Rover Precision Calibration & Ground-Truth Verification Action Row
        roverActionRow = row();
        btnOriginCalib = smallAction("已知起点", BLUE, this::promptKnownOriginCalibration);
        btnTapeVerify = smallAction("3分钟快测", GREEN, this::promptRapidAccuracyWizard);
        btnTargetIp = smallAction("对端IP", GRAY, this::promptUnicastIp);
        btnRecordLog = smallAction("录日志", GRAY, this::toggleJsonlLogging);
        roverActionRow.addView(btnOriginCalib, lp(0, 40, 1.15f));
        spaceH(roverActionRow, 6);
        roverActionRow.addView(btnTapeVerify, lp(0, 40, 1.25f));
        spaceH(roverActionRow, 6);
        roverActionRow.addView(btnTargetIp, lp(0, 40, 0.85f));
        spaceH(roverActionRow, 6);
        roverActionRow.addView(btnRecordLog, lp(0, 40, 0.85f));
        page.addView(roverActionRow, lp(-1, 42, 0));
        gap(page, 8);

        LinearLayout aids=row();
        visualButton=smallAction("视觉辅助", BLUE, this::visualOptions);
        calibrateButton=smallAction("视觉定标", GREEN, this::calibrateCamera);
        rangeButton=smallAction("无线辅助", GRAY, this::toggleRadio);
        aids.addView(visualButton, lp(0,40,1));
        spaceH(aids,6);
        aids.addView(calibrateButton, lp(0,40,1));
        spaceH(aids,6);
        aids.addView(rangeButton, lp(0,40,1));
        page.addView(aids,lp(-1,-2,0));
        audioButton=smallAction("实验 · 双机声学测距",GRAY,this::toggleAudio);
        page.addView(audioButton,lp(-1,38,0));
        gap(page,10);
        statusText=text("",13,INK,true);
        page.addView(statusText,lp(-1,-2,0));
        gap(page,6);
        hardwareText=text("",12,GRAY,false);
        page.addView(hardwareText,lp(-1,-2,0));
        gap(page,6);
        footerDiag = text("本机 IP: " + UdpDiffLink.getLocalIpv4Summary() + " · UDP 端口 19990", 12, GRAY, false);
        page.addView(footerDiag, lp(-1, -2, 0));
        gap(page, 8);

        btnStartStop = smallAction("启动融合定位", GREEN, this::toggleTracking);
        btnStartStop.setTextSize(16);
        page.addView(btnStartStop, lp(-1, 48, 0));

        scroll.addView(page);
        setContentView(scroll);
        switchMode(MODE_ROVER);
    }

    private boolean rover() { return currentMode==MODE_ROVER; }
    private boolean base() { return currentMode==MODE_BASE; }
    private void toast(String message) { Toast.makeText(this,message,Toast.LENGTH_LONG).show(); }
    private void pill(String message,int color) {
        if (message.contentEquals(gradePill.getText())) return;
        gradePill.setText(message);
        gradePill.setBackground(fill(color,14));
    }

    private void switchMode(int mode) {
        if ((collector.isRunning() || recordingJsonl) && currentMode!=mode) stopAllTracking();
        if (currentMode!=mode) { targetIp=""; udpLink.setUnicastTargetIp(""); }
        currentMode=mode;
        styleTab(tabDiag, mode==MODE_DIAG);
        styleTab(tabBase, base());
        styleTab(tabRover, rover());
        radarView.setVisibility(rover()?View.VISIBLE:View.GONE);
        mapPanel.setVisibility(rover()?View.VISIBLE:View.GONE);
        vio.setVisibility(rover()?View.VISIBLE:View.GONE);
        btnOriginCalib.setVisibility(base()?View.GONE:View.VISIBLE);
        btnOriginCalib.setText(rover()?"已知起点":"开发者选项");
        btnTapeVerify.setVisibility(rover()?View.VISIBLE:View.GONE);
        btnTargetIp.setVisibility(mode==MODE_DIAG?View.GONE:View.VISIBLE);
        visualButton.setVisibility(mode==MODE_DIAG?View.GONE:View.VISIBLE);
        visualButton.setText(base()?"显示基站圆靶":useCamera?"关闭视觉":"视觉辅助");
        calibrateButton.setVisibility(rover()?View.VISIBLE:View.GONE);
        rangeButton.setVisibility(mode==MODE_DIAG?View.GONE:View.VISIBLE);
        audioButton.setVisibility(mode==MODE_DIAG?View.GONE:View.VISIBLE);
        refresh();
    }

    private void toggleTracking() {
        if (collector.isRunning()) { stopAllTracking(); return; }
        if (!hasRequiredPermissions()) {
            ArrayList<String> perms=new ArrayList<>(Arrays.asList(Manifest.permission.ACCESS_FINE_LOCATION,
                    Manifest.permission.ACCESS_COARSE_LOCATION));
            if (Build.VERSION.SDK_INT>=33) perms.add(Manifest.permission.POST_NOTIFICATIONS);
            requestPermissions(perms.toArray(new String[0]),REQ_GPS);
        } else startAllTracking();
    }
    private boolean hasRequiredPermissions() {
        return checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION)==PackageManager.PERMISSION_GRANTED;
    }
    @Override public void onRequestPermissionsResult(int code,String[] permissions,int[] result) {
        super.onRequestPermissionsResult(code,permissions,result);
        if (code==VioPanel.REQUEST) {
            if(rover()) vio.permitted(); else vio.stop();
        } else if (code==REQ_GPS) {
            if (hasRequiredPermissions()) startAllTracking();
            else new AlertDialog.Builder(this).setTitle("未授权精确位置")
                    .setMessage("可仅在前台使用惯性、气压和手动开启的视觉或声学辅助。基站会向同一局域网发送会话号、气压和扰动状态。")
                    .setPositiveButton("仅前台采集",(d,w)->startAllTracking())
                    .setNegativeButton("取消",null).show();
        } else if (code==REQ_AUDIO && collector.isRunning()) {
            awaitingAudio=checkSelfPermission(Manifest.permission.RECORD_AUDIO)==PackageManager.PERMISSION_GRANTED;
            if (awaitingAudio && visible) startAudio();
            else if (!awaitingAudio) toast("麦克风未授权，声学测距已关闭");
        } else if (code==REQ_CAMERA && rover() && collector.isRunning()) {
            if (checkSelfPermission(Manifest.permission.CAMERA)==PackageManager.PERMISSION_GRANTED) enableCamera();
            else toast("未开启相机，其余观测继续");
        } else if (code==REQ_RADIO && collector.isRunning()) enableRadio();
    }

    @Override protected void onActivityResult(int request,int result,Intent data) {
        super.onActivityResult(request,result,data);
        if(request==MapPanel.PICK && result==RESULT_OK && data!=null && data.getData()!=null)
            mapPanel.open(data.getData());
    }

    private void resetEstimate() {
        mapPanel.reset();
        vio.dropReference();
        engine.reset(); matcher=new EpochMatcher(); fusion=new FusionEngine();
        fusedJudge.clearWindow(); fusedJudge.getRapidSession().reset(); radarView.clearTrail();
        lastUiSample=lastCalib=lastConstrainedEpoch=0; latestSolution=null;
    }
    private void clearPeer() {
        resetEstimate();
        stopAudio(); audioStatus="";
        baseFrame=null; lastPeer=lastAux=baseSeq=baseId=previousSession=0;
        lastBaseSenderIp=""; baseMoving=false; radios.stop();
        radioStatus=useRadio?"等待基站开启无线辅助":"";
    }
    private void resetSession() {
        clearPeer();
        hardware=null; latestLocalEpoch=null;
        lastTx=motionUntil=pressureTime=lastNetworkCheck=0;
        pressure=Double.NaN; networkFix=gpsFix=null; linkError="";
    }
    private void startAllTracking() {
        if (collector.isRunning()) return;
        resetSession();
        started=now();
        if (base()) baseId=UUID.randomUUID().getLeastSignificantBits() | 1L;
        Intent svc=new Intent(this,DgpsForegroundService.class);
        svc.putExtra("mode",base()?"基准站 Base":rover()?"流动站 Rover":"硬件体检");
        try {
            LocationManager lm=getSystemService(LocationManager.class);
            foregroundOnly=!hasRequiredPermissions() || lm==null || !lm.isLocationEnabled();
            if (!foregroundOnly) startForegroundService(svc);
            collector.start(hasRequiredPermissions());
            if (currentMode!=MODE_DIAG) udpLink.start();
        } catch (RuntimeException e) {
            stopAllTracking(); toast("启动失败，请检查精确位置权限和定位开关"); return;
        }
        styleAction(btnStartStop,"停止采集",RED);
        if (hasRequiredPermissions() && currentMode!=MODE_DIAG && radios.permissions(base()).length==0 && radios.capabilities(base())!=0)
            enableRadio();
        ticker.run();
    }
    private void stopAllTracking() {
        handler.removeCallbacks(ticker);
        vio.stop();
        useCamera=useRadio=false;
        camera.stop(); cameraStatus="";
        collector.stop(); udpLink.stop();
        stopService(new Intent(this,DgpsForegroundService.class));
        closeLogWriter(); resetSession();
        styleAction(btnRecordLog,"录日志",GRAY);
        styleAction(rangeButton,"无线辅助",GRAY);
        styleAction(visualButton,base()?"显示基站圆靶":"视觉辅助",BLUE);
        styleAction(btnStartStop,"启动融合定位",GREEN);
        refresh();
    }

    private final Runnable ticker=new Runnable() {
        @Override public void run() {
            if (!collector.isRunning()) return;
            long t=now();
            if (!recent(t,lastNetworkCheck,6)) {
                lastNetworkCheck=t; localIp=UdpDiffLink.getLocalIpv4Summary();
            }
            if (acoustic!=null && t>audioUntil) {
                stopAudio(); if (base()) audioStatus="声学单次待命已结束";
            }
            if (base() && t-lastTx>=480000000L) {
                lastTx=t; udpLink.broadcastAux(heartbeat(t));
            }
            if (rover()) {
                vio.current(t);
                if (lastPeer!=0 && !recent(t,lastPeer,7)) clearPeer();
                if (baseFrame!=null && !recent(t,lastAux,2.5)) {
                    baseFrame=null; radios.stop(); stopAudio();
                    if (useRadio) radioStatus="基站心跳超时";
                }
                if (lastCalib>0 && !recent(t,lastCalib,12) && engine.getCalibrationEpochsRemaining()>0) {
                    engine.reset(); lastCalib=0; toast("标定超时，待载波稳定后请重新标定");
                }
                if (!baseMoving) {
                    trySystemFix(t);
                    RawGnssTypes.BaselineSolution sol=fusion.snapshot(t);
                    if (sol!=null) {
                        radarView.pushSolution(sol);
                        if (independentSample() && fusion.anchorTimestamp()!=lastUiSample) {
                            lastUiSample=fusion.anchorTimestamp();
                            fusedJudge.recordSolution(sol.eastM,sol.northM,sol.upM);
                        }
                    } else if (latestSolution!=null) {
                        radarView.clearTrail(); fusedJudge.clearWindow(); fusedJudge.getRapidSession().reset();
                    }
                    latestSolution=sol;
                    mapPanel.update(sol,fusion.anchorTimestamp(),independentSample()
                            && fusion.mapEligible(collector.hasTrueNorth()) && (fusion.vioAnchor() || recent(t,lastPeer,2.5)));
                }
                if (recordingJsonl) logSolution(t,baseMoving ? null : latestSolution);
            }
            refresh();
            handler.postDelayed(this,250);
        }
    };

    @Override public void onEpoch(RawGnssTypes.GnssEpoch epoch,RawGnssTypes.HardwareCapabilityReport cap) {
        if (!collector.isRunning() || epoch.elapsedRealtimeNanos<started-1500000000L) return;
        latestLocalEpoch=epoch; hardware=cap;
        appendLogLine(base()?"base":rover()?"rover":"diag",epoch);
        if (base()) udpLink.broadcastBaseEpoch(epoch);
        else if (rover() && !baseMoving) match(false,epoch);
    }

    private void match(boolean fromBase,RawGnssTypes.GnssEpoch epoch) {
        long t=now();
        EpochMatcher.Pair pair=matcher.offer(fromBase,epoch,t);
        if (pair==null || !recent(t,pair.rover.elapsedRealtimeNanos,1.45)) return;
        int pending=engine.getCalibrationEpochsRemaining();
        RawGnssTypes.BaselineSolution s=engine.processEpochPair(pair.base,pair.rover);
        if (pending>0) {
            lastConstrainedEpoch=pair.rover.elapsedRealtimeNanos;
            if (engine.getCalibrationEpochsRemaining()==0)
                toast(s!=null && s.ambiguityFixedOrCalibrated ? "载波标定已完成，请用独立点核验" : "共视或连续载波不足，载波标定已取消");
        }
        fusion.advance(t);
        if(fusion.differential(pair.rover.elapsedRealtimeNanos,s) && pending==0)
            vio.differential(pair.rover.elapsedRealtimeNanos,s);
    }

    @Override public void onImuLinearAccelEnu(double e,double n,double u,double dt) {
        onMotion(now(),e,n,u,dt,false,Double.NaN);
    }
    @Override public void onMotion(long ns,double e,double n,double u,double dt,boolean quiet,double turn) {
        if (base()) {
            if (Math.hypot(e,n)>.85 || Math.abs(u)>1.3 || Math.abs(turn)>.35)
                motionUntil=ns+2500000000L;
        } else if (rover() && !baseMoving) fusion.motion(ns,e,n,u,dt,quiet,turn);
    }
    @Override public void onPressure(long ns,double hPa) {
        pressure=hPa; pressureTime=ns;
        if (rover() && !baseMoving) fusion.barometer(ns,hPa);
    }
    @Override public void onFix(Location fix) {
        boolean gps=LocationManager.GPS_PROVIDER.equals(fix.getProvider());
        if (gps) gpsFix=new Location(fix); else networkFix=new Location(fix);
        if (rover() && !baseMoving && gps && fix.hasSpeed() && fix.hasSpeedAccuracy()) {
            double bearing=fix.hasBearing() && (!fix.hasBearingAccuracy() || fix.getBearingAccuracyDegrees()<30)
                    ? fix.getBearing():Double.NaN;
            fusion.speed(fix.getElapsedRealtimeNanos(),fix.getSpeed(),bearing,fix.getSpeedAccuracyMetersPerSecond());
        }
    }
    private Location bestFix(long t) {
        if (gpsFix!=null && recent(t,gpsFix.getElapsedRealtimeNanos(),2) && gpsFix.getAccuracy()<100) return gpsFix;
        if (networkFix!=null && recent(t,networkFix.getElapsedRealtimeNanos(),2)) return networkFix;
        return null;
    }
    private void trySystemFix(long t) {
        Location f=bestFix(t);
        if (f==null || baseFrame==null || !recent(t,lastAux,1.6) || baseFrame.age+(t-lastAux)*1e-9>4) return;
        fusion.advance(t);
        fusion.system(f.getElapsedRealtimeNanos(),baseFrame,f.getLatitude(),f.getLongitude(),
                f.hasAltitude()?f.getAltitude():Double.NaN,f.getAccuracy(),
                f.hasVerticalAccuracy()?f.getVerticalAccuracyMeters():Double.NaN,f==networkFix);
    }
    private AuxFrame heartbeat(long t) {
        Location f=bestFix(t);
        int flags=t<motionUntil?AuxFrame.MOVING:0;
        if (useRadio && visible) flags|=radios.capabilities(true);
        if (f!=null && f==networkFix) flags|=AuxFrame.NETWORK_FIX;
        return new AuxFrame(baseId,++baseSeq,flags,recent(t,pressureTime,1.4)?pressure:Double.NaN,
                f!=null?f.getLatitude():Double.NaN,f!=null?f.getLongitude():Double.NaN,
                f!=null && f.hasAltitude()?f.getAltitude():Double.NaN,f!=null?f.getAccuracy():Double.NaN,
                f!=null && f.hasVerticalAccuracy()?f.getVerticalAccuracyMeters():Double.NaN,
                f!=null?(t-f.getElapsedRealtimeNanos())*1e-9:Double.NaN);
    }

    private boolean accepts(String sender) {
        return rover() && collector.isRunning() && (targetIp.isEmpty() || targetIp.equals(sender))
                && (lastBaseSenderIp.isEmpty() || lastBaseSenderIp.equals(sender));
    }
    @Override public void onBaseEpochReceived(RawGnssTypes.GnssEpoch e,String sender,long count,int length) {
        if (!accepts(sender)) return;
        lastBaseSenderIp=sender; lastPeer=now();
        appendLogLine("base_rx",e);
        if (!baseMoving) match(true,e);
    }
    @Override public void onAuxReceived(AuxFrame aux,String sender,long receivedNs) {
        if (!accepts(sender) || !recent(now(),receivedNs,1) || aux.session==previousSession) return;
        if (aux.session!=baseId) {
            if (baseId!=0) { previousSession=baseId; resetEstimate(); radios.stop(); stopAudio(); }
            baseId=aux.session; baseSeq=0;
        }
        if (aux.seq<=baseSeq) return;
        lastBaseSenderIp=sender; lastPeer=lastAux=receivedNs; baseFrame=aux; baseSeq=aux.seq;
        boolean moving=(aux.flags & AuxFrame.MOVING)!=0;
        if (moving!=baseMoving) { resetEstimate(); baseMoving=moving; }
        if (!moving) fusion.baseBarometer(receivedNs,aux.pressure);
        if (useRadio && visible) configureRadio();
    }
    @Override public void onLinkError(String text) { linkError=text; }
    @Override public void status(String text) { radioStatus=text; }
    @Override public void sample(FusionEngine.Source src,long ns,double meters,double sigma) {
        if (rover() && !baseMoving && useRadio && visible && recent(now(),ns,.8))
            fusion.range(src,ns,meters,sigma);
    }
    @Override public void bearing(long ns,double meters,double sigma,double[] deviceRay) {
        if (!rover() || baseMoving || !visible || !useRadio || !recent(now(),ns,.8)) return;
        fusion.advance(now());
        double[] ray=collector.rayToEnu(ns,deviceRay);
        if (ray!=null && recent(now(),ns,.5))
            fusion.directional(FusionEngine.Source.UWB_VECTOR,ns,meters,sigma,ray);
        else fusion.range(FusionEngine.Source.UWB,ns,meters,sigma);
    }

    private void configureRadio() {
        if (!visible || !useRadio || !collector.isRunning()) return;
        if (base()) radios.configure(true,baseId,"",-1);
        else if (rover() && baseFrame!=null) radios.configure(false,baseId,lastBaseSenderIp,baseFrame.flags);
        else radioStatus="等待基站心跳";
    }

    private void toggleAudio() {
        if (acoustic!=null) { stopAudio(); audioStatus=""; return; }
        if (!collector.isRunning() || (rover() && !recent(now(),lastAux,1.6))) {
            toast("先启动基站与流动站，等待双机心跳"); return;
        }
        String hint=base() ? "基站将在 30 秒内接受一次同网测量请求。" : "先在基站开启声学待命，再由本机发起一次测量。";
        new AlertDialog.Builder(this).setTitle("双机静止声学测距 · 实验")
                .setMessage(hint+"仅在可信热点使用。两机会外放短提示音并短时使用麦克风，录音不保存、不上传。保持两机静止、无遮挡，断开耳机，远离耳朵。退出前台自动关闭。")
                .setNegativeButton("取消",null)
                .setPositiveButton(base()?"单次待命":"测量一次",(d,w)->{
                    if (checkSelfPermission(Manifest.permission.RECORD_AUDIO)!=PackageManager.PERMISSION_GRANTED)
                        requestPermissions(new String[]{Manifest.permission.RECORD_AUDIO},REQ_AUDIO);
                    else startAudio();
                }).show();
    }
    private void startAudio() {
        awaitingAudio=false;
        if (!visible || !collector.isRunning() || baseId==0 || (rover() && !recent(now(),lastAux,1.6))) {
            toast("请等待双机连接"); return;
        }
        audioUntil=now()+(base()?30000000000L:7000000000L);
        long round=audioUntil;
        acoustic=new AcousticRange(this,base(),baseId,lastBaseSenderIp,new RadioSink() {
            public void status(String text) {
                if (round!=audioUntil) return;
                audioStatus=text;
                if (base() && text.endsWith("基站本轮结束")) stopAudio();
            }
            public void sample(FusionEngine.Source src,long ns,double meters,double sigma) {
                if (round!=audioUntil || !rover() || !visible || baseMoving || !recent(now(),ns,1.5)) return;
                fusion.advance(now());
                boolean ok=fusion.range(src,ns,meters,sigma);
                audioStatus=String.format(Locale.US,"声学 %.2f m · %s",meters,ok?"已融合":"仅供参考");
                stopAudio();
            }
        });
        try {
            styleAction(audioButton,base()?"结束本轮声学待命":"结束本轮测量",RED);
            acoustic.start();
            if (rover()) acoustic.ping();
        } catch (RuntimeException e) { stopAudio(); audioStatus="声学硬件或权限不可用"; }
    }
    private void stopAudio() {
        awaitingAudio=false;
        audioUntil=0;
        if (acoustic!=null) {
            acoustic.stop(); acoustic=null;
            styleAction(audioButton,"实验 · 双机声学测距",GRAY);
        }
    }

    private void enableRadio() {
        useRadio=radios.capabilities(base())!=0;
        if (!useRadio) { toast("没有可用的无线测距硬件或权限"); return; }
        styleAction(rangeButton,"关闭无线辅助",GREEN);
        configureRadio();
    }
    private void toggleRadio() {
        if (!collector.isRunning()) { toast("请先启动采集"); return; }
        if (useRadio) {
            useRadio=false; radios.stop(); radioStatus="";
            styleAction(rangeButton,"无线辅助",GRAY); return;
        }
        if (!hasRequiredPermissions()) { toast("无线辅助需要精确位置权限"); return; }
        String[] perms=radios.permissions(base());
        if (perms.length>0) requestPermissions(perms,REQ_RADIO);
        else enableRadio();
    }

    private boolean prepareVio() {
        if(!rover() || !visible) return false;
        if(useCamera) {
            toast("请先关闭圆靶视觉，两种模式共用后摄"); return false;
        }
        if(!collector.isRunning()) startAllTracking();
        return collector.isRunning();
    }
    private void enableCamera() {
        if(vio.active()) { toast("请先停止视觉建图"); return; }
        useCamera=true;
        styleAction(visualButton,"关闭视觉",GREEN);
        if (visible) camera.start(cameraDiameter);
    }
    private void visualOptions() {
        if (base()) {
            Dialog popup=new Dialog(this,android.R.style.Theme_Material_Light_NoActionBar_Fullscreen);
            BeaconView beacon=new BeaconView(this);
            beacon.setOnClickListener(v -> popup.dismiss());
            popup.setContentView(beacon); popup.show();
            return;
        }
        if (!collector.isRunning()) { toast("请先启动采集"); return; }
        if(vio.active()) { toast("请先停止视觉建图，再使用圆靶视觉"); return; }
        if (useCamera) {
            useCamera=false; camera.stop(); cameraStatus="";
            styleAction(visualButton,"视觉辅助",BLUE); return;
        }
        EditText width=numberInput("0");
        new AlertDialog.Builder(this).setTitle("对准基站屏幕上的同心圆")
            .setMessage("输入最外黑圈直径（毫米），或填 0 读取已存定标。首次使用可填 0，识别圆靶后点“视觉定标”。相机仅在前台本机处理，不保存画面。")
            .setView(width).setNegativeButton("取消",null)
            .setPositiveButton("打开相机",(d,w)->{
                double mm=readNumber(width);
                if (mm!=0 && !(mm>=5 && mm<=500)) { toast("请填 0 或 5–500 毫米"); return; }
                cameraDiameter=mm/1000;
                if (checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED)
                    requestPermissions(new String[]{Manifest.permission.CAMERA},REQ_CAMERA);
                else enableCamera();
            }).show();
    }
    private EditText numberInput(String value) {
        EditText field=new EditText(this);
        field.setInputType(InputType.TYPE_CLASS_NUMBER|InputType.TYPE_NUMBER_FLAG_DECIMAL);
        field.setText(value); field.selectAll(); return field;
    }
    private double readNumber(EditText field) {
        try { return Double.parseDouble(field.getText().toString().trim()); }
        catch (NumberFormatException e) { return Double.NaN; }
    }
    private void calibrateCamera() {
        if (!useCamera) { toast("请先打开视觉辅助并对准基站圆靶"); return; }
        EditText distance=numberInput("0.500");
        new AlertDialog.Builder(this).setTitle("视觉定标 · 镜头至靶心距离（米）")
                .setMessage("两机静止，镜头正对靶心。更换基站或显示尺寸后需重做。")
                .setView(distance).setNegativeButton("取消",null)
                .setPositiveButton("保存",(d,w)->{
                    if (camera.calibrate(readNumber(distance))) { cameraDiameter=0; toast("视觉尺度已保存"); }
                    else toast("保持居中，等待至少 4 帧稳定识别，输入 0.10–10 米");
                }).show();
    }
    private void beaconObservation(long ns,double meters,double sigma,String status) {
        if (!useCamera || !rover() || !visible) return;
        cameraStatus=status;
        if (!Double.isFinite(meters) || baseMoving) return;
        double[] ray=collector.rayToEnu(ns,camera.deviceRay());
        fusion.advance(now());
        fusion.optical(ns,meters,sigma,ray);
        if (ray==null) cameraStatus+=" · 仅距离";
    }
    @Override protected void onPause() {
        visible=false;
        vio.pause();
        camera.stop(); radios.stop(); stopAudio(); audioStatus="";
        super.onPause();
    }
    @Override protected void onResume() {
        super.onResume();
        visible=true;
        vio.resume();
        if (collector!=null && collector.isRunning()) {
            if (awaitingAudio) startAudio();
            if (rover() && useCamera) camera.start(cameraDiameter);
            configureRadio();
        }
    }

    @Override protected void onStop() {
        if (foregroundOnly && collector.isRunning()) stopAllTracking();
        super.onStop();
    }

    private void refresh() {
        long t=now();
        boolean running=collector.isRunning();
        VioTracker.Fix local=vio.current(t);
        radarView.setVisibility(rover() && !(vio.active() && latestSolution==null)?View.VISIBLE:View.GONE);
        String info=radios.inventory();
        if (running) info=collector.hardwareSummary()+"\n"+info;
        hardwareText.setText(info);
        StringBuilder status=new StringBuilder();
        if (running && foregroundOnly) status.append("仅前台采集 · GPS 未授权或系统定位关闭\n");
        if (!audioStatus.isEmpty()) status.append(audioStatus).append('\n');
        if (useCamera) status.append(cameraStatus).append('\n');
        if (useRadio) status.append(radioStatus).append('\n');
        if (rover() && recent(t,fusion.lastRangeTime,2))
            status.append(String.format(Locale.US,"%s 原始斜距 %.2f m\n",fusion.rangeSource.text,fusion.lastRange));
        if (running && rover() && fusion.rejected>0) status.append("拒绝异常观测 ").append(fusion.rejected)
                .append(" 次 · 最近 ").append(fusion.lastReject).append('\n');
        if (running && rover() && fusion.downweighted>0) status.append("残差降权 ").append(fusion.downweighted).append(" 次\n");
        if (!linkError.isEmpty()) status.append(linkError);
        statusText.setText(status.toString().trim());
        statusText.setVisibility(statusText.length()==0?View.GONE:View.VISIBLE);
        String peer=recent(t,lastPeer,2.5)?"基站 "+lastBaseSenderIp:"等待基站";
        footerDiag.setText("本机 "+localIp+" · UDP 19990"+(rover()?" · "+peer:"")
                +(targetIp.isEmpty()?"":" · 指定 "+targetIp));
        if (!running) pill("未启动",GRAY);
        RawGnssTypes.HardwareCapabilityReport cap=latestLocalEpoch!=null &&
                recent(t,latestLocalEpoch.elapsedRealtimeNanos,3)?hardware:null;
        String obs=cap==null?"暂无原始卫星观测":String.format(Locale.US,
                "信号 %d  ·  L5/B2a %d  ·  连续 ADR %d\n周跳 %d  ·  Top4 %.1f dB-Hz",
                cap.trackedSatCount,cap.dualFreqSignalCount,cap.validCarrierCount,
                cap.cycleSlipCount,cap.meanTop4Cn0DbHz);
        if (currentMode==MODE_DIAG) {
            if (running) pill("体检采集中",BLUE);
            card1Title.setText(Build.MODEL+"  ·  Android API "+Build.VERSION.SDK_INT);
            card1Body.setText(running?obs:"启动后检查传感器回调与卫星载波");
            card2Title.setText("传感器与卫星质量");
            card2Body.setText((cap==null?"请到开阔处等待卫星。可在开发者选项检查全面 GNSS 测量。":cap.summaryZh)
                +"\n✓ 有数据或硬件支持，待 表示尚无新数据，缺 表示不可用。仅硬件通过不能确定定位精度。");
        } else if (base()) {
            boolean moving=t<motionUntil;
            if (running) pill(moving?"基站被扰动":"基站采集中",moving?RED:GREEN);
            card1Title.setText("固定基站  ·  "+localIp);
            card1Body.setText(running?obs+"\n已发 "+udpLink.getTxPacketCount()+" 帧"+
                    (recent(t,pressureTime,1.5)?String.format(Locale.US,"  ·  %.2f hPa",pressure):""):"固定放置于已知原点，启动广播");
            card2Title.setText("局域网与近场辅助");
            card2Body.setText("两机接入可信热点或同一路由器。可指定流动站 IP 限制发送。需要测距时在两端开启无线辅助，近距离也可显示基站圆靶。基站移动后请重新标定。");
        } else {
            card1Title.setText("流动站相对基站  ·  东北天 ENU");
            RawGnssTypes.BaselineSolution s=latestSolution;
            int left=engine.getCalibrationEpochsRemaining();
            String calibration=left>0?"\n保持静止 · 载波标定还需 "+left+" 个有效历元":"";
            if (vio.orbActive() && s==null) {
                boolean tracked=local!=null && local.measured();
                card1Title.setText("ORB-SLAM3 · 相机三维位置");
                pill(tracked?"三维跟踪":"等待跟踪",tracked?GREEN:BLUE);
                card1Body.setText(vio.orbSummary());
                card2Title.setText("局部参考系");
                card2Body.setText(vio.orbReference());
            } else if (vio.active() && s==null) {
                card1Title.setText("地面视觉地图 · 局部米制坐标");
                if(local!=null && local.usable()) {
                    pill(local.measured()?"地面 VIO":"短时惯推",local.measured()?GREEN:RED);
                    card1Body.setText(String.format(Locale.US,"X %+.3f m   Y %+.3f m\n偏航 %+.1f°   帧龄 %.2f s",
                            local.x,local.y,Math.toDegrees(local.yaw),(t-local.ns)*1e-9));
                } else {
                    pill("等待跟踪",BLUE);
                    card1Body.setText(local==null?"请将后摄对准地面并静止":local.message);
                }
                card2Title.setText("视觉里程计 · 独立于卫星和基站");
                card2Body.setText("坐标以建图起点为原点，X 向右、Y 向前。对齐场地后可叠加到已标定底图。");
            } else if (s==null) {
                if (running) pill(baseMoving?"基站移动":"等待定位",baseMoving?RED:BLUE);
                card1Body.setText(!running?"启动后自动选择可用定位源":baseMoving?"基站受扰，已清空坐标，请重新固定":obs+calibration);
                card2Title.setText("获取相对坐标");
                card2Body.setText("室外等待两机共视卫星或系统位置。室内可对准基站圆靶，或输入已知起点。仅有斜距时无法确定方向，超过 6 秒无位置更新将停止推算。");
            } else {
                boolean dgps=s.commonSignalCount>0;
                pill(fusion.mode(),dgps && s.grade.level>=3?GREEN:fusion.measured()?BLUE:RED);
                card1Body.setText(String.format(Locale.US,
                        "东 %+8.3f m   北 %+8.3f m\n天 %8s m   平距 %6.3f m\n水平速度 %.2f m/s · 观测龄 %.2f s",
                        s.eastM,s.northM,fusion.hasHeight()?String.format(Locale.US,"%+.3f",s.upM):"--",s.horizontalDistanceM(),Math.hypot(s.velEastMps,s.velNorthMps),fusion.age())+calibration);
                card2Title.setText(dgps?"模型估计 · "+s.grade.titleZh:"模型估计 · "+fusion.mode()+"（无差分等级）");
                card2Body.setText(String.format(Locale.US,
                        "水平 2DRMS %.2f m · 估计 V95 %s m\n%s",
                        s.r95HorizontalM,fusion.hasHeight()?String.format(Locale.US,"%.2f",s.v95VerticalM):"--",fusion.features())+(dgps?String.format(Locale.US,
                        "\n共视 %d · 载波 %d · 双频 %d · TDCP %d\nHDOP %.2f · σ₀ %.2f · 同步差 %.0f ms",
                        s.commonSignalCount,s.carrierLockedCount,s.dualFreqUsedCount,s.tdcpUsedCount,
                        s.hdop,s.unitWeightSigma0,1000*s.ageOfDiffSec):"\n仅用于辅助，实测误差请用卷尺核验"));
            }
        }
    }

    private void promptKnownOriginCalibration() {
        if (currentMode==MODE_DIAG) {
            try { startActivity(new Intent(Settings.ACTION_APPLICATION_DEVELOPMENT_SETTINGS)); }
            catch (RuntimeException e) { toast("请手动打开开发者选项"); }
            return;
        }
        if (!collector.isRunning() || !rover() || baseMoving) { toast("请在基站固定后启动流动站"); return; }
        EditText field=new EditText(this);
        field.setText("0.00,0.50,0.00");
        new AlertDialog.Builder(this).setTitle("已知起点 · 东、北、天（米）")
                .setMessage("输入实测偏移，保持两机静止。立即建立本地起点，气压可用时记录零点。载波另需连续 3 个有效历元。BLE 标定建议相距 1 米静置 4 秒。")
                .setView(field).setPositiveButton("标定",(d,w)->{
                    try {
                        String[] v=field.getText().toString().replace('，',',').split(",",-1);
                        if (v.length!=3 || baseMoving || !collector.isRunning()) throw new IllegalArgumentException();
                        double e=Double.parseDouble(v[0]), n=Double.parseDouble(v[1]), u=Double.parseDouble(v[2]);
                        long t=now(); fusion.origin(t,e,n,u); lastCalib=t; mapPanel.reset();
                        engine.triggerKnownOriginCalibration(e,n,u);
                        matcher=new EpochMatcher();
                        fusedJudge.clearWindow(); fusedJudge.getRapidSession().reset();
                        radarView.clearTrail(); latestSolution=null;
                        boolean ble=radios.calibrate(Math.hypot(Math.hypot(e,n),u));
                        toast("已记录起点"+(ble?"和 BLE 标定":"")+"，等待独立位置观测");
                    } catch (IllegalArgumentException ex) { toast("请检查坐标与基站状态，例如 0,0.50,0"); }
                }).setNegativeButton("取消",null).show();
    }

    private boolean independentSample() {
        return fusion.measured() && fusion.anchorTimestamp()!=lastConstrainedEpoch;
    }

    private void promptRapidAccuracyWizard() {
        if (!collector.isRunning() || !independentSample()) { toast("请先获取实时位置，推算样本不计入快测"); return; }
        PrecisionJudge judge = fusedJudge;
        PrecisionJudge.RapidAccuracySession rs = judge.getRapidSession();
        String status = "进度: "
                + (rs.hasOrigin() ? "[✓起点O] " : "[待锁O] ")
                + (rs.hasPointA() ? "[✓标尺A]" : "[待锁A]");
        String[] items = new String[]{
                "Step 1 · 锁定起点 O (静置10~30s测静态噪底)",
                "Step 2 · 锁定卷尺点 A (默认2.000m免罗盘弦长检验)",
                "Step 3 · 跑圈回起点 O (输出闭环归零与总评报告)",
                "单点卷尺距离核验 (自定义距离)...",
                "重置快速测精会话"
        };
        new AlertDialog.Builder(this)
                .setTitle("3分钟快速测精 · " + status)
                .setItems(items, (d, which) -> {
                    if (which == 0) {
                        String msg = rs.captureStep1Origin(judge.getRecentWindowSnapshot());
                        if (rs.hasOrigin()) judge.clearWindow();
                        Toast.makeText(this, msg, Toast.LENGTH_LONG).show();
                    } else if (which == 1) {
                        EditText inp = new EditText(this);
                        inp.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
                        inp.setText("2.000");
                        new AlertDialog.Builder(this)
                                .setTitle("Step 2 · 输入 O->A 卷尺真实距离 (米)")
                                .setView(inp)
                                .setPositiveButton("锁定点A并算误差", (d2, w2) -> {
                                    try {
                                        double dist = Double.parseDouble(inp.getText().toString().trim());
                                        if (!(dist>0 && dist<5000)) throw new IllegalArgumentException();
                                        String msg = rs.captureStep2TapePointA(judge.getRecentWindowSnapshot(), dist);
                                        if (rs.hasPointA()) judge.clearWindow();
                                        new AlertDialog.Builder(this).setTitle("Step 2 定距结果").setMessage(msg).setPositiveButton("继续Step 3跑圈", null).show();
                                    } catch (Throwable e) {
                                        Toast.makeText(this, "请输入有效米数", Toast.LENGTH_SHORT).show();
                                    }
                                }).show();
                    } else if (which == 2) {
                        if (!rs.hasPointA()) { toast("请先测量标尺点 A"); return; }
                        PrecisionJudge.RapidTestReport rep = rs.captureStep3LoopClosureAtOrigin(judge.getRecentWindowSnapshot());
                        new AlertDialog.Builder(this)
                                .setTitle("融合轨迹快测报告")
                                .setMessage(rep.summaryZh)
                                .setPositiveButton("完成", null)
                                .show();
                    } else if (which == 3) {
                        promptTapeMeasureVerification();
                    } else if (which == 4) {
                        rs.reset();
                        judge.clearWindow();
                        radarView.clearTrail();
                        Toast.makeText(this, "已重置快速测精会话与轨迹", Toast.LENGTH_SHORT).show();
                    }
                })
                .show();
    }

    private void promptTapeMeasureVerification() {
        EditText input = new EditText(this);
        input.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
        input.setText("2.000");
        new AlertDialog.Builder(this)
                .setTitle("卷尺真值 / 闭环归零精度核验")
                .setMessage("输入两部手机当前真实的水平卷尺距离（米；若走一圈回到原点填 0.000），基于最近滚动窗口实测计算绝对偏差、RMSE、P50 与 P95 精度：")
                .setView(input)
                .setPositiveButton("评判实测精度", (d, w) -> {
                    try {
                        double trueDist = Double.parseDouble(input.getText().toString().trim());
                        if (!(trueDist>=0 && trueDist<5000)) throw new IllegalArgumentException();
                        PrecisionJudge.GroundTruthEvaluation ev = fusedJudge.evaluateTapeMeasureDistance(trueDist);
                        new AlertDialog.Builder(this)
                                .setTitle("实测精度评判报告 · " + ev.empiricalGrade.titleZh)
                                .setMessage(ev.reportZh.replace(" | ", "\n"))
                                .setPositiveButton("确定", null)
                                .show();
                    } catch (Throwable e) {
                        Toast.makeText(this, "请输入有效数字（米）", Toast.LENGTH_SHORT).show();
                    }
                })
                .setNeutralButton("清空统计窗口", (d, w) -> {
                    fusedJudge.clearWindow();
                    radarView.clearTrail();
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void promptUnicastIp() {
        EditText input = new EditText(this);
        input.setHint("留空默认局域网广播，或填对端手机IP");
        input.setText(targetIp);
        new AlertDialog.Builder(this)
                .setTitle("指定对端手机单播 IP（可选）")
                .setMessage("基站填写流动站 IPv4 后只单播给它。流动站填写基站 IPv4 后只接收该来源。留空恢复自动发现。")
                .setView(input)
                .setPositiveButton("保存", (d, w) -> {
                    String ip = input.getText().toString().trim();
                    if (!ip.isEmpty() && (!android.util.Patterns.IP_ADDRESS.matcher(ip).matches() || ip.contains(":"))) {
                        toast("请输入有效 IPv4 地址"); return;
                    }
                    targetIp=ip; linkError="";
                    udpLink.setUnicastTargetIp(ip);
                    if (rover()) clearPeer();
                    Toast.makeText(this, ip.isEmpty() ? "已恢复自动广播模式" : ("已设置对端 IP: " + ip), Toast.LENGTH_SHORT).show();
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void toggleJsonlLogging() {
        if (!collector.isRunning()) { toast("请先启动采集，再录制日志"); return; }
        if (recordingJsonl) {
            closeLogWriter();
            styleAction(btnRecordLog, "录日志", GRAY);
            if (currentLogFile != null) {
                Toast.makeText(this, "日志已保存: " + currentLogFile.getAbsolutePath(), Toast.LENGTH_LONG).show();
            }
        } else {
            try {
                File dir = getExternalFilesDir("gnss_logs");
                if (dir==null || (!dir.isDirectory() && !dir.mkdirs())) throw new IOException("日志目录不可用");
                currentLogFile = new File(dir, "dgps_" + System.currentTimeMillis() + ".jsonl");
                logWriter = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(currentLogFile), StandardCharsets.UTF_8));
                recordingJsonl = true;
                styleAction(btnRecordLog, "停止录", RED);
                Toast.makeText(this, "开始录制观测与融合结果 " + currentLogFile.getName(), Toast.LENGTH_SHORT).show();
            } catch (Throwable e) {
                Toast.makeText(this, "创建日志失败: " + e.getMessage(), Toast.LENGTH_SHORT).show();
            }
        }
    }

    private void appendLogLine(String role, RawGnssTypes.GnssEpoch epoch) {
        if (!recordingJsonl || logWriter == null || epoch == null) return;
        try {
            logWriter.write(DgpsFrameCodec.toJsonLine(role, epoch));
            logWriter.newLine();
            logWriter.flush();
        } catch (IOException ex) {
            closeLogWriter(); styleAction(btnRecordLog,"录日志",GRAY); toast("日志写入失败");
        }
    }

    private void logSolution(long t,RawGnssTypes.BaselineSolution sol) {
        if (logWriter==null) return;
        try {
            String track=vio.json(t);
            if(track!=null) { logWriter.write(track); logWriter.newLine(); }
            String fields=sol==null?"":String.format(Locale.US,
                    ",\"east\":%.5f,\"north\":%.5f,\"up\":%s,\"r95\":%.5f,\"age\":%.4f,\"grade\":%d",
                    sol.eastM,sol.northM,fusion.hasHeight()?String.format(Locale.US,"%.5f",sol.upM):"null",sol.r95HorizontalM,fusion.age(),sol.grade.level);
            logWriter.write("{\"role\":\"fusion\",\"elapsed_ns\":"+t+",\"anchor_ns\":"+fusion.anchorTimestamp()
                    +",\"measured\":"+independentSample()+",\"mode\":\""+fusion.mode()+"\",\"sources\":\""
                    +fusion.features()+"\",\"rejected\":"+fusion.rejected+",\"downweighted\":"+fusion.downweighted
                    +fields+(sol==null?"":mapPanel.json())+"}");
            logWriter.newLine(); logWriter.flush();
        } catch (IOException ex) {
            closeLogWriter(); styleAction(btnRecordLog,"录日志",GRAY); toast("日志写入失败");
        }
    }

    private void closeLogWriter() {
        recordingJsonl = false;
        if (logWriter != null) {
            try { logWriter.close(); } catch (Throwable ignored) {}
            logWriter = null;
        }
    }

    @Override
    protected void onDestroy() {
        if (collector!=null) stopAllTracking();
        if(mapPanel!=null) mapPanel.release();
        if(vio!=null) vio.release();
        super.onDestroy();
    }

    // --- UI Helpers ---
    private int dp(float v) { return Math.round(getResources().getDisplayMetrics().density * v); }

    private GradientDrawable fill(int color, int radiusDp) {
        GradientDrawable d = new GradientDrawable();
        d.setColor(color);
        d.setCornerRadius(dp(radiusDp));
        return d;
    }

    private TextView text(String s, int sp, int color, boolean bold) {
        TextView v = new TextView(this);
        v.setText(s);
        v.setTextSize(sp);
        v.setTextColor(color);
        v.setIncludeFontPadding(false);
        if (bold) v.setTypeface(Typeface.create("sans-serif-medium", Typeface.BOLD));
        return v;
    }

    private TextView tabButton(String label, Runnable onClick) {
        TextView t = text(label, 13, GRAY, true);
        t.setGravity(Gravity.CENTER);
        t.setClickable(true);
        t.setOnClickListener(v -> onClick.run());
        return t;
    }

    private void styleTab(TextView t, boolean selected) {
        t.setTextColor(selected ? WHITE : GRAY);
        t.setBackground(fill(selected ? INK : Color.TRANSPARENT, 12));
    }

    private TextView smallAction(String label, int bgColor, Runnable onClick) {
        TextView t = text(label, 13, WHITE, true);
        t.setGravity(Gravity.CENTER);
        t.setClickable(true);
        styleAction(t, label, bgColor);
        t.setOnClickListener(v -> onClick.run());
        return t;
    }

    private void styleAction(TextView t, String label, int bgColor) {
        t.setText(label);
        t.setBackground(new RippleDrawable(ColorStateList.valueOf(0x30000000), fill(bgColor, 13), null));
    }

    private LinearLayout row() {
        LinearLayout r = new LinearLayout(this);
        r.setGravity(Gravity.CENTER_VERTICAL);
        return r;
    }

    private LinearLayout column() {
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        return c;
    }

    private LinearLayout.LayoutParams lp(int wDp, int hDp, float weight) {
        return new LinearLayout.LayoutParams(wDp > 0 ? dp(wDp) : wDp, hDp > 0 ? dp(hDp) : hDp, weight);
    }

    private void gap(LinearLayout parent, int hDp) {
        parent.addView(new Space(this), lp(1, hDp, 0));
    }

    private void spaceH(LinearLayout parent, int wDp) {
        parent.addView(new Space(this), lp(wDp, 1, 0));
    }
}
