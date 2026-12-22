package com.robot999.dgps;

import android.Manifest;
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

/**
 * Single-APK Three-in-One Android 10+ Dual-Phone High-Precision DGPS Studio:
 *   Mode 0: [硬件体检] — Dual-frequency L1/L5 + Continuous Carrier-Phase (ADR) hardware audit
 *   Mode 1: [基准站 Base] — Stationary origin Raw GNSS capture + 1 Hz Wi-Fi UDP differential broadcaster
 *   Mode 2: [流动站 Rover] — Real-time Double-Difference Carrier-Phase + TDCP + ESKF positioning,
 *           3s Known-Origin Fast Calibration, 95% Error Ellipse Radar, and Tape-Measure Accuracy Verifier!
 */
@SuppressWarnings("deprecation")
@SuppressLint({"SetTextI18n", "MissingPermission"})
public final class MainActivity extends Activity implements AndroidGnssCollector.Listener, UdpDiffLink.RoverPacketListener {
    private static final int BG = 0xFFF1F5F8, INK = 0xFF112A40, GRAY = 0xFF587086,
            GREEN = 0xFF00776C, BLUE = 0xFF2563EB, AQUA = 0xFFD8F5EE, RED = 0xFFCF3846, WHITE = Color.WHITE;

    private static final int MODE_DIAG = 0, MODE_BASE = 1, MODE_ROVER = 2;
    private int currentMode = MODE_ROVER;

    private AndroidGnssCollector collector;
    private UdpDiffLink udpLink;
    private final DgpsEngine engine = new DgpsEngine();

    private RawGnssTypes.GnssEpoch latestLocalEpoch;
    private RawGnssTypes.GnssEpoch latestBaseEpoch;
    private RawGnssTypes.BaselineSolution latestSolution;
    private String lastBaseSenderIp = "";

    private boolean recordingJsonl = false;
    private BufferedWriter logWriter;
    private File currentLogFile;

    // UI elements
    private TextView gradePill, btnStartStop, tabDiag, tabBase, tabRover;
    private TextView card1Title, card1Body, card2Title, card2Body, footerDiag;
    private RadarPlotView radarView;
    private LinearLayout roverActionRow;
    private TextView btnOriginCalib, btnTapeVerify, btnTargetIp, btnRecordLog;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        collector = new AndroidGnssCollector(this, this);
        udpLink = new UdpDiffLink(this, this);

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
        TextView title = text("999ROBOT 差分定位", 20, INK, true);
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
        radarView = new RadarPlotView(this);
        page.addView(radarView, lp(-1, 235, 0));
        gap(page, 8);

        // 6. Rover Precision Calibration & Ground-Truth Verification Action Row
        roverActionRow = row();
        btnOriginCalib = smallAction("原点3s标定", BLUE, this::promptKnownOriginCalibration);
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

        // 7. Diagnostic footer & Main Start/Stop Button
        footerDiag = text("本机 IP: " + UdpDiffLink.getLocalIpv4Summary() + " · UDP 端口 19990", 12, GRAY, false);
        page.addView(footerDiag, lp(-1, -2, 0));
        gap(page, 8);

        btnStartStop = smallAction("启动双频连续载波定位", GREEN, this::toggleTracking);
        btnStartStop.setTextSize(16);
        page.addView(btnStartStop, lp(-1, 48, 0));

        scroll.addView(page);
        setContentView(scroll);
        switchMode(MODE_ROVER);
    }

    private void switchMode(int mode) {
        this.currentMode = mode;
        styleTab(tabDiag, mode == MODE_DIAG);
        styleTab(tabBase, mode == MODE_BASE);
        styleTab(tabRover, mode == MODE_ROVER);
        radarView.setVisibility(mode == MODE_DIAG ? View.GONE : View.VISIBLE);
        refreshUiCards(null);
    }

    private void toggleTracking() {
        if (collector.isRunning()) {
            stopAllTracking();
        } else {
            if (!hasRequiredPermissions()) {
                requestPermissions(requiredPermissions(), 101);
                return;
            }
            startAllTracking();
        }
    }

    private String[] requiredPermissions() {
        if (Build.VERSION.SDK_INT >= 33) {
            return new String[]{
                    Manifest.permission.ACCESS_FINE_LOCATION,
                    Manifest.permission.ACCESS_COARSE_LOCATION,
                    Manifest.permission.POST_NOTIFICATIONS
            };
        }
        return new String[]{
                Manifest.permission.ACCESS_FINE_LOCATION,
                Manifest.permission.ACCESS_COARSE_LOCATION
        };
    }

    private boolean hasRequiredPermissions() {
        return checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED;
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        if (requestCode == 101 && hasRequiredPermissions()) {
            startAllTracking();
        } else {
            Toast.makeText(this, "需要精确位置权限才能读取 Android 10+ 原始卫星载波相位", Toast.LENGTH_LONG).show();
        }
    }

    private void startAllTracking() {
        engine.reset();
        radarView.clearTrail();
        Intent svc = new Intent(this, DgpsForegroundService.class);
        svc.putExtra("mode", currentMode == MODE_BASE ? "基准站 Base 广播中" : "流动站 Rover 高精解算中");
        startForegroundService(svc);

        udpLink.start();
        collector.start();
        styleAction(btnStartStop, "停止定位采集", RED);
        gradePill.setText("搜星锁定中...");
        gradePill.setBackground(fill(BLUE, 14));
    }

    private void stopAllTracking() {
        collector.stop();
        udpLink.stop();
        stopService(new Intent(this, DgpsForegroundService.class));
        closeLogWriter();
        styleAction(btnStartStop, "启动双频连续载波定位", GREEN);
        gradePill.setText("已停止");
        gradePill.setBackground(fill(GRAY, 14));
    }

    @Override
    public void onEpoch(RawGnssTypes.GnssEpoch epoch, RawGnssTypes.HardwareCapabilityReport cap) {
        this.latestLocalEpoch = epoch;
        appendLogLine(currentMode == MODE_BASE ? "base" : "rover", epoch);

        if (currentMode == MODE_BASE) {
            udpLink.broadcastBaseEpoch(epoch);
            gradePill.setText("基准站广播 (" + epoch.observations.size() + "信号)");
            gradePill.setBackground(fill(GREEN, 14));
        } else if (currentMode == MODE_ROVER && latestBaseEpoch != null) {
            latestSolution = engine.processEpochPair(latestBaseEpoch, epoch);
            if (latestSolution != null) {
                radarView.pushSolution(latestSolution);
                gradePill.setText(latestSolution.grade.titleZh);
                gradePill.setBackground(fill(latestSolution.grade.badgeColor, 14));
            }
        } else if (currentMode == MODE_DIAG) {
            gradePill.setText(cap.hasDualFrequencyL5OrB2a && cap.hasContinuousCarrierPhase ? "双频载波通过" : "体检采集中");
            gradePill.setBackground(fill(cap.hasContinuousCarrierPhase ? GREEN : BLUE, 14));
        }
        refreshUiCards(cap);
    }

    @Override
    public void onImuLinearAccelEnu(double axEast, double ayNorth, double azUp, double dtSec) {
        if (currentMode == MODE_ROVER) {
            engine.predictImuLinearAccelEnu(axEast, ayNorth, azUp, dtSec);
        }
    }

    @Override
    public void onBaseEpochReceived(RawGnssTypes.GnssEpoch baseEpoch, String senderIp, long rxCount, int bytesLen) {
        this.latestBaseEpoch = baseEpoch;
        this.lastBaseSenderIp = senderIp;
        appendLogLine("base_rx", baseEpoch);
        footerDiag.setText(String.format(Locale.US,
                "已连 Base(%s) · 收包 #%d (%dB) · 本机 %s",
                senderIp, rxCount, bytesLen, UdpDiffLink.getLocalIpv4Summary()));
    }

    private void refreshUiCards(RawGnssTypes.HardwareCapabilityReport cap) {
        if (currentMode == MODE_DIAG) {
            card1Title.setText("Android 10+ 手机双频原始 GNSS 硬件体检");
            if (cap == null) {
                card1Body.setText("安卓 API " + Build.VERSION.SDK_INT + " (" + Build.MODEL + ")\n点击底部启动按钮实测双频 L1/L5 与连续载波相位 (ADR)");
                card2Title.setText("防休眠占空比设置建议");
                card2Body.setText("建议在系统 [开发者选项] 打开 [强制进行全面 GNSS 测量] 以彻底关闭省电断续跟踪。点击下方 [原点3s标定] 可跳转开发者选项。");
            } else {
                card1Body.setText(String.format(Locale.US,
                        "机型: %s (API %d) | FullTracking=%s\n跟踪通道: %d | L5/B2a双频: %d | 连续载波ADR: %d\n周跳计数: %d | Top4信噪比: %.1f dB-Hz",
                        Build.MODEL, cap.sdkInt, cap.supportsFullTrackingApi ? "已启用" : "需开发者开关",
                        cap.trackedSatCount, cap.dualFreqSignalCount, cap.validCarrierCount,
                        cap.cycleSlipCount, cap.meanTop4Cn0DbHz));
                card2Title.setText("硬件分级判定结论");
                card2Body.setText(cap.summaryZh);
            }
        } else if (currentMode == MODE_BASE) {
            card1Title.setText("基准站 (Base Station) · 请固定放置于导航原点开阔处");
            int nObs = latestLocalEpoch != null ? latestLocalEpoch.observations.size() : 0;
            int nAdr = cap != null ? cap.validCarrierCount : 0;
            int nL5 = cap != null ? cap.dualFreqSignalCount : 0;
            card1Body.setText(String.format(Locale.US,
                    "本机 IP: %s (UDP:%d)\n当前观测: %d 通道 (连续载波 %d / 双频L5+B2a %d)\n已广播差分帧: %d 帧",
                    UdpDiffLink.getLocalIpv4Summary(), UdpDiffLink.DEFAULT_PORT,
                    nObs, nAdr, nL5, udpLink.getTxPacketCount()));
            card2Title.setText("组网说明");
            card2Body.setText("让流动站手机连接本机热点（或接入同一路由器），无需服务器即可自动发现并以 1Hz 广播原始伪距、载波与多普勒差分帧。");
        } else {
            card1Title.setText("流动站相对基准站实时高精度坐标 (东北天 ENU)");
            if (latestSolution == null) {
                int localCnt = latestLocalEpoch != null ? latestLocalEpoch.observations.size() : 0;
                String baseStr = latestBaseEpoch != null
                        ? ("已收 Base(" + lastBaseSenderIp + ") " + latestBaseEpoch.observations.size() + "星")
                        : "等待接收 Base 基准站 UDP:19990 差分帧...";
                card1Body.setText(String.format(Locale.US, "本机卫星: %d 通道\n%s", localCnt, baseStr));
                card2Title.setText("实时精度判定与置信度指标");
                card2Body.setText("两部手机同连一个手机热点并分别开启 Base 与 Rover 后，即可实时输出 R95 / CEP50 精度半径与 95% 置信误差椭圆。");
            } else {
                RawGnssTypes.BaselineSolution s = latestSolution;
                card1Body.setText(String.format(Locale.US,
                        "ΔE(东): %+8.3f m   ΔN(北): %+8.3f m\nΔU(天): %+8.3f m   平距L : %8.3f m\n速度vE: %+7.3f m/s  速度vN: %+7.3f m/s",
                        s.eastM, s.northM, s.upM, s.horizontalDistanceM(), s.velEastMps, s.velNorthMps));
                card2Title.setText("实时精度判定 · " + s.grade.titleZh);
                card2Body.setText(String.format(Locale.US,
                        "水平R95(95%%置信): %5.1f cm | CEP50(中位): %5.1f cm\n高程V95(95%%置信): %5.1f cm | 椭圆长短轴: %.1f×%.1fcm\n共视:%d 载波:%d 双频:%d TDCP:%d | HDOP:%.2f σ0:%.2f 龄期:%.2fs",
                        s.r95HorizontalM * 100.0, s.cep50M * 100.0,
                        s.v95VerticalM * 100.0, s.semiMajor95M * 100.0, s.semiMinor95M * 100.0,
                        s.commonSignalCount, s.carrierLockedCount, s.dualFreqUsedCount, s.tdcpUsedCount,
                        s.hdop, s.unitWeightSigma0, s.ageOfDiffSec));
            }
        }
    }

    private void promptKnownOriginCalibration() {
        if (currentMode == MODE_DIAG) {
            try { startActivity(new Intent(Settings.ACTION_APPLICATION_DEVELOPMENT_SETTINGS)); } catch (Throwable ignored) {}
            return;
        }
        EditText input = new EditText(this);
        input.setHint("东dE,北dN,天dU (米)，例如: 0,0.50,0");
        input.setText("0.00,0.50,0.00");
        new AlertDialog.Builder(this)
                .setTitle("999ROBOT 导航原点 3 秒快速标定")
                .setMessage("将流动站置于已知初始坐标（相对基准站 dE,dN,dU 米），3 秒内直接锁定全部载波相位模糊度，免除 15 分钟静态收敛：")
                .setView(input)
                .setPositiveButton("立即3秒锁定", (d, w) -> {
                    try {
                        String[] parts = input.getText().toString().split(",");
                        double de = Double.parseDouble(parts[0].trim());
                        double dn = parts.length > 1 ? Double.parseDouble(parts[1].trim()) : 0.0;
                        double du = parts.length > 2 ? Double.parseDouble(parts[2].trim()) : 0.0;
                        engine.triggerKnownOriginCalibration(de, dn, du);
                        Toast.makeText(this, "已触发已知基线 3 历元载波模糊度快速锁定！", Toast.LENGTH_SHORT).show();
                    } catch (Throwable e) {
                        Toast.makeText(this, "格式错误，请输入如 0,0.50,0", Toast.LENGTH_SHORT).show();
                    }
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void promptRapidAccuracyWizard() {
        PrecisionJudge judge = engine.getJudge();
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
                                        String msg = rs.captureStep2TapePointA(judge.getRecentWindowSnapshot(), dist);
                                        new AlertDialog.Builder(this).setTitle("Step 2 定距结果").setMessage(msg).setPositiveButton("继续Step 3跑圈", null).show();
                                    } catch (Throwable e) {
                                        Toast.makeText(this, "请输入有效米数", Toast.LENGTH_SHORT).show();
                                    }
                                }).show();
                    } else if (which == 2) {
                        PrecisionJudge.RapidTestReport rep = rs.captureStep3LoopClosureAtOrigin(judge.getRecentWindowSnapshot());
                        new AlertDialog.Builder(this)
                                .setTitle("快速测精总评证书")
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
                        PrecisionJudge.GroundTruthEvaluation ev = engine.getJudge().evaluateTapeMeasureDistance(trueDist);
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
                    engine.getJudge().clearWindow();
                    radarView.clearTrail();
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void promptUnicastIp() {
        EditText input = new EditText(this);
        input.setHint("留空默认局域网广播，或填对端手机IP");
        input.setText("");
        new AlertDialog.Builder(this)
                .setTitle("指定对端手机单播 IP（可选）")
                .setMessage("部分校园网隔离广播包时，可填入流动站手机 IP（如 192.168.43.105）启用点对点直发：")
                .setView(input)
                .setPositiveButton("保存", (d, w) -> {
                    String ip = input.getText().toString().trim();
                    udpLink.setUnicastTargetIp(ip);
                    Toast.makeText(this, ip.isEmpty() ? "已恢复自动广播模式" : ("已设置对端 IP: " + ip), Toast.LENGTH_SHORT).show();
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void toggleJsonlLogging() {
        if (recordingJsonl) {
            closeLogWriter();
            styleAction(btnRecordLog, "录日志", GRAY);
            if (currentLogFile != null) {
                Toast.makeText(this, "日志已保存: " + currentLogFile.getAbsolutePath(), Toast.LENGTH_LONG).show();
            }
        } else {
            try {
                File dir = getExternalFilesDir("gnss_logs");
                if (dir != null && !dir.exists()) dir.mkdirs();
                currentLogFile = new File(dir, "dgps_" + System.currentTimeMillis() + ".jsonl");
                logWriter = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(currentLogFile), StandardCharsets.UTF_8));
                recordingJsonl = true;
                styleAction(btnRecordLog, "停止录", RED);
                Toast.makeText(this, "开始录制原始观测: " + currentLogFile.getName(), Toast.LENGTH_SHORT).show();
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
        } catch (Throwable ignored) {}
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
        stopAllTracking();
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
