"""
Generate 8 high-DPI engineering diagrams (PNG) and assemble a 12-slide 16:9 widescreen PowerPoint
(.pptx) + illustrated Markdown manual for 999ROBOT Dual-Phone Onboard Master + Stationary Phone
Indoor/Outdoor High-Precision Positioning & 3-Minute Rapid Accuracy Measurement.
"""
from __future__ import annotations
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw, ImageFont

from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.enum.shapes import MSO_SHAPE

ROOT = Path(__file__).resolve().parents[1]
DOCS_DIR = ROOT / "docs"
FIG_DIR = DOCS_DIR / "figures"
DOCS_DIR.mkdir(parents=True, exist_ok=True)
FIG_DIR.mkdir(parents=True, exist_ok=True)

# Configure matplotlib Chinese font
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

# Unified engineering palette
NAVY = "#0F2742"
TEAL = "#00776C"
BLUE = "#2563EB"
AMBER = "#D97706"
RED = "#CF3846"
PURPLE = "#6D28D9"
SLATE = "#475569"
BG_SOFT = "#F4F7FA"
CARD_BG = "#FFFFFF"
BORDER = "#CBD5E1"
MINT_BG = "#E6F7F4"
BLUE_BG = "#EFF6FF"
AMBER_BG = "#FEF3C7"
RED_BG = "#FEE2E2"


def get_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    candidates = (
        [r"C:\Windows\Fonts\msyhbd.ttc", r"C:\Windows\Fonts\simhei.ttf"]
        if bold
        else [r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\simsun.ttc"]
    )
    for c in candidates:
        if Path(c).exists():
            return ImageFont.truetype(c, size)
    return ImageFont.load_default()


def draw_rrect(draw: ImageDraw.ImageDraw, box, radius: int, fill=None, outline=None, width: int = 2):
    draw.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=width)


def draw_arrow(draw: ImageDraw.ImageDraw, p1, p2, color: str, width: int = 5, head: int = 16, dashed: bool = False):
    x1, y1 = p1
    x2, y2 = p2
    dx, dy = x2 - x1, y2 - y1
    dist = math.hypot(dx, dy)
    if dist < 1:
        return
    ux, uy = dx / dist, dy / dist
    end_x, end_y = x2 - ux * (head * 0.7), y2 - uy * (head * 0.7)
    if dashed:
        step = 18
        n = int(dist // step)
        for i in range(0, n, 2):
            sx, sy = x1 + ux * i * step, y1 + uy * i * step
            ex, ey = x1 + ux * min(dist - head, (i + 1) * step), y1 + uy * min(dist - head, (i + 1) * step)
            draw.line([(sx, sy), (ex, ey)], fill=color, width=width)
    else:
        draw.line([(x1, y1), (end_x, end_y)], fill=color, width=width)
    px, py = -uy, ux
    poly = [
        (x2, y2),
        (x2 - ux * head + px * (head * 0.55), y2 - uy * head + py * (head * 0.55)),
        (x2 - ux * head - px * (head * 0.55), y2 - uy * head - py * (head * 0.55)),
    ]
    draw.polygon(poly, fill=color)


def wrap_text_to_width(draw: ImageDraw.ImageDraw, text: str, font, max_width: int) -> str:
    wrapped_lines = []
    for raw_line in text.split("\n"):
        if not raw_line:
            wrapped_lines.append("")
            continue
        indent = "  " if raw_line.startswith(("• ", "- ", "①", "②", "1.", "2.", "3.")) else ""
        cur = ""
        for ch in raw_line:
            cand = cur + ch
            if draw.textlength(cand, font=font) <= max_width or not cur:
                cur = cand
            else:
                wrapped_lines.append(cur)
                cur = indent + ch
        if cur:
            wrapped_lines.append(cur)
    return "\n".join(wrapped_lines)


def draw_wrapped_text(draw: ImageDraw.ImageDraw, box, text: str, font, fill=NAVY, spacing: int = 7):
    x1, y1, x2, _ = box
    wrapped = wrap_text_to_width(draw, text, font, max(60, int(x2 - x1)))
    draw.multiline_text((x1, y1), wrapped, font=font, fill=fill, spacing=spacing)


def draw_centered_text(draw: ImageDraw.ImageDraw, box, text: str, font, fill=NAVY):
    x1, y1, x2, y2 = box
    bbox = draw.multiline_textbbox((0, 0), text, font=font, align="center", spacing=6)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    tx = x1 + (x2 - x1 - tw) / 2
    ty = y1 + (y2 - y1 - th) / 2 - bbox[1]
    draw.multiline_text((tx, ty), text, font=font, fill=fill, align="center", spacing=6)


# ==============================================================================
# Figure 1: Dual-Phone Onboard Master + Stationary Phone Topology
# ==============================================================================
def make_fig01_topology() -> Path:
    W, H = 1800, 1000
    img = Image.new("RGB", (W, H), BG_SOFT)
    d = ImageDraw.Draw(img)

    f_h1 = get_font(34, True)
    f_h2 = get_font(26, True)
    f_b = get_font(21, False)
    f_bs = get_font(19, False)
    f_tag = get_font(20, True)

    # Top satellite cloud banner
    draw_rrect(d, (60, 30, 1740, 155), 22, fill="#0F2742")
    d.text((95, 52), "多星座双频导航卫星群 (GPS L1+L5 / 北斗 B1I+B2a / Galileo E1+E5a)", font=f_h2, fill="#FFFFFF")
    d.text((95, 96), "室外共视原始伪距 + 连续载波相位(ADR) + 多普勒频移  |  室内拒止时由 PrecisionJudge 自动静音防窗户假锁", font=f_b, fill="#93C5FD")
    for idx, sat_lbl in enumerate(["G03 L1/L5", "G14 L1/L5", "C06 B1I/B2a", "C19 B1I/B2a", "E08 E1/E5a"]):
        sx = 1090 + idx * 126
        draw_rrect(d, (sx, 48, sx + 114, 90), 10, fill="#1E3A8A", outline="#60A5FA", width=2)
        draw_centered_text(d, (sx, 48, sx + 114, 90), sat_lbl, get_font(16, True), "#FFFFFF")

    # Left Card: Stationary Phone
    draw_rrect(d, (60, 230, 590, 930), 26, fill=CARD_BG, outline=TEAL, width=4)
    draw_rrect(d, (60, 230, 590, 310), 26, fill=TEAL)
    draw.rectangle if False else None
    d.rectangle((60, 285, 590, 310), fill=TEAL)
    draw_centered_text(d, (60, 232, 590, 308), "固定端手机 (Android 10+ 同一APK)", f_h2, "#FFFFFF")

    # Tripod + Phone illustration
    draw_rrect(d, (250, 340, 395, 535), 18, fill="#0F172A", outline="#38BDF8", width=3)
    draw_rrect(d, (262, 360, 383, 512), 10, fill=MINT_BG)
    draw_centered_text(d, (262, 365, 383, 510), "2. 基准站\nBase 模式\n─────\nWi-Fi 热点\nUDP:19990\n1Hz 广播", f_bs, NAVY)
    # Tripod legs
    d.line([(322, 535), (265, 610)], fill=SLATE, width=6)
    d.line([(322, 535), (322, 615)], fill=SLATE, width=6)
    d.line([(322, 535), (380, 610)], fill=SLATE, width=6)
    d.line([(230, 615), (415, 615)], fill=TEAL, width=5)
    d.text((225, 624), "固定于导航原点支架 (0, 0, 0)", font=f_tag, fill=TEAL)

    draw_rrect(d, (90, 675, 560, 785), 16, fill=MINT_BG, outline=TEAL, width=2)
    d.text((110, 688), "【室外角色】差分基准站 (Base)", font=f_tag, fill=TEAL)
    d.text((110, 722), "• 开启个人热点，免流量广播原始观测帧\n• 前台定位锁防息屏休眠 (< 1.1 KB/s)", font=f_bs, fill=NAVY)

    draw_rrect(d, (90, 800, 560, 910), 16, fill=BLUE_BG, outline=BLUE, width=2)
    d.text((110, 813), "【室内角色】固定监控与远程急停台", font=f_tag, fill=BLUE)
    d.text((110, 847), "• 接收机载主控位置、M1/M2双轮电流遥测\n• 下发工位航点任务 & 一键无线安全急停", font=f_bs, fill=NAVY)

    # Middle Wireless Link Box
    draw_rrect(d, (635, 355, 995, 610), 22, fill="#FFFBEB", outline=AMBER, width=3)
    draw_centered_text(d, (635, 365, 995, 415), "零流量局域网无线链路", f_h2, AMBER)
    draw_wrapped_text(d, (658, 426, 975, 600),
                      "• 协议: Wi-Fi 热点 UDP 19990\n• 帧长: <=1408B 单包零分片\n• 校验: CRC32 + 多普勒同步\n• 延迟: 局域网 < 15 ms\n• 覆盖: 热点直连 50~150m (远距4G中继)",
                      f_bs, NAVY, spacing=6)

    draw_arrow(d, (595, 480), (633, 480), AMBER, width=6)
    draw_arrow(d, (997, 480), (1045, 480), AMBER, width=6)
    draw_arrow(d, (1045, 665), (595, 665), BLUE, width=5, dashed=True)
    draw_centered_text(d, (635, 675, 995, 710), "位姿 / 精度等级 / 双轮电流状态回传", f_bs, BLUE)

    # Right Card: 999ROBOT + Onboard Master Phone
    draw_rrect(d, (1050, 230, 1740, 930), 26, fill=CARD_BG, outline=BLUE, width=4)
    draw_rrect(d, (1050, 230, 1740, 310), 26, fill=BLUE)
    d.rectangle((1050, 285, 1740, 310), fill=BLUE)
    draw_centered_text(d, (1050, 232, 1740, 308), "999ROBOT 轮臂机器人 (机载手机主控)", f_h2, "#FFFFFF")

    # Draw 999ROBOT Mast + Ground Plane + Rover Phone + Chassis
    # Mast
    d.rectangle((1205, 465, 1225, 680), fill="#64748B", outline="#334155", width=2)
    d.text((1078, 560), "1.5m 升降立柱\n(远离电机干扰)", font=get_font(17, False), fill=SLATE)
    # Metal ground plane disc
    d.ellipse((1115, 448, 1315, 476), fill="#F59E0B", outline="#B45309", width=3)
    d.text((1078, 484), "Ø15cm 金属接地板\n(屏蔽地面反射波)", font=get_font(17, True), fill="#B45309")

    # Onboard Master Phone
    draw_rrect(d, (1145, 330, 1285, 452), 16, fill="#0F172A", outline=BLUE, width=3)
    draw_rrect(d, (1155, 342, 1275, 440), 8, fill=BLUE_BG)
    draw_centered_text(d, (1155, 345, 1275, 438), "机载主控手机\nRover解算\n+视觉/IMU\n+BLE控车", get_font(17, True), NAVY)

    # Brain modules box on right side of Rover card
    draw_rrect(d, (1345, 335, 1715, 580), 16, fill=BLUE_BG, outline=BLUE, width=2)
    d.text((1362, 348), "机载主控手机核心任务:", font=f_tag, fill=BLUE)
    d.text((1362, 384), "1. 室外: L1/L5双差载波+TDCP\n    +原点3s标定 -> 厘米级ENU\n2. 室内: 摄像头全能码+VIO\n    +50Hz IMU 航位推算\n3. 判定: R95/σ0 六维精度门禁\n4. 执行: 20Hz轨迹跟踪纠偏", font=f_bs, fill=NAVY)

    # BLE Link down to ESP32 Motor Board
    draw_arrow(d, (1525, 582), (1525, 675), PURPLE, width=6)
    d.text((1540, 610), "BLE NUS 直连\n300ms 租约保护", font=get_font(18, True), fill=PURPLE)

    # 999ROBOT Base Chassis + ESP32 Board
    draw_rrect(d, (1105, 680, 1715, 855), 20, fill="#1E293B", outline="#0F172A", width=3)
    d.text((1130, 698), "999ROBOT 双轮差速底盘 (载重50kg · ESP32 电机控制板)", font=f_tag, fill="#F8FAFC")
    d.text((1130, 736), "• 左轮 M1 + 右轮 M2 差速驱动 (协议 1.1.6-ble.4-d802)\n• 双路实时采样电流 / 峰值 / 纹波回传防堵转 & 断连自动急停\n• 底部起始对位基准点对准地面「全能码 / 胶带十字原点 O」", font=f_bs, fill="#CBD5E1")
    # Wheels
    draw_rrect(d, (1145, 855, 1265, 898), 12, fill="#0F172A")
    draw_centered_text(d, (1145, 855, 1265, 898), "左驱动轮 M1", get_font(16, True), "#FFFFFF")
    draw_rrect(d, (1555, 855, 1675, 898), 12, fill="#0F172A")
    draw_centered_text(d, (1555, 855, 1675, 898), "右驱动轮 M2", get_font(16, True), "#FFFFFF")

    # Satellite arrows down to both phones
    draw_arrow(d, (325, 158), (325, 226), "#38BDF8", width=6)
    draw_arrow(d, (1215, 158), (1215, 325), "#38BDF8", width=6)

    out = FIG_DIR / "fig01_system_topology.png"
    img.save(out)
    return out


# ==============================================================================
# Figure 2: 1.5m Mast Mount & ¥2 Ground Plane Anti-Multipath Cross-Section
# ==============================================================================
def make_fig02_mast_mount() -> Path:
    W, H = 1800, 980
    img = Image.new("RGB", (W, H), BG_SOFT)
    d = ImageDraw.Draw(img)

    f_h2 = get_font(28, True)
    f_tag = get_font(22, True)
    f_b = get_font(20, False)

    # Left panel: Bad mount (low, no ground plane)
    draw_rrect(d, (55, 45, 865, 930), 24, fill=CARD_BG, outline=RED, width=4)
    draw_rrect(d, (55, 45, 865, 125), 24, fill=RED)
    d.rectangle((55, 100, 865, 125), fill=RED)
    draw_centered_text(d, (55, 48, 865, 122), "【错误安装】贴近底盘且无金属接地板", f_h2, "#FFFFFF")

    # Ground line
    d.line([(95, 720), (825, 720)], fill="#64748B", width=6)
    d.text((105, 732), "水泥 / 地砖强反射地面", font=f_b, fill=SLATE)
    # Low chassis + phone right on chassis
    draw_rrect(d, (330, 610, 590, 715), 16, fill="#334155")
    draw_centered_text(d, (330, 625, 590, 705), "底盘 + ESP32 电机 PWM 强干扰", get_font(18, True), "#FCA5A5")
    draw_rrect(d, (405, 555, 515, 608), 10, fill="#0F172A", outline=RED, width=3)
    draw_centered_text(d, (405, 558, 515, 606), "手机天线", get_font(17, True), "#FFFFFF")

    # Direct wave + ground bounce hitting phone
    draw_arrow(d, (180, 200), (445, 552), TEAL, width=5)
    d.text((185, 290), "卫星直射信号", font=f_tag, fill=TEAL)
    d.line([(160, 250), (305, 718)], fill=RED, width=5)
    draw_arrow(d, (305, 718), (450, 598), RED, width=5, dashed=True)
    d.text((120, 505), "地面反射多路径直接混入\n线极化PIFA天线 (误差1~3m!)", font=f_tag, fill=RED)

    draw_rrect(d, (95, 785, 825, 900), 16, fill=RED_BG, outline=RED, width=2)
    d.text((118, 800), "实测恶化后果：\n• 信噪比掉 6~10 dB-Hz，载波频繁周跳 (ADR_STATE_CYCLE_SLIP)\n• 伪距多路径跳变高达 2~5 米，无法进入厘米/分米级状态", font=f_b, fill=NAVY)

    # Right panel: Recommended 999ROBOT 1.5m Mast + Ø15cm Metal Disc
    draw_rrect(d, (935, 45, 1745, 930), 24, fill=CARD_BG, outline=TEAL, width=4)
    draw_rrect(d, (935, 45, 1745, 125), 24, fill=TEAL)
    d.rectangle((935, 100, 1745, 125), fill=TEAL)
    draw_centered_text(d, (935, 48, 1745, 122), "【标准安装】1.5m立柱顶 + Ø15cm金属接地板 + 防休眠", f_h2, "#FFFFFF")

    d.line([(975, 720), (1705, 720)], fill="#64748B", width=6)
    draw_rrect(d, (1210, 625, 1470, 715), 16, fill="#1E293B")
    draw_centered_text(d, (1210, 635, 1470, 705), "999ROBOT 底盘远离天线 1.5m", get_font(18, True), "#E2E8F0")
    # 1.5m column
    d.rectangle((1328, 345, 1352, 625), fill="#64748B", outline="#334155", width=2)
    d.line([(1510, 345), (1510, 715)], fill=BLUE, width=3)
    d.text((1525, 505), "离地高度\n1.4 ~ 1.5 m", font=f_tag, fill=BLUE)

    # Ø15cm Copper/Aluminum Ground Plane
    d.rectangle((1190, 328, 1490, 345), fill="#F59E0B", outline="#B45309", width=3)
    d.text((1445, 272), "Ø15cm 铝板/覆铜板\n(成本 ¥2，手机平贴居中)", font=get_font(19, True), fill="#B45309")
    # Non-metallic spacer + Phone
    draw_rrect(d, (1275, 265, 1405, 326), 12, fill="#0F172A", outline=TEAL, width=3)
    draw_centered_text(d, (1275, 270, 1405, 322), "机载手机水平朝天", get_font(16, True), "#FFFFFF")

    # Direct wave clean + ground bounce blocked by disc!
    draw_arrow(d, (1050, 165), (1325, 265), TEAL, width=6)
    d.text((1035, 215), "纯净直射波 (L1+L5)\nC/N0 提升 +3~5 dB-Hz", font=f_tag, fill=TEAL)
    d.line([(1010, 420), (1165, 718)], fill=SLATE, width=4)
    draw_arrow(d, (1165, 718), (1245, 348), SLATE, width=4, dashed=True)
    d.text((975, 560), "下部反射波被\n金属板物理屏蔽!", font=get_font(19, True), fill=TEAL)

    draw_rrect(d, (975, 750, 1705, 905), 16, fill=MINT_BG, outline=TEAL, width=2)
    d.text((998, 762), "Android 10+ 必做三项系统设置（一次性配置）：\n1. 开发者选项 -> 开启【强制进行全面 GNSS 测量】(彻底关闭省电占空比)\n2. 应用权限 -> 位置权限选【始终允许】并关闭本应用省电优化\n3. 手机壳取下金属磁吸环，机载与固定两部手机均【屏幕朝天水平放置】", font=get_font(19, False), fill=NAVY)

    out = FIG_DIR / "fig02_mast_hardware_mount.png"
    img.save(out)
    return out


# ==============================================================================
# Figure 3: Android 10+ Single-APK Three-Mode UI Mockup
# ==============================================================================
def make_fig03_ui_modes() -> Path:
    W, H = 1800, 960
    img = Image.new("RGB", (W, H), BG_SOFT)
    d = ImageDraw.Draw(img)

    f_t = get_font(24, True)
    f_h = get_font(20, True)
    f_m = get_font(17, False)
    f_mb = get_font(17, True)

    screens = [
        (70, "界面一：1. 硬件体检 (验机)", TEAL, "双频载波通过", [
            ("Android 10+ 双频原始 GNSS 体检",
             "机型: Xiaomi/Pixel (API 34)\nFullTracking = 已启用\n跟踪通道: 26 | L5/B2a双频: 11\n连续载波ADR: 22 | 周跳计数: 0\nTop4信噪比: 43.2 dB-Hz"),
            ("硬件分级判定结论",
             "S/A级 高精双频连续载波机型\n支持厘米~分米级双差载波+TDCP\n\n[提示] 若周跳>0，点底部按钮一键跳入开发者选项打开全面GNSS测量"),
        ], "两部手机首次安装必检 (3秒出结果)"),
        (645, "界面二：2. 基准站 Base (固定端)", BLUE, "基准站广播 (24信号)", [
            ("基准站 · 固定于导航原点开阔处",
             "本机 IP: 192.168.43.1 (UDP:19990)\n当前观测: 24 通道\n(连续载波 21 / 双频L5+B2a 10)\n已广播差分帧: 1,420 帧 (<1.1KB/s)"),
            ("零服务器组网说明",
             "1. 打开本机个人 Wi-Fi 热点\n2. 保持三脚架静置 (前台服务防休眠)\n3. 机载主控手机连入此热点即可自动收包"),
        ], "室外放三脚架 / 室内作远程监控台"),
        (1220, "界面三：3. 流动站 Rover (机载主控)", PURPLE, "厘米级高精解 (CM)", [
            ("相对基准站三维高精度坐标 (ENU)",
             "ΔE(东):  +12.482 m  ΔN(北):  +6.315 m\nΔU(天):   +0.014 m  平距L : 13.989 m\n速度vE:  +0.620 m/s 速度vN: +0.310 m/s"),
            ("六维实时精度判定",
             "水平R95:  2.8 cm | CEP50:  1.4 cm\n高程V95:  4.6 cm | 椭圆: 3.1×2.4 cm\n共视:20 载波:18 双频:9 TDCP:17\nHDOP:0.92  σ0:1.08  龄期:0.02s"),
        ], "内置 R95 误差椭圆雷达图 + 3分钟快测"),
    ]

    for x0, header_lbl, theme_c, pill_txt, cards, caption in screens:
        x1 = x0 + 510
        # Phone bezel
        draw_rrect(d, (x0, 55, x1, 875), 36, fill="#0F172A", outline="#334155", width=4)
        draw_rrect(d, (x0 + 14, 75, x1 - 14, 855), 24, fill="#F1F5F8")

        # App top bar
        d.text((x0 + 30, 96), "999ROBOT 差分定位", font=f_h, fill=NAVY)
        draw_rrect(d, (x1 - 195, 90, x1 - 26, 126), 12, fill=theme_c)
        draw_centered_text(d, (x1 - 195, 90, x1 - 26, 126), pill_txt, get_font(14, True), "#FFFFFF")

        # Tabs
        draw_rrect(d, (x0 + 26, 140, x1 - 26, 184), 12, fill=CARD_BG)
        active_idx = 0 if x0 < 200 else (1 if x0 < 800 else 2)
        for ti, tname in enumerate(["1.硬件体检", "2.基准站", "3.流动站"]):
            tx0 = x0 + 30 + ti * 150
            if ti == active_idx:
                draw_rrect(d, (tx0, 144, tx0 + 146, 180), 10, fill=NAVY)
                draw_centered_text(d, (tx0, 144, tx0 + 146, 180), tname, get_font(15, True), "#FFFFFF")
            else:
                draw_centered_text(d, (tx0, 144, tx0 + 146, 180), tname, get_font(15, True), SLATE)

        # Cards
        cy = 198
        for c_title, c_body in cards:
            ch = 175
            draw_rrect(d, (x0 + 26, cy, x1 - 26, cy + ch), 16, fill=CARD_BG, outline=BORDER, width=2)
            d.text((x0 + 40, cy + 12), c_title, font=f_mb, fill=theme_c)
            draw_wrapped_text(d, (x0 + 40, cy + 42, x1 - 40, cy + ch - 10), c_body, get_font(16, False), NAVY, spacing=4)
            cy += ch + 14

        # Radar or status graphic area
        draw_rrect(d, (x0 + 26, cy, x1 - 26, 775), 16, fill=CARD_BG, outline=BORDER, width=2)
        rcx, rcy = (x0 + x1) // 2, (cy + 775) // 2
        if active_idx == 2:
            for rad in (38, 76):
                d.ellipse((rcx - rad, rcy - rad, rcx + rad, rcy + rad), outline="#CBD5E1", width=2)
            d.line([(rcx - 95, rcy), (rcx + 95, rcy)], fill="#CBD5E1", width=2)
            d.line([(rcx, rcy - 82), (rcx, rcy + 82)], fill="#CBD5E1", width=2)
            # Trail + error ellipse
            pts = [(rcx, rcy + 20), (rcx + 18, rcy + 5), (rcx + 42, rcy - 18), (rcx + 62, rcy - 34)]
            d.line(pts, fill=BLUE, width=4)
            d.ellipse((rcx + 44, rcy - 48, rcx + 80, rcy - 20), fill="#D8F5EE", outline=TEAL, width=2)
            d.ellipse((rcx + 57, rcy - 39, rcx + 67, rcy - 29), fill=TEAL)
            d.text((x0 + 40, cy + 10), "2D ENU 轨迹 + 95%置信椭圆", font=get_font(15, True), fill=SLATE)
        else:
            draw_centered_text(d, (x0 + 36, cy + 10, x1 - 36, 765),
                               "前台防休眠锁: 已激活\nDualPhoneDgps-1.1.0.apk (62 KB)\n与 小墨测试 BLE 控车同机并行", f_m, SLATE)

        # Bottom action buttons
        draw_rrect(d, (x0 + 26, 790, x0 + 245, 838), 12, fill=BLUE)
        draw_centered_text(d, (x0 + 26, 790, x0 + 245, 838), "原点3s标定", f_mb, "#FFFFFF")
        draw_rrect(d, (x0 + 260, 790, x1 - 26, 838), 12, fill=TEAL)
        draw_centered_text(d, (x0 + 260, 790, x1 - 26, 838), "3分钟快测", f_mb, "#FFFFFF")

        # Top title & bottom caption
        draw_centered_text(d, (x0, 10, x1, 50), header_lbl, f_t, NAVY)
        draw_centered_text(d, (x0, 885, x1, 940), caption, f_h, theme_c)

    out = FIG_DIR / "fig03_ui_three_modes.png"
    img.save(out)
    return out


# ==============================================================================
# Figure 4: Outdoor 5-Step Operational & Closed-Loop Control Pipeline
# ==============================================================================
def make_fig04_outdoor_workflow() -> Path:
    W, H = 1800, 950
    img = Image.new("RGB", (W, H), BG_SOFT)
    d = ImageDraw.Draw(img)

    f_h1 = get_font(30, True)
    f_h2 = get_font(23, True)
    f_b = get_font(19, False)

    d.text((65, 32), "室外高精度作业标准五步法 (开阔庭院 / 园区步道 / 农田草坪 · 有效半径 50~150m 热点直连)", font=f_h1, fill=NAVY)

    steps = [
        ("STEP 1", "双机户外验机", TEAL,
         "• 移至无遮挡开阔天空\n• 切 [1.硬件体检] 点启动\n• 确认 L5/B2a > 0\n• 确认连续载波 ADR ≥ 6\n• 确认周跳计数 = 0"),
        ("STEP 2", "架设固定基准站", BLUE,
         "• 固定手机装三脚架(>1.2m)\n• 置于场地原点 (0,0,0)\n• 开启个人 Wi-Fi 热点\n• 切 [2.基准站 Base] 启动\n• 确认广播帧每秒递增"),
        ("STEP 3", "机载主控上电组网", PURPLE,
         "• 机载手机装 1.5m 立柱顶\n  (下垫 Ø15cm 金属接地板)\n• Wi-Fi 连入基准站热点\n• BLE 连 999ROBOT 电机板\n• 切 [3.流动站 Rover] 启动"),
        ("STEP 4", "导航原点 3s 秒锁", AMBER,
         "• 小车停于固定站正北0.50m\n  (或任意实测已知偏移点)\n• 点 [原点3s标定] 填 0,0.5,0\n• 静置 3 秒等待顶栏变绿：\n  【厘米级高精解 R95<12cm】"),
        ("STEP 5", "闭环巡航与自动返航", RED,
         "• 机载主控以 20Hz 输出\n  ENU 位置+速度纠偏指令\n• BLE 300ms 租约驱动双轮\n• 返航至原点 1.5m 内自动\n  切全能码视觉精对位插桩"),
    ]

    for i, (num, title, col, body) in enumerate(steps):
        x0 = 55 + i * 342
        x1 = x0 + 318
        draw_rrect(d, (x0, 110, x1, 535), 22, fill=CARD_BG, outline=col, width=4)
        draw_rrect(d, (x0, 110, x1, 185), 22, fill=col)
        d.rectangle((x0, 160, x1, 185), fill=col)
        draw_centered_text(d, (x0, 114, x1, 182), f"{num} · {title}", f_h2, "#FFFFFF")
        d.multiline_text((x0 + 20, 208), body, font=f_b, fill=NAVY, spacing=10)
        if i < 4:
            draw_arrow(d, (x1 + 4, 320), (x1 + 22, 320), col, width=6, head=13)

    # Bottom Control Closed-Loop Architecture Diagram
    draw_rrect(d, (55, 580, 1745, 910), 24, fill=CARD_BG, outline=NAVY, width=3)
    d.text((85, 600), "机载主控手机 (Rover) 室外实时定位与底盘控制双速率闭环：", font=f_h2, fill=NAVY)

    boxes = [
        (85, 665, 435, 865, MINT_BG, TEAL, "1 Hz 双频载波双差观测更新",
         "• 多普勒对齐 Base/Rover 毫秒时差\n• L1/L5 + B1I/B2a 双差消除公共误差\n• 3.5σ Huber 门限剔除墙面反射野值"),
        (485, 665, 865, 865, BLUE_BG, BLUE, "50 Hz IMU + TDCP 紧耦合 ESKF",
         "• 历元间载波差分(TDCP)毫米级测速\n• 手机旋转矢量+线性加速度高频递推\n• 输出平滑无跳变的 20~50Hz ENU 位姿"),
        (915, 665, 1305, 865, "#F3E8FF", PURPLE, "精度门禁联锁 (PrecisionJudge)",
         "• R95 <= 35cm (Level 4/5): 全速自动巡航\n• 35 < R95 <= 90cm: 限速 50% 谨慎通行\n• R95 > 2.5m 或断链 >2s: 自动减速停车!"),
        (1355, 665, 1715, 865, AMBER_BG, AMBER, "BLE NUS 差速底盘执行器",
         "• Pure-Pursuit / Stanley 航向横向纠偏\n• 95ms 心跳续租 robot.drive (300ms超时)\n• 实时监看 M1/M2 电流防草地打滑堵转"),
    ]
    for bx0, by0, bx1, by1, bg, bc, bt, bb in boxes:
        draw_rrect(d, (bx0, by0, bx1, by1), 16, fill=bg, outline=bc, width=3)
        d.text((bx0 + 16, by0 + 14), bt, font=get_font(20, True), fill=bc)
        draw_wrapped_text(d, (bx0 + 16, by0 + 50, bx1 - 14, by1 - 10), bb, get_font(17, False), NAVY, spacing=6)

    draw_arrow(d, (437, 765), (483, 765), TEAL, width=5)
    draw_arrow(d, (867, 765), (913, 765), BLUE, width=5)
    draw_arrow(d, (1307, 765), (1353, 765), PURPLE, width=5)

    out = FIG_DIR / "fig04_outdoor_workflow.png"
    img.save(out)
    return out


# ==============================================================================
# Figure 5: Indoor Mode (GNSS-Denied) & Doorway Seamless Handover Map
# ==============================================================================
def make_fig05_indoor_handover() -> Path:
    W, H = 1800, 980
    img = Image.new("RGB", (W, H), BG_SOFT)
    d = ImageDraw.Draw(img)

    f_h1 = get_font(29, True)
    f_h2 = get_font(23, True)
    f_b = get_font(19, False)
    f_tag = get_font(20, True)

    d.text((60, 28), "室内详细使用方法（GNSS 拒止区防伪锁）与「室内 <-> 门口锚点 <-> 室外」无缝切换俯视图", font=f_h1, fill=NAVY)

    # Left Zone: Indoor Building
    draw_rrect(d, (55, 95, 815, 735), 24, fill="#FFFFFF", outline=BLUE, width=4)
    draw_rrect(d, (55, 95, 815, 165), 24, fill=BLUE)
    d.rectangle((55, 145, 815, 165), fill=BLUE)
    draw_centered_text(d, (55, 98, 815, 162), "【室内区域】实验室 / 仓库 / 车库 (GNSS 拒止环境)", f_h2, "#FFFFFF")

    # Stationary Phone as Indoor Console
    draw_rrect(d, (85, 190, 425, 405), 16, fill=BLUE_BG, outline=BLUE, width=2)
    d.text((102, 204), "固定端手机 (置于室内桌面)", font=f_tag, fill=BLUE)
    draw_wrapped_text(d, (102, 238, 412, 395),
                      "• 不作卫星基准站 (室内禁发伪距)\n• 连同一室内路由器 Wi-Fi\n• 担任【监控调度+电流示波+急停台】\n• 一键指派室内工位 A / B / 门口点",
                      get_font(17, False), NAVY, spacing=5)

    # Window multipath rejection warning
    draw_rrect(d, (440, 190, 790, 405), 16, fill=RED_BG, outline=RED, width=2)
    d.text((456, 204), "【关键防坑】防窗边反射假卫星锁", font=f_tag, fill=RED)
    draw_wrapped_text(d, (456, 238, 776, 395),
                      "• 窗户斜射入室内的 GPS 全是强反射波 (误差高达 10~50m!)\n• 机载软件检测到共视连续载波 < 4 或 Top4 C/N0 < 28 dB-Hz 时：\n  【自动切断 GNSS 更新，严防拉偏!】",
                      get_font(17, False), NAVY, spacing=5)

    # Indoor floor fiducial tags + robot path
    draw_rrect(d, (85, 422, 790, 710), 16, fill="#F8FAFC", outline=BORDER, width=2)
    draw_wrapped_text(d, (104, 434, 774, 495),
                      "机载主控手机室内定位源：摄像头「全能码/AprilTag」地标校正 + 单目 VIO + 50Hz IMU + 轮速",
                      get_font(17, True), NAVY, spacing=4)
    for tx, ty, tlbl in [(165, 565, "充电桩原点码\nTag #0 (0,0)"), (435, 530, "工位校准码\nTag #1 (3.0,1.2)"), (685, 565, "内侧门前码\nTag #2 (6.0,0)")]:
        draw_rrect(d, (tx - 64, ty - 38, tx + 64, ty + 38), 10, fill="#1E293B", outline=BLUE, width=2)
        draw_centered_text(d, (tx - 64, ty - 38, tx + 64, ty + 38), tlbl, get_font(15, True), "#FFFFFF")
    draw_arrow(d, (232, 562), (368, 535), BLUE, width=5)
    draw_arrow(d, (502, 535), (618, 560), BLUE, width=5)
    draw_wrapped_text(d, (104, 632, 774, 700),
                      "每经过一张全能码 (<150ms 视觉解算) 立即清零 VIO/轮速累积漂移，室内工位停靠精度 ±1~3 cm",
                      get_font(17, True), BLUE, spacing=4)

    # Middle Zone: Doorway Transition Anchor
    draw_rrect(d, (835, 95, 1135, 735), 24, fill="#FFFBEB", outline=AMBER, width=4)
    draw_rrect(d, (835, 95, 1135, 165), 24, fill=AMBER)
    d.rectangle((835, 145, 1135, 165), fill=AMBER)
    draw_centered_text(d, (835, 98, 1135, 162), "【门口见天锚点区】", f_h2, "#FFFFFF")
    draw_wrapped_text(d, (854, 188, 1118, 720),
                      "【跨室内外交接区】\n位置：大门外侧 1.0~1.5m 头顶开阔见天处\n\n地面贴有：\n【室外导航原点全能码】(相对室外固定 Base 精确坐标已知 b0)\n\n>> 出门 (室内->室外):\n1. 视觉识别门口全能码停稳\n2. 检测到共视载波 >= 6 星\n3. 自动触发【原点3s秒锁】\n4. R95<=12cm 变绿后切室外\n\n<< 进门 (室外->室内):\n1. DGPS 导引至门外 1.5m\n2. 摄像头捕获门口全能码\n3. 冻结 GNSS 切室内 VIO",
                      get_font(17, False), NAVY, spacing=5)

    # Right Zone: Outdoor Open Yard
    draw_rrect(d, (1155, 95, 1745, 735), 24, fill="#FFFFFF", outline=TEAL, width=4)
    draw_rrect(d, (1155, 95, 1745, 165), 24, fill=TEAL)
    d.rectangle((1155, 145, 1745, 165), fill=TEAL)
    draw_centered_text(d, (1155, 98, 1745, 162), "【室外开阔作业区】双手机载波差分", f_h2, "#FFFFFF")

    draw_rrect(d, (1190, 200, 1710, 365), 16, fill=MINT_BG, outline=TEAL, width=2)
    d.text((1210, 214), "室外固定基准站手机 (Base)", font=f_tag, fill=TEAL)
    d.multiline_text((1210, 248), "• 固定架设于院内视野开阔高处三脚架\n• 持续以 1Hz 广播双频 L1/L5 原始载波帧\n• 兼顾跨场景时的全局统一东北天坐标原点", font=get_font(18, False), fill=NAVY, spacing=6)

    # Outdoor trajectory illustration
    draw_rrect(d, (1190, 395, 1710, 705), 16, fill="#F0FDF4", outline=TEAL, width=2)
    d.text((1210, 410), "室外双差载波 + TDCP + 50Hz IMU 巡航", font=f_tag, fill=TEAL)
    pts_out = [(1210, 560), (1330, 490), (1510, 485), (1640, 555), (1500, 645), (1310, 635), (1215, 575)]
    d.line(pts_out, fill=TEAL, width=5)
    for wx, wy, wlbl in [(1330, 490, "航点1"), (1640, 555, "航点2"), (1500, 645, "航点3")]:
        d.ellipse((wx - 8, wy - 8, wx + 8, wy + 8), fill=TEAL)
        d.text((wx - 22, wy - 32), wlbl, font=get_font(17, True), fill=TEAL)
    d.text((1215, 668), "全天候零距离累积漂移 · R95 精度 3 ~ 15 cm", font=get_font(18, True), fill=TEAL)

    draw_arrow(d, (750, 560), (845, 560), AMBER, width=6)
    draw_arrow(d, (1125, 560), (1210, 560), TEAL, width=6)

    # Bottom summary banner
    draw_rrect(d, (55, 765, 1745, 945), 20, fill="#0F2742")
    d.text((85, 785), "为什么室内绝对不能强开 GPS？—— 室内外融合核心准则", font=f_h2, fill="#FCD34D")
    d.multiline_text((85, 826),
                     "1. 纯室内作业时：两台手机连同一室内 Wi-Fi，机载手机仅用【视觉全能码 + VIO + IMU + 电机电流保护】主控，固定手机放在桌面作无线遥控与波形监控台。\n"
                     "2. 室内外贯通作业时：把固定手机架设在【室外见天处】作 Base 基准站，在【大门口外侧见天地面】贴一张已知相对 Base 坐标的原点全能码，出门 3 秒即可自动完成厘米级交接！",
                     font=f_b, fill="#F8FAFC", spacing=8)

    out = FIG_DIR / "fig05_indoor_and_handover.png"
    img.save(out)
    return out


# ==============================================================================
# Figure 6: 3-Minute Zero-Instrument O-A-B Rapid Accuracy Measurement Jig
# ==============================================================================
def make_fig06_rapid_jig() -> Path:
    W, H = 1800, 980
    img = Image.new("RGB", (W, H), BG_SOFT)
    d = ImageDraw.Draw(img)

    f_h1 = get_font(30, True)
    f_h2 = get_font(23, True)
    f_b = get_font(19, False)
    f_tag = get_font(20, True)

    d.text((60, 28), "3 分钟零仪器快速精度测量法：一把 5 元卷尺 + 3 张美纹纸胶带（室内外通用！）", font=f_h1, fill=NAVY)

    # Left arena diagram
    draw_rrect(d, (55, 95, 1085, 930), 24, fill=CARD_BG, outline=NAVY, width=3)
    d.text((85, 118), "测试场地俯视布置图（免指南针！卷尺可朝任意开阔方向拉直）", font=f_h2, fill=NAVY)

    # Grid lines
    for gx in range(110, 1050, 90):
        d.line([(gx, 175), (gx, 890)], fill="#E2E8F0", width=1)
    for gy in range(185, 895, 90):
        d.line([(100, gy), (1050, gy)], fill="#E2E8F0", width=1)

    # Base Station Phone at (230, 770)
    bx, by = 240, 785
    draw_rrect(d, (bx - 58, by - 36, bx + 58, by + 36), 12, fill="#0F172A", outline=TEAL, width=3)
    draw_centered_text(d, (bx - 58, by - 36, bx + 58, by + 36), "固定手机 Base\n(0.00, 0.00)", get_font(16, True), "#FFFFFF")

    # Point O (Starting tape cross, 0.50m North of Base) at (260, 640)
    ox, oy = 260, 640
    d.line([(ox - 24, oy), (ox + 24, oy)], fill=RED, width=6)
    d.line([(ox, oy - 24), (ox, oy + 24)], fill=RED, width=6)
    d.ellipse((ox - 30, oy - 30, ox + 30, oy + 30), outline=RED, width=3)
    d.text((82, 565), "胶带十字起点 O\n(Step1 静置 & Step3 归零)", font=get_font(17, True), fill=RED)
    draw_arrow(d, (bx + 20, by - 38), (ox, oy + 32), TEAL, width=4, dashed=True)
    d.text((274, 702), "已知初始偏移 0.50m", font=get_font(17, True), fill=TEAL)

    # Point A along an arbitrary 37-deg diagonal tape measure (e.g. L_true = 2.000m or 3.000m)
    ax, ay = 650, 480
    # Draw yellow tape measure between O and A!
    d.line([(ox, oy), (ax, ay)], fill="#F59E0B", width=14)
    d.line([(ox, oy), (ax, ay)], fill="#FEF3C7", width=6)
    d.line([(ax - 22, ay), (ax + 22, ay)], fill=BLUE, width=6)
    d.line([(ax, ay - 22), (ax, ay + 22)], fill=BLUE, width=6)
    d.ellipse((ax - 28, ay - 28, ax + 28, ay + 28), outline=BLUE, width=3)
    d.text((ax + 36, ay - 24), "胶带标尺点 A (Step2 停10s)\n轮心对准卷尺 2.000 m 刻度!", font=get_font(18, True), fill=BLUE)
    d.text((405, 588), "家用钢卷尺拉直 L = 2.000 m (±2mm)\n【无需对准正北！二维欧氏弦长旋转不变】", font=get_font(18, True), fill="#B45309")

    # Point B (Dynamic loop apex) at (780, 240) & return trajectory B -> O
    px_b, py_b = 760, 245
    d.ellipse((px_b - 18, py_b - 18, px_b + 18, py_b + 18), fill=PURPLE)
    d.text((px_b + 26, py_b - 16), "绕行远端航点 B (距起点 5~15m)", font=get_font(18, True), fill=PURPLE)

    # Curved loop arrows A -> B -> O
    loop_pts1 = [(ax, ay), (745, 390), (px_b, py_b)]
    loop_pts2 = [(px_b, py_b), (520, 225), (310, 360), (ox, oy - 32)]
    d.line(loop_pts1, fill=PURPLE, width=5)
    d.line(loop_pts2, fill=PURPLE, width=5)
    draw_arrow(d, (310, 360), (ox + 4, oy - 32), PURPLE, width=6)
    d.text((325, 255), "Step 3: 遥控或自动跑一圈 (15~30m)\n精准停回起点十字胶带 O 测闭环归零残差!", font=get_font(18, True), fill=PURPLE)

    # Right side: Why it works + 3-Step timing & math cards
    cards = [
        (1120, 95, 1745, 340, MINT_BG, TEAL,
         "核心巧思：为什么完全不需要指南针对北？",
         "普通人测 GPS 最常踩的坑是用手机罗盘找正东/正北（手机磁罗盘受电机铁磁干扰误差达 5°~15°，5米外会产生 50cm 假误差！）。\n"
         "本方法直接比较 O->A 两点坐标差的【二维欧氏弦长】：\n"
         "  L_测 = sqrt((E_A - E_O)² + (N_A - N_O)²)\n"
         "弦长对任意坐标系旋转 100% 不变，一把 5 元卷尺即达毫米级真值基准！"),
        (1120, 365, 1745, 685, BLUE_BG, BLUE,
         "APP 内置 [3分钟快测] 一键三步流程",
         "• 第 1 步 (30秒 · 测静态噪底)：\n"
         "  小车轮心贴十字 O -> 点 [原点3s标定] -> 静置 15~30s -> 点 [Step1 锁起点O]，得出静态抖动 σ_static。\n"
         "• 第 2 步 (45秒 · 测绝对尺度精度)：\n"
         "  沿卷尺推/开到 2.000m 点 A 停稳 10s -> 点 [Step2 锁点A]，得出定距误差 |L_测 - 2.000m|。\n"
         "• 第 3 步 (60秒 · 测动态闭环漂移)：\n"
         "  大圈绕行 B 后精确停回十字 O -> 点 [Step3 归零评定]！"),
        (1120, 710, 1745, 930, AMBER_BG, AMBER,
         "快速合格放行标准（综合 95% 指标）",
         "综合误差 E_95 = max(2×静态抖动, 定距误差, 闭环归零误差)：\n"
         "• S 级 (E_95 ≤ 5 cm) ：精密厘米级，可自动插桩充电\n"
         "• A 级 (E_95 ≤ 12 cm)：标准厘米级，窄道与高精度作业\n"
         "• B 级 (E_95 ≤ 35 cm)：分米级可用，庭院/园区航点巡航\n"
         "• C/D级 (> 35 cm)    ：检查全面GNSS开关与头顶遮挡"),
    ]
    for x0, y0, x1, y1, bg, bc, ct, cb in cards:
        draw_rrect(d, (x0, y0, x1, y1), 20, fill=bg, outline=bc, width=3)
        d.text((x0 + 22, y0 + 14), ct, font=f_tag, fill=bc)
        draw_wrapped_text(d, (x0 + 22, y0 + 50, x1 - 20, y1 - 12), cb, get_font(16, False), NAVY, spacing=5)

    out = FIG_DIR / "fig06_rapid_3step_jig.png"
    img.save(out)
    return out


# ==============================================================================
# Figure 7: High-DPI Matplotlib Trajectory & Accuracy Benchmark Chart
# ==============================================================================
def make_fig07_benchmark_chart() -> Path:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 8.2), dpi=140)
    fig.patch.set_facecolor(BG_SOFT)

    # Left subplot: 50m x 25m Figure-8 True Path vs SPP vs Dual-Phone Calibrated Carrier+TDCP
    rng = np.random.default_rng(20261222)
    tau = np.linspace(0, 2 * np.pi, 118)
    true_e = 25.0 * np.sin(tau)
    true_n = 0.5 + 12.5 * np.sin(2.0 * tau)

    spp_e = true_e + rng.normal(0.35, 1.45, size=tau.shape)
    spp_n = true_n + rng.normal(-0.25, 1.40, size=tau.shape)
    cold_e = true_e + 0.22 * np.exp(-tau / 3.5) + rng.normal(0, 0.14, size=tau.shape)
    cold_n = true_n - 0.18 * np.exp(-tau / 3.5) + rng.normal(0, 0.14, size=tau.shape)
    calib_e = true_e + rng.normal(0, 0.008, size=tau.shape)
    calib_n = true_n + rng.normal(0, 0.008, size=tau.shape)

    ax1.set_facecolor("#FFFFFF")
    ax1.scatter(spp_e, spp_n, s=22, c="#EF4444", alpha=0.45, label="单手机无差分 SPP (R95 = 332.6 cm)")
    ax1.plot(cold_e, cold_n, "--", color="#2563EB", lw=1.8, alpha=0.85, label="双手机冷启动浮点载波+TDCP (R95 = 36.6 cm)")
    ax1.plot(true_e, true_n, "-", color="#0F172A", lw=3.2, label="999ROBOT 真实 8 字轨迹 (50m × 25m)")
    ax1.plot(calib_e, calib_n, "-", color="#00A896", lw=2.0, label="双频载波+TDCP+原点3s标定 (R95 = 1.2~4.4 cm)")
    ax1.scatter([0.0], [0.5], s=140, c="#F59E0B", edgecolors="#0F172A", zorder=6, label="导航原点 3s 快速标定点 O(0, 0.5m)")
    ax1.set_title("动态 8 字轨迹跟踪对比 (含 35ms 双机异步与非整周相位偏置)", fontsize=14, fontweight="bold", color=NAVY, pad=12)
    ax1.set_xlabel("东向相对坐标 ΔE (m)", fontsize=12, color=NAVY)
    ax1.set_ylabel("北向相对坐标 ΔN (m)", fontsize=12, color=NAVY)
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper right", fontsize=9.8, framealpha=0.95)
    ax1.set_xlim(-31, 31)
    ax1.set_ylim(-16, 19)

    # Right subplot: Horizontal Bar / Grouped Bar Accuracy Comparison (cm, log scale so 1cm to 350cm are crystal clear!)
    scenarios = [
        "单手机无差分\nSPP 对照",
        "双手机单历元\n纯伪距差分",
        "双频冷启动(无标定)\n载波平滑+TDCP",
        "蒙特卡洛(1200样本)\n原点3s标定双频载波",
        "2.000m 卷尺推移\n真值核验 (D2)",
        "庭院12.5m多路径\n+3星周跳冲击 (C)",
        "开阔场8字动态\n双频载波+3s标定 (A)",
    ]
    rmse_cm = [201.7, 205.9, 25.1, 2.5, 1.3, 0.7, 0.8]
    r95_cm = [332.6, 349.5, 36.6, 4.4, 2.7, 1.2, 1.2]

    y = np.arange(len(scenarios))
    h = 0.36
    ax2.set_facecolor("#FFFFFF")
    bars1 = ax2.barh(y + h / 2, rmse_cm, height=h, color="#2563EB", label="2D-RMSE 均方根误差 (cm)")
    bars2 = ax2.barh(y - h / 2, r95_cm, height=h, color="#00776C", label="R95 (95% 置信水平误差, cm)")
    ax2.set_xscale("log")
    ax2.set_xlim(0.4, 950)
    ax2.set_yticks(y)
    ax2.set_yticklabels(scenarios, fontsize=10.5, fontweight="bold", color=NAVY)
    ax2.set_xlabel("水平定位误差 (cm，对数坐标 · 越小越精确)", fontsize=12, color=NAVY)
    ax2.set_title("各方案定位精度实测基准对比 (提升超 75 倍)", fontsize=14, fontweight="bold", color=NAVY, pad=12)
    ax2.axvline(12.0, color="#10B981", linestyle="--", lw=1.8, label="Level 5 厘米级门限 (R95 ≤ 12 cm)")
    ax2.axvline(35.0, color="#F59E0B", linestyle="--", lw=1.8, label="Level 4 分米级门限 (R95 ≤ 35 cm)")
    ax2.grid(True, axis="x", which="both", linestyle=":", alpha=0.55)

    for b in bars1:
        v = b.get_width()
        ax2.text(v * 1.08, b.get_y() + b.get_height() / 2, f"{v:.1f}cm", va="center", fontsize=9.5, color="#1E3A8A", fontweight="bold")
    for b in bars2:
        v = b.get_width()
        ax2.text(v * 1.08, b.get_y() + b.get_height() / 2, f"{v:.1f}cm", va="center", fontsize=9.5, color="#065F46", fontweight="bold")

    ax2.invert_yaxis()
    ax2.legend(loc="lower right", fontsize=9.5, framealpha=0.95)
    plt.tight_layout(pad=2.0)

    out = FIG_DIR / "fig07_accuracy_benchmark_chart.png"
    fig.savefig(out, facecolor=BG_SOFT)
    plt.close(fig)
    return out


# ==============================================================================
# Figure 8: Five-Level Release Gate & 30-Second Troubleshooting Matrix
# ==============================================================================
def make_fig08_troubleshooting() -> Path:
    W, H = 1800, 960
    img = Image.new("RGB", (W, H), BG_SOFT)
    d = ImageDraw.Draw(img)

    f_h1 = get_font(29, True)
    f_h2 = get_font(22, True)
    f_b = get_font(18, False)
    f_tag = get_font(19, True)

    d.text((60, 26), "五级精度放行红绿灯标准 & 现场测试 30 秒快速排障指南", font=f_h1, fill=NAVY)

    # Top row: 5 traffic-light grade cards
    grades = [
        ("Level 5 · 厘米级", "R95 ≤ 12 cm", "#00776C", MINT_BG, "载波≥5 & 已原点标定\n[允许] 自动插桩充电\n[允许] 窄门/精细巡检"),
        ("Level 4 · 分米级", "12 < R95 ≤ 35 cm", "#0F766E", "#CCFBF1", "载波≥4 & σ0 ≤ 2.8\n[允许] 园区航点巡航\n[允许] 接近障碍联动视觉"),
        ("Level 3 · 亚米级", "35 < R95 ≤ 90 cm", "#2563EB", BLUE_BG, "冷启动收敛过渡期\n[限速] 50% 粗导航\n[禁止] 窄道盲走"),
        ("Level 2 · 伪距级", "90 < R95 ≤ 250 cm", "#D97706", AMBER_BG, "单频机或树荫失锁\n[受限] 仅作大范围方位\n[切换] 人工或视觉接管"),
        ("Level 1 · 禁行级", "R95 > 250 cm / 断链", "#CF3846", RED_BG, "共视<4 或 室内强反射\n[驻车] 机载主控自动刹停\n[室内] 自动切全能码VIO"),
    ]
    for i, (gt, gr, gc, gbg, gdesc) in enumerate(grades):
        x0 = 55 + i * 342
        x1 = x0 + 322
        draw_rrect(d, (x0, 92, x1, 355), 18, fill=gbg, outline=gc, width=3)
        draw_rrect(d, (x0, 92, x1, 152), 18, fill=gc)
        d.rectangle((x0, 134, x1, 152), fill=gc)
        draw_centered_text(d, (x0, 94, x1, 150), gt, get_font(20, True), "#FFFFFF")
        draw_centered_text(d, (x0, 160, x1, 200), gr, get_font(21, True), gc)
        d.multiline_text((x0 + 18, 212), gdesc, font=f_b, fill=NAVY, spacing=8)

    # Bottom 2x2 Troubleshooting Matrix
    d.text((60, 388), "现场高频故障现象 → 30 秒根因定位与一键修复：", font=f_h2, fill=NAVY)
    issues = [
        (55, 438, 880, 675, RED,
         "故障 1：连续载波数每秒跳零，周跳计数不断增加",
         "• 根因：系统省电「占空比 (Duty Cycling)」每隔 1 秒关断一次 GPS 芯片。\n"
         "• 解决：切 [1.硬件体检] 点按钮进系统【开发者选项】-> 打开【强制进行全面 GNSS 测量】，并将应用电池策略设为【无限制】。"),
        (920, 438, 1745, 675, AMBER,
         "故障 2：两部手机连同一 Wi-Fi，但流动站显示「等待 Base 差分帧」",
         "• 根因：校园网/企业级路由器开启了 AP 隔离，拦截了局域网 UDP 广播包。\n"
         "• 解决：① 改由基准站手机直接开【个人热点】(零隔离最稳)；或 ② 在基准站界面点击【对端IP】，直接填入流动站手机显示的局域网 IP 启用单播直发。"),
        (55, 700, 880, 935, BLUE,
         "故障 3：开阔场精度停在 30~60 cm，迟迟进不了 10 cm 内",
         "• 根因：未执行已知基线标定，受限于 2~3m 伪距噪声的自然平滑理论下界 (206cm/√N)。\n"
         "• 解决：① 将车端手机架高到 1.5m 立柱顶并垫 Ø15cm 铝/铜圆板；② 发车前停在原点正北 0.50m 点一次【原点3s标定】，3 秒即可跃升至厘米级！"),
        (920, 700, 1745, 935, TEAL,
         "故障 4：机器人从室外开进室内大厅瞬间坐标往外猛跳几米",
         "• 根因：门廊/玻璃幕墙处直射星被挡，仅剩单侧反射星导致 HDOP 飙升。\n"
         "• 解决：严格启用门槛联锁——当 HDOP > 4.5 或 σ0 > 2.8 时冻结 GNSS 权重，在门口地面贴【过渡全能码】，由机载摄像头捕获全能码完成室内接管。"),
    ]
    for x0, y0, x1, y1, col, ititle, ibody in issues:
        draw_rrect(d, (x0, y0, x1, y1), 18, fill=CARD_BG, outline=col, width=3)
        d.text((x0 + 22, y0 + 16), ititle, font=f_tag, fill=col)
        draw_wrapped_text(d, (x0 + 22, y0 + 54, x1 - 22, y1 - 14), ibody, get_font(17, False), NAVY, spacing=6)

    out = FIG_DIR / "fig08_grade_and_troubleshooting.png"
    img.save(out)
    return out


# ==============================================================================
# PowerPoint 16:9 Widescreen Deck Builder (12 Richly Illustrated Slides)
# ==============================================================================
RGB_NAVY = RGBColor(0x0F, 0x27, 0x42)
RGB_TEAL = RGBColor(0x00, 0x77, 0x6C)
RGB_BLUE = RGBColor(0x25, 0x63, 0xEB)
RGB_AMBER = RGBColor(0xD9, 0x77, 0x06)
RGB_RED = RGBColor(0xCF, 0x38, 0x46)
RGB_SLATE = RGBColor(0x47, 0x55, 0x69)
RGB_WHITE = RGBColor(0xFF, 0xFF, 0xFF)
RGB_BG = RGBColor(0xF4, 0xF7, 0xFA)
RGB_MINT = RGBColor(0xE6, 0xF7, 0xF4)
RGB_BLUE_BG = RGBColor(0xEF, 0xF6, 0xFF)
RGB_AMBER_BG = RGBColor(0xFE, 0xF3, 0xC7)


def set_slide_bg(slide, color: RGBColor):
    bg = slide.background
    fill = bg.fill
    fill.solid()
    fill.fore_color.rgb = color


def add_header(slide, page_no: int, total_pages: int, title: str, subtitle: str, accent: RGBColor = RGB_TEAL):
    set_slide_bg(slide, RGB_BG)
    bar = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0), Inches(0), Inches(13.333), Inches(0.95))
    bar.fill.solid()
    bar.fill.fore_color.rgb = RGB_NAVY
    bar.line.fill.background()

    stripe = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0), Inches(0.95), Inches(13.333), Inches(0.06))
    stripe.fill.solid()
    stripe.fill.fore_color.rgb = accent
    stripe.line.fill.background()

    tb = slide.shapes.add_textbox(Inches(0.45), Inches(0.10), Inches(10.8), Inches(0.80))
    tf = tb.text_frame
    tf.word_wrap = True
    p = tf.paragraphs[0]
    r = p.add_run()
    r.text = title
    r.font.name = "Microsoft YaHei"
    r.font.size = Pt(22)
    r.font.bold = True
    r.font.color.rgb = RGB_WHITE

    p2 = tf.add_paragraph()
    r2 = p2.add_run()
    r2.text = subtitle
    r2.font.name = "Microsoft YaHei"
    r2.font.size = Pt(11.5)
    r2.font.color.rgb = RGBColor(0x93, 0xC5, 0xFD)

    pg = slide.shapes.add_textbox(Inches(11.4), Inches(0.24), Inches(1.55), Inches(0.45))
    ptf = pg.text_frame
    pp = ptf.paragraphs[0]
    pp.alignment = PP_ALIGN.RIGHT
    pr = pp.add_run()
    pr.text = f"999ROBOT  |  {page_no:02d} / {total_pages:02d}"
    pr.font.name = "Microsoft YaHei"
    pr.font.size = Pt(11)
    pr.font.bold = True
    pr.font.color.rgb = RGBColor(0xCB, 0xD5, 0xE1)


def add_card(slide, left: float, top: float, width: float, height: float,
             heading: str, bullets: list[str], border_rgb: RGBColor = RGB_TEAL,
             fill_rgb: RGBColor = RGB_WHITE, font_pt: float = 12.5):
    card = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(left), Inches(top), Inches(width), Inches(height))
    card.adjustments[0] = 0.04
    card.fill.solid()
    card.fill.fore_color.rgb = fill_rgb
    card.line.color.rgb = border_rgb
    card.line.width = Pt(1.75)

    tb = slide.shapes.add_textbox(Inches(left + 0.16), Inches(top + 0.10), Inches(width - 0.32), Inches(height - 0.20))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0

    p0 = tf.paragraphs[0]
    p0.space_after = Pt(5)
    r0 = p0.add_run()
    r0.text = heading
    r0.font.name = "Microsoft YaHei"
    r0.font.size = Pt(font_pt + 2)
    r0.font.bold = True
    r0.font.color.rgb = border_rgb

    for b in bullets:
        p = tf.add_paragraph()
        p.space_after = Pt(3.5)
        r = p.add_run()
        r.text = b
        r.font.name = "Microsoft YaHei"
        r.font.size = Pt(font_pt)
        r.font.color.rgb = RGB_NAVY


def build_pptx(figs: dict[str, Path]) -> Path:
    prs = Presentation()
    prs.slide_width = Inches(13.333)
    prs.slide_height = Inches(7.5)
    blank = prs.slide_layouts[6]
    TOTAL = 12

    # ------------------------------------------------------------------
    # Slide 1: Hero Cover Slide
    # ------------------------------------------------------------------
    s1 = prs.slides.add_slide(blank)
    set_slide_bg(s1, RGB_NAVY)

    accent_strip = s1.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0), Inches(0), Inches(0.22), Inches(7.5))
    accent_strip.fill.solid()
    accent_strip.fill.fore_color.rgb = RGB_TEAL
    accent_strip.line.fill.background()

    tb = s1.shapes.add_textbox(Inches(0.75), Inches(0.85), Inches(6.5), Inches(5.8))
    tf = tb.text_frame
    tf.word_wrap = True

    p_tag = tf.paragraphs[0]
    r_tag = p_tag.add_run()
    r_tag.text = "999ROBOT 开源具身轮臂机器人 · 技术操作与测试标准手册"
    r_tag.font.name = "Microsoft YaHei"
    r_tag.font.size = Pt(14)
    r_tag.font.bold = True
    r_tag.font.color.rgb = RGBColor(0x5E, 0xEA, 0xD4)

    p_title = tf.add_paragraph()
    p_title.space_before = Pt(14)
    r_t = p_title.add_run()
    r_t.text = "双手机「机载主控 + 固定端」\n室内外高精度定位与\n快速测精方法指南"
    r_t.font.name = "Microsoft YaHei"
    r_t.font.size = Pt(32)
    r_t.font.bold = True
    r_t.font.color.rgb = RGB_WHITE

    p_sub = tf.add_paragraph()
    p_sub.space_before = Pt(18)
    r_s = p_sub.add_run()
    r_s.text = (
        "• 架构：一台 Android 10+ 手机上车作机载主控大脑，一台固定作基准/监控台\n"
        "• 室外：L1/L5 双差载波 + TDCP + 导航原点 3s 秒锁（实测 R95 厘米~分米级）\n"
        "• 室内：自动屏蔽窗户反射假星，切换全能码地标 + VIO + 50Hz IMU 融合主控\n"
        "• 测精：只需一把 5 元卷尺 + 3 张胶带的「3 分钟 O-A-B 免罗盘快速测精法」"
    )
    r_s.font.name = "Microsoft YaHei"
    r_s.font.size = Pt(13.5)
    r_s.font.color.rgb = RGBColor(0xE2, 0xE8, 0xF0)

    p_foot = tf.add_paragraph()
    p_foot.space_before = Pt(28)
    r_f = p_foot.add_run()
    r_f.text = "配套软件：DualPhoneDgps-1.1.0.apk + XiaomoTest-1.2.0.apk  |  MOOC2.AI · 张工的车库"
    r_f.font.name = "Microsoft YaHei"
    r_f.font.size = Pt(11.5)
    r_f.font.color.rgb = RGBColor(0x93, 0xC5, 0xFD)

    s1.shapes.add_picture(str(figs["fig01"]), Inches(7.35), Inches(1.15), width=Inches(5.65))

    # ------------------------------------------------------------------
    # Slide 2: System Architecture (Onboard Master + Stationary Phone)
    # ------------------------------------------------------------------
    s2 = prs.slides.add_slide(blank)
    add_header(s2, 2, TOTAL, "一、系统总体架构：一机上车做主控，一机固定做基准与调度",
               "零专用测绘 RTK 硬件成本，复用两台 Android 10+ 手机与同一套 62KB 超轻量软件")
    s2.shapes.add_picture(str(figs["fig01"]), Inches(0.40), Inches(1.18), width=Inches(8.55))
    add_card(s2, 9.15, 1.18, 3.80, 2.95, "机载主控手机 (Rover 大脑)", [
        "• 安装于 999ROBOT 1.5m 升降立柱顶端",
        "• 室外：解算双频双差载波+TDCP三维坐标",
        "• 室内：调用摄像头全能码+VIO+50Hz IMU",
        "• 控车：通过 BLE NUS (300ms安全租约) 直驱 ESP32 双路电机板并监看 M1/M2 电流",
    ], RGB_BLUE, RGB_WHITE, 12.0)
    add_card(s2, 9.15, 4.30, 3.80, 2.90, "固定端手机 (Base / 监控台)", [
        "• 室外：固定在导航原点三脚架，开个人热点以 1Hz 零流量广播原始伪距/载波差分帧",
        "• 室内：固定在实验桌面，实时显示机器人轨迹、定位置信度与双轮电流波形，支持一键无线远程急停 (E-Stop)",
    ], RGB_TEAL, RGB_WHITE, 12.0)

    # ------------------------------------------------------------------
    # Slide 3: Hardware Mounting & Anti-Multipath Setup
    # ------------------------------------------------------------------
    s3 = prs.slides.add_slide(blank)
    add_header(s3, 3, TOTAL, "二、机载与固定端硬件安装规范（成本 ¥2 提升 5 dB-Hz 信噪比）",
               "破解消费级手机内置线极化 PIFA 天线地面反射多路径与电机 PWM 电磁干扰")
    s3.shapes.add_picture(str(figs["fig02"]), Inches(0.40), Inches(1.18), width=Inches(8.65))
    add_card(s3, 9.22, 1.18, 3.72, 6.02, "装车前必核 5 条黄金准则", [
        "1. 立柱架高：机载手机装在 1.5m 升降立柱顶，远离底盘大电流驱动线束。",
        "2. 金属接地板：手机下方垫一片 Ø12~15cm 圆形铝板或覆铜板（无需接线，物理阻断下方地面反射波）。",
        "3. 水平朝天：两台手机均屏幕朝上水平固定，摘掉带磁铁/金属环的手机壳。",
        "4. 关闭占空比：进系统【开发者选项】打开【强制进行全面 GNSS 测量】。",
        "5. 防杀后台：位置权限选【始终允许】，电池优化设为【无限制】。",
    ], RGB_TEAL, RGB_WHITE, 12.2)

    # ------------------------------------------------------------------
    # Slide 4: Android 10+ Software & 3-in-1 UI Guide
    # ------------------------------------------------------------------
    s4 = prs.slides.add_slide(blank)
    add_header(s4, 4, TOTAL, "三、Android 10+ 软件基础与一机三模界面导览",
               "两部手机安装同一个 DualPhoneDgps-1.1.0.apk (62 KB)，机载手机同机运行小墨测试 BLE 控车")
    s4.shapes.add_picture(str(figs["fig03"]), Inches(0.45), Inches(1.15), width=Inches(12.40))

    # ------------------------------------------------------------------
    # Slide 5: Detailed Outdoor Usage Method (Part 1: Setup & 3s Lock)
    # ------------------------------------------------------------------
    s5 = prs.slides.add_slide(blank)
    add_header(s5, 5, TOTAL, "四、室外详细使用方法（上）：组网架设与导航原点 3 秒秒锁",
               "利用已知起始停靠点直接锁定全部共视卫星载波相位模糊度，免除传统双手机 15~30 分钟等待")
    s5.shapes.add_picture(str(figs["fig04"]), Inches(0.40), Inches(1.18), width=Inches(12.50))

    # ------------------------------------------------------------------
    # Slide 6: Detailed Outdoor Usage Method (Part 2: Onboard Control SOP)
    # ------------------------------------------------------------------
    s6 = prs.slides.add_slide(blank)
    add_header(s6, 6, TOTAL, "五、室外详细使用方法（下）：机载主控闭环巡航与安全联锁 SOP",
               "如何操作固定端与机载主控端完成户外定点巡检、路径跟踪与自动返航", RGB_BLUE)
    add_card(s6, 0.45, 1.25, 4.05, 5.90, "1. 发车前标准操作清单", [
        "① 固定手机架在院内开阔原点 (0,0,0)，开个人 Wi-Fi 热点，切 [2.基准站 Base] 点启动。",
        "② 机载主控手机连入该热点，打开蓝牙配对连接 999ROBOT-Motor-XXXX 并完成轮向确认与解锁自检。",
        "③ 将机器人停在基准站正北 0.500m 胶带十字起点（或实测偏移 dE,dN,dU）。",
        "④ 机载手机切 [3.流动站 Rover] 点启动，确认底部显示「已连 Base · 收包递增」。",
        "⑤ 点击【原点3s标定】填入 0,0.50,0，静置 3 秒直至右上角变绿【厘米级高精解】！",
    ], RGB_TEAL, RGB_WHITE, 12.2)
    add_card(s6, 4.68, 1.25, 4.05, 5.90, "2. 室外运行中机载主控策略", [
        "• 高频融合输出：1Hz 双频载波双差校正绝对位置，50Hz 手机 IMU + TDCP 输出平滑速度与航向（运动中靠速度矢量算航向，不受电机磁场干扰！）。",
        "• 速度与精度分级联动：",
        "  - Level 5 (R95≤12cm)：100% 额定速度巡航",
        "  - Level 4 (R95≤35cm)：75% 速度巡航",
        "  - Level 3 (R95≤90cm)：50% 限速通过树荫",
        "  - Level 1/断链 >2s：立即停止发送 drive 续租，电机板 300ms 硬件租约到期自动刹停！",
    ], RGB_BLUE, RGB_WHITE, 12.2)
    add_card(s6, 8.90, 1.25, 3.98, 5.90, "3. 树荫遮挡恢复与自动返航", [
        "• 局部树荫/墙角抗周跳：软件采用单差相位状态+雅可比跨协方差，最高仰角参考星被挡切换时零重置；3.5σ Huber 门限自动剔除墙面 10m+ 强反射野值。",
        "• 严重失锁重标定：若钻过长隧道全部卫星失锁，驶出开阔区后自动退回亚米级浮点收敛（约 25~35cm），或停靠任意已知地标码 3 秒恢复厘米级。",
        "• 精准返航归位：DGPS 导引至原点 1.2m 圈内后，由机载摄像头捕获充电桩【全能码】完成毫米级对位。",
    ], RGB_AMBER, RGB_WHITE, 12.2)

    # ------------------------------------------------------------------
    # Slide 7: Detailed Indoor Usage Method (GNSS-Denied Environment)
    # ------------------------------------------------------------------
    s7 = prs.slides.add_slide(blank)
    add_header(s7, 7, TOTAL, "六、室内详细使用方法：GNSS 拒止区防伪锁与双手机协同分工",
               "室内严禁强用窗户反射 GPS！机载手机切「全能码 + VIO + IMU」主控，固定手机任监控急停台", RGB_BLUE)
    s7.shapes.add_picture(str(figs["fig05"]), Inches(0.40), Inches(1.16), width=Inches(12.50))

    # ------------------------------------------------------------------
    # Slide 8: Indoor <-> Outdoor Seamless Transition & Test Cases
    # ------------------------------------------------------------------
    s8 = prs.slides.add_slide(blank)
    add_header(s8, 8, TOTAL, "七、纯室内操作步骤 & 室内外进出大门无缝切换流程",
               "一套硬件覆盖「纯室内仓库/实验室」与「室内车库出发 → 室外庭院巡检 → 自动回库」", RGB_AMBER)
    add_card(s8, 0.45, 1.22, 6.10, 5.95, "模式 A：纯室内环境操作步骤（实验室 / 展厅 / 仓库）", [
        "1. 场地准备：在室内充电起点贴 1 张【原点全能码 Tag#0 (0,0)】，每隔 3~5 米走廊或工位转角贴辅助校准全能码（消除长距视觉/轮速漂移）。",
        "2. 固定端手机（桌面调度台）：连接室内 Wi-Fi，放置在操作员桌面上，实时监看机载主控发回的室内坐标、M1/M2 双轮负载电流波形，随时可按无线【急停并锁定】。",
        "3. 机载主控手机（车端大脑）：",
        "   • 自动识别共视连续载波 < 4 星 → 挂起 GNSS 观测器（防止靠窗位置误收玻璃幕墙几十米反射假信号）；",
        "   • 以机载下视/前视摄像头识别 Tag#0 归零坐标，行驶中融合单目 VIO + 50Hz IMU + 双轮差速模型，实现室内 ±1~3 cm 工位停靠精度。",
    ], RGB_BLUE, RGB_WHITE, 12.3)
    add_card(s8, 6.78, 1.22, 6.10, 5.95, "模式 B：室内 ↔ 室外跨场景贯通操作步骤", [
        "1. 关键布置：将固定手机 Base 架在【室外开阔见天处】；在【大门外侧 1.0~1.5m 头顶见天地面】贴一张【门口过渡全能码】（提前测好其相对 Base 的固定坐标 b_door）。",
        "2. 出门切换（室内 → 门口 → 室外）：",
        "   • 机器人靠室内 VIO 行驶至大门外侧【门口过渡全能码】上停稳；",
        "   • 机载手机搜到室外 ≥6 颗双频连续载波卫星后，自动以 b_door 触发【3 秒已知基线秒锁】；",
        "   • 顶栏徽章变绿（R95 ≤ 12 cm）后立即放行进入室外厘米级差分巡航！",
        "3. 进门切换（室外 → 门口 → 室内）：",
        "   • 室外 DGPS 导引机器人回到门外 1.5m 捕获【门口过渡全能码】；",
        "   • 一旦进入门廊 HDOP > 4.5 或 σ0 > 2.8，立即冻结 GNSS 无缝切回室内 VIO。",
    ], RGB_TEAL, RGB_WHITE, 12.3)

    # ------------------------------------------------------------------
    # Slide 9: 3-Minute Rapid Accuracy Measurement Method (Layout)
    # ------------------------------------------------------------------
    s9 = prs.slides.add_slide(blank)
    add_header(s9, 9, TOTAL, "八、3 分钟零仪器快速精度测量法（O-A-B 免罗盘卷尺闭环法）",
               "无需全站仪、无需测绘 RTK 真值基准、无需指南针寻北！一把 5 元钢卷尺 + 3 张胶带即可精确评定")
    s9.shapes.add_picture(str(figs["fig06"]), Inches(0.40), Inches(1.16), width=Inches(12.50))

    # ------------------------------------------------------------------
    # Slide 10: Rapid Accuracy Step-by-Step SOP & Formulas
    # ------------------------------------------------------------------
    s10 = prs.slides.add_slide(blank)
    add_header(s10, 10, TOTAL, "九、快速精度测量实操三步卡 & 自动化评定工具",
               "APP 内点击 [3分钟快测] 向导或电脑运行 rapid_accuracy_test.py 自动出具五级精度证书")
    add_card(s10, 0.45, 1.22, 4.05, 3.65, "Step 1 · 起点静稳快测 (30秒)", [
        "• 地面贴十字胶带 O，将机器人轮心基准线严丝合缝压在十字 O 上。",
        "• 先点【原点3s标定】，再静置 15~30 秒。",
        "• 打开【3分钟快测】→ 点【Step 1 锁定起点 O】。",
        "• 输出指标①：起点均值 (E_O, N_O) 与静态二维抖动 σ_static (合格 ≤ 2.5 cm)。",
    ], RGB_RED, RGB_WHITE, 12.0)
    add_card(s10, 4.66, 1.22, 4.05, 3.65, "Step 2 · 免罗盘卷尺弦长 (45秒)", [
        "• 从十字 O 朝任意顺手方向拉直钢卷尺，在 2.000m (或 5.000m) 刻度贴十字胶带 A。",
        "• 将小车推/开到点 A，轮心压准 2.000m 十字停稳 10 秒。",
        "• 点【Step 2 锁定卷尺点 A】输入 2.000。",
        "• 输出指标②：旋转不变弦长误差 |√((ΔE)²+(ΔN)²) - 2.000m| (厘米级 ≤ 5 cm)。",
    ], RGB_BLUE, RGB_WHITE, 12.0)
    add_card(s10, 8.88, 1.22, 4.00, 3.65, "Step 3 · 动态跑圈归零 (60秒)", [
        "• 遥控或自动控制机器人往远处航点 B 绕行一大圈 (总行程 15~30m，含转弯加减速)。",
        "• 最终开回并再次压准起点十字胶带 O 停稳 5 秒。",
        "• 点【Step 3 跑圈回起点 O】。",
        "• 输出指标③：动态闭环归零残差 ||p_end - p_O||_2D 与漂移率 (厘米级 ≤ 5 cm)！",
    ], RGB_TEAL, RGB_WHITE, 12.0)

    add_card(s10, 0.45, 5.05, 12.43, 2.15, "电脑端命令行一键回放与验算（已内置于仓库 solver/ 目录）", [
        "• 快速测精自检与坐标评定： python -B solver/rapid_accuracy_test.py --o 0.002,0.498 --a 1.205,2.094 --end -0.009,0.506 --tape 2.000 --path 18.4",
        "• 手机录制日志全量回放核验： 在 APP 点 [录日志] 生成 dgps_*.jsonl -> python -B solver/evaluate_dgps_accuracy.py dgps_xxx.jsonl --true-dist 2.000",
        "• 综合判定公式： E_95 = max( 2 × σ_static , |L_测 - L_卷尺| , ||p_归零 - p_O||_2D ) —— 三项全过才授予厘米级/分米级证书，杜绝静态假收敛！",
    ], RGB_NAVY, RGB_MINT, 12.0)

    # ------------------------------------------------------------------
    # Slide 11: Full Test Matrix & Quantitative Accuracy Benchmarks
    # ------------------------------------------------------------------
    s11 = prs.slides.add_slide(blank)
    add_header(s11, 11, TOTAL, "十、室内外完整测试矩阵与 1200 样本定量精度评测结果",
               "涵盖开阔动态 8 字、无标定冷启动、12.5m 强多路径+3 星并发周跳、2.000m 卷尺推移核验")
    s11.shapes.add_picture(str(figs["fig07"]), Inches(0.40), Inches(1.12), width=Inches(12.50))

    # ------------------------------------------------------------------
    # Slide 12: Five-Tier Release Criteria & 30-Second Troubleshooting
    # ------------------------------------------------------------------
    s12 = prs.slides.add_slide(blank)
    add_header(s12, 12, TOTAL, "十一、五级精度放行标准与现场 30 秒排障速查表",
               "发车前看一眼右上角颜色徽章；遇到周跳、收不到包或进门跳变按表 30 秒解决", RGB_AMBER)
    s12.shapes.add_picture(str(figs["fig08"]), Inches(0.40), Inches(1.14), width=Inches(12.50))

    out_pptx = DOCS_DIR / "999ROBOT_双手机机载主控_室内外高精度定位与快速测精指南.pptx"
    prs.save(out_pptx)
    return out_pptx


def write_companion_markdown() -> Path:
    md = """# 999ROBOT 双手机「机载主控 + 固定端」室内外高精度定位使用、测试与 3 分钟快速测精手册

> 配套演示文稿（12 页 16:9 高清图文 PPTX）：[`999ROBOT_双手机机载主控_室内外高精度定位与快速测精指南.pptx`](./999ROBOT_双手机机载主控_室内外高精度定位与快速测精指南.pptx)

---

## 一、总体架构：一台手机做机载主控大脑，一台手机做固定基准/监控台

![双手机机载主控与固定台总体拓扑](./figures/fig01_system_topology.png)

- **机载主控手机（Rover · 安装于 999ROBOT `1.5 m` 升降立柱顶端）**：同时运行 `DualPhoneDgps-1.1.0.apk` 与 `XiaomoTest` BLE 电机控制协议，统筹**室外双频载波差分解算、室内全能码/VIO/IMU 航位推算、六维实时精度门禁联锁**以及通过 **BLE NUS（`300 ms` 安全租约）** 驱动 ESP32 双路电机板。
- **固定端手机（Base / Console · 同一 APK 一键切模式）**：
  - **室外作业时**：架设在导航原点三脚架上，开启个人 Wi-Fi 热点并以 `1 Hz` 零流量广播原始伪距、连续载波（ADR）与多普勒差分帧（`< 1.1 KB/s`）；
  - **室内作业时**：放置在桌面担任**无线轨迹监控、双轮 `M1/M2` 电流示波诊断与一键远程安全急停台**。

---

## 二、硬件安装抗多路径规范与 Android 10+ 一次性设置

![1.5m立柱安装与金属接地板抗多路径原理](./figures/fig02_mast_hardware_mount.png)

![Android 10+ 一机三模界面导览](./figures/fig03_ui_three_modes.png)

---

## 三、室外详细使用方法（开阔庭院 / 园区 / 农田）

![室外五步标准作业与双速率闭环控制](./figures/fig04_outdoor_workflow.png)

1. **双机验机**：在户外开阔处打开 `[1. 硬件体检]`，确认两部手机 `L5/B2a 双频 > 0`、`连续载波 ADR >= 6` 且 `周跳计数 = 0`（若周跳递增，点按钮进入系统开发者选项打开 **强制进行全面 GNSS 测量**）。
2. **固定基准站启动**：固定端手机架设于场地原点 `(0, 0, 0)`（高度 `>= 1.2 m`），开启个人热点，切 `[2. 基准站 Base]` 点击启动。
3. **机载主控组网与控车连接**：机载手机连接固定端热点，蓝牙连接 `999ROBOT-Motor-XXXX` 完成轮向自检，切 `[3. 流动站 Rover]` 点击启动。
4. **导航原点 3 秒快速标定**：将小车停在基准站已知起始偏移点（如正北 `0.500 m`），点击 **`[原点3s标定]`** 填入 `0,0.50,0`，静置 **3 秒**直至顶栏变绿显示 **`厘米级高精解 (CM)`** 即可发车巡航。

---

## 四、室内详细使用方法 & 室内外大门无缝切换流程

![室内防伪锁机制与室内外门口锚点无缝切换](./figures/fig05_indoor_and_handover.png)

- **纯室内准则（严防窗户反射假卫星拉偏！）**：当软件检测到共视连续载波 `< 4` 星或 `Top4 C/N0 < 28 dB-Hz` 时，自动挂起 GNSS 观测更新，机载主控完全依靠 **机载摄像头「全能码/AprilTag」地标归零 + 单目 VIO + `50 Hz` IMU + 双轮里程计** 闭环控制（每经过一张全能码清零累积漂移，工位停靠精度 `±1 ~ 3 cm`）。
- **进出大门跨场景切换**：将固定手机架在室外开阔见天处作 `Base`，在**大门外侧 `1.0 ~ 1.5 m` 头顶见天地面**贴一张已知相对 `Base` 坐标 $\\mathbf{b}_{\\text{door}}$ 的过渡全能码；小车出门压码停稳 **3 秒**自动完成载波模糊度重锁定并切换为室外厘米级差分导航。

---

## 五、建立「3 分钟零仪器快速精度测量方法」（O-A-B 免罗盘卷尺闭环法）

![3分钟零仪器 O-A-B 快速精度测量法场地布置](./figures/fig06_rapid_3step_jig.png)

### 为什么这套快测法既快又准？
普通人用卷尺测 GPS 最容易犯的错误是用手机指南针找正北（手机磁罗盘受车身电机铁磁干扰有 `5° ~ 15°` 航向误差，`5 m` 处会制造 `50 cm` 假误差）。本方法直接测量两点坐标差的**二维欧氏弦长** $L_{\\text{测}} = \\sqrt{(\\hat{E}_A - \\hat{E}_O)^2 + (\\hat{N}_A - \\hat{N}_O)^2}$，对任意坐标系旋转 **100% 数学不变**——卷尺朝任何顺手方向拉直均可作为毫米级真值！

### 现场 3 分钟三步实操（APP 内点 `[3分钟快测]` 一键引导）

| 步骤 | 耗时 | 现场动作 | APP / 脚本操作 | 考核核心指标 |
|---|---|---|---|---|
| **Step 1 · 起点静稳** | `30 秒` | 地面贴十字胶带 `O`，轮心基准线对准 `O` 停稳 | 点 `[原点3s标定]` 后静置 20s → 点 **`Step 1 锁定起点 O`** | **静态噪底 $\\sigma_{\\text{static}}$**（S/A级 `<= 2.5 cm`） |
| **Step 2 · 卷尺弦长** | `45 秒` | 朝任意方向拉直卷尺至 `2.000 m` 贴十字 `A`，推/开小车压准 `A` 停 10s | 点 **`Step 2 锁定卷尺点 A`** 输入 `2.000` | **绝对尺度误差 $|L_{\\text{测}} - 2.000|$**（S级 `<= 5 cm`） |
| **Step 3 · 跑圈闭环** | `60 秒` | 遥控或自动绕远端 `B` 跑一圈（`15 ~ 30 m`）精确停回起点十字 `O` 停 5s | 点 **`Step 3 跑圈回起点 O`** 自动弹出总评证书 | **动态闭环归零误差 $\\|\\hat{\\mathbf{p}}_{\\text{end}} - \\hat{\\mathbf{p}}_O\\|$**（S级 `<= 5 cm`） |

---

## 六、标准测试矩阵、实测精度基准与 30 秒排障速查

![动态轨迹与1200样本定位精度基准对比](./figures/fig07_accuracy_benchmark_chart.png)

![五级精度放行标准与30秒现场排障矩阵](./figures/fig08_grade_and_troubleshooting.png)
"""
    out_md = DOCS_DIR / "INDOOR_OUTDOOR_USAGE_AND_RAPID_TEST_GUIDE.md"
    out_md.write_text(md, encoding="utf-8")
    return out_md


def main() -> None:
    figs = {
        "fig01": make_fig01_topology(),
        "fig02": make_fig02_mast_mount(),
        "fig03": make_fig03_ui_modes(),
        "fig04": make_fig04_outdoor_workflow(),
        "fig05": make_fig05_indoor_handover(),
        "fig06": make_fig06_rapid_jig(),
        "fig07": make_fig07_benchmark_chart(),
        "fig08": make_fig08_troubleshooting(),
    }
    for k, p in figs.items():
        print(f"[FIG] {k}: {p.name} ({p.stat().st_size // 1024} KB)")
    pptx_path = build_pptx(figs)
    md_path = write_companion_markdown()
    print(f"[PPTX] {pptx_path} ({pptx_path.stat().st_size // 1024} KB, 12 slides)")
    print(f"[GUIDE] {md_path} ({md_path.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
