"""Render an explicit craft-annotated overlay PNG alongside the clean orthographic front view.

Uses PySide6 (bundled with FreeCAD) so zero extra Python dependencies are required.
Draws:
  - Bottom-plate EMC zone color strips & explicit port nameplates (with external device groups)
  - Device tag callouts & cable/layer labels (L1 Power, L2 Control, L3 Front Cables)
  - Craftsmanship audit summary badge (panel zoning, zero shadow, co-planarity, zero weaving)
"""

import json
import sys
from pathlib import Path

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QGuiApplication,
    QImage,
    QPainter,
    QPen,
    QPolygonF,
)

ZONE_COLORS = {
    "E1_POWER": QColor(214, 48, 49),       # Red: AC strong power
    "E1_MOTOR": QColor(225, 112, 85),      # Warm orange: motor power
    "E2_CONTROL": QColor(230, 159, 0),     # Amber: DC 24V control
    "E3_COMM": QColor(9, 132, 227),        # Blue: Ethernet / host PC
    "E3_SENSITIVE": QColor(108, 92, 231),  # Purple: encoder / sensitive signal
    "MULTI_CABLE": QColor(45, 52, 54),     # Dark slate: multi-cable entry
}

ZONE_LABELS = {
    "E1_POWER": "E1 强电",
    "E1_MOTOR": "E1 动力",
    "E2_CONTROL": "E2 控制",
    "E3_COMM": "E3 通信",
    "E3_SENSITIVE": "E3 弱电",
    "MULTI_CABLE": "多缆穿板",
}


def render_craft_overlay(
    clean_png,
    output_png,
    *,
    camera_meta,
    panel_ports,
    devices=None,
    cables=None,
    craft_audit=None,
    title="电控柜工艺分层与显式标识审查图",
):
    """Overlay explicit craft labels onto an orthographic front PNG with exact world->pixel mapping.

    camera_meta: {"mid_y": float, "view_height": float} matching FreeCAD OrthographicCamera at X=0.
    """
    app = QGuiApplication.instance() or QGuiApplication(sys.argv[:1])
    src = QImage(str(clean_png))
    if src.isNull():
        raise FileNotFoundError(f"Cannot load source image: {clean_png}")

    # Add header & footer margins around the 1900x1900 clean front view for crisp unobstructed labels
    pad_top, pad_bot, pad_side = 110, 210, 80
    w_src, h_src = src.width(), src.height()
    canvas = QImage(w_src + 2 * pad_side, h_src + pad_top + pad_bot, QImage.Format_ARGB32)
    canvas.fill(QColor(250, 251, 252))

    p = QPainter(canvas)
    p.setRenderHints(QPainter.Antialiasing | QPainter.TextAntialiasing | QPainter.SmoothPixmapTransform)

    # Paste clean render
    p.drawImage(pad_side, pad_top, src)

    # Exact world (x, y) -> canvas (px, py) mapping for FreeCAD square orthographic camera at (0, mid_y)
    mid_y = float(camera_meta["mid_y"])
    vh = float(camera_meta["view_height"])
    scale = h_src / vh

    def w2p(wx, wy):
        px = pad_side + w_src * 0.5 + wx * scale
        py = pad_top + h_src * 0.5 - (wy - mid_y) * scale
        return QPointF(px, py)

    # 1. Header bar: title + Z-layer legend + audit status badge
    p.fillRect(0, 0, canvas.width(), pad_top - 8, QColor(30, 39, 46))
    font_title = QFont("PingFang SC", 24, QFont.Bold)
    p.setFont(font_title)
    p.setPen(QColor(255, 255, 255))
    p.drawText(QRectF(28, 12, 1100, 44), Qt.AlignLeft | Qt.AlignVCenter, title)

    # Layer legend pills in header
    font_sub = QFont("PingFang SC", 13, QFont.Medium)
    p.setFont(font_sub)
    legend_items = [
        (QColor(214, 48, 49), "L1 底层 · PE / AC强电（先布锁底·齐平幕墙）"),
        (QColor(230, 159, 0), "L2 中层 · DC 24V / 控制散线"),
        (QColor(9, 132, 227), "L3 外层 · 成品排线 / 网线 / 护套整缆"),
    ]
    lx = 28.0
    for col, txt in legend_items:
        p.setBrush(QBrush(col))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(QRectF(lx, 64, 16, 16), 3, 3)
        p.setPen(QColor(223, 230, 233))
        p.drawText(QRectF(lx + 24, 58, 390, 28), Qt.AlignLeft | Qt.AlignVCenter, txt)
        lx += 405.0

    # Craft audit status badge on top-right
    if craft_audit:
        ok = craft_audit.get("status") == "PASS"
        badge_col = QColor(0, 184, 148) if ok else QColor(214, 48, 49)
        checks = craft_audit.get("checks", {})
        n_pass = sum(1 for c in checks.values() if c.get("status") == "PASS")
        badge_txt = f"工艺审计 {'通过' if ok else '待整改'} ({n_pass}/{len(checks)})"
        bx = canvas.width() - 340
        p.setBrush(QBrush(badge_col))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(QRectF(bx, 20, 310, 56), 10, 10)
        p.setFont(QFont("PingFang SC", 18, QFont.Bold))
        p.setPen(QColor(255, 255, 255))
        p.drawText(QRectF(bx, 20, 310, 56), Qt.AlignCenter, badge_txt)

    # 2. Device tags (clean, non-overlapping translucent dark pill sized to each device)
    if devices:
        for tag, (x0, y0, x1, y1) in sorted(devices.items()):
            cx = (x0 + x1) * 0.5
            cy = y1 - 9.0
            pt = w2p(cx, cy)
            w_mm = x1 - x0
            pill_w = min(64.0, max(38.0, w_mm * scale * 0.88))
            p.setFont(QFont("PingFang SC", 10 if pill_w < 50 else 12, QFont.Bold))
            rect = QRectF(pt.x() - pill_w * 0.5, pt.y() - 11, pill_w, 22)
            p.setBrush(QBrush(QColor(30, 39, 46, 200)))
            p.setPen(QPen(QColor(255, 255, 255, 215), 1.2))
            p.drawRoundedRect(rect, 5, 5)
            p.setPen(QColor(255, 255, 255))
            p.drawText(rect, Qt.AlignCenter, tag)

    # 3. Cable explicit callouts (e.g. C06, C07-C09, C02, C03, C04, C01)
    if cables:
        p.setFont(QFont("PingFang SC", 12, QFont.Bold))
        for item in cables:
            ax, ay = item["anchor_xy"]
            tx, ty = item["label_xy"]
            pa = w2p(ax, ay)
            pt = w2p(tx, ty)
            col = ZONE_COLORS.get(item.get("zone", "E3_COMM"), QColor(45, 52, 54))
            p.setPen(QPen(col, 2.2))
            p.drawLine(pa, pt)
            p.setBrush(QBrush(col))
            p.drawEllipse(pa, 4.5, 4.5)
            txt = item["text"]
            bw = max(110, len(txt) * 12 + 24)
            rect = QRectF(pt.x() - bw * 0.5, pt.y() - 15, bw, 30)
            p.setBrush(QBrush(QColor(255, 255, 255, 238)))
            p.setPen(QPen(col, 2.0))
            p.drawRoundedRect(rect, 6, 6)
            p.setPen(QColor(30, 39, 46))
            p.drawText(rect, Qt.AlignCenter, txt)

    # 4. Bottom-plate explicit zone bands, external-device group brackets, and port nameplates
    if panel_ports:
        bottom_y = float(camera_meta.get("bottom_wall_y", -370.0))
        band_y_px = pad_top + h_src + 16
        sorted_ports = sorted(panel_ports.items(), key=lambda kv: kv[1]["x"])

        # Highlight contiguous field_device_group brackets (e.g. MINI_PC)
        groups = {}
        for pname, info in sorted_ports:
            fg = info.get("field_device_group")
            if fg:
                groups.setdefault(fg, []).append((pname, info))
        for fg, members in groups.items():
            lo_x = min(m[1].get("x_min", m[1]["x"] - 10) for m in members)
            hi_x = max(m[1].get("x_max", m[1]["x"] + 10) for m in members)
            p_lo = w2p(lo_x, bottom_y)
            p_hi = w2p(hi_x, bottom_y)
            brect = QRectF(p_lo.x() - 4, band_y_px + 104, (p_hi.x() - p_lo.x()) + 8, 36)
            p.setBrush(QBrush(QColor(9, 132, 227, 32)))
            p.setPen(QPen(QColor(9, 132, 227), 2.2, Qt.DashLine))
            p.drawRoundedRect(brect, 6, 6)
            p.setFont(QFont("PingFang SC", 13, QFont.Bold))
            p.setPen(QColor(9, 132, 227))
            p.drawText(brect, Qt.AlignCenter, f"外部同端成组 · {fg}")

        # Draw each bulkhead port color bar + callout leader + crisp nameplate
        # Stagger label Y slightly if adjacent centers are close in pixels
        prev_label_right = -1e9
        row_idx = 0
        for pname, info in sorted_ports:
            cx = float(info["x"])
            lo_x = float(info.get("x_min", cx - info.get("width_mm", 20.0) / 2.0))
            hi_x = float(info.get("x_max", cx + info.get("width_mm", 20.0) / 2.0))
            zdom = info.get("zone_domain", "E2_CONTROL")
            col = ZONE_COLORS.get(zdom, QColor(99, 110, 114))

            p_lo = w2p(lo_x, bottom_y)
            p_hi = w2p(hi_x, bottom_y)
            p_c = w2p(cx, bottom_y)

            # Domain strip right beneath the cabinet bottom
            p.setBrush(QBrush(col))
            p.setPen(Qt.NoPen)
            p.drawRoundedRect(QRectF(p_lo.x() + 1, band_y_px, max(8.0, p_hi.x() - p_lo.x() - 2), 10), 3, 3)

            # Nameplate box (auto-stagger two rows so text NEVER overlaps)
            card_w = 132.0
            card_h = 40.0
            card_x = p_c.x() - card_w * 0.5
            if card_x < prev_label_right + 6:
                row_idx = (row_idx + 1) % 2
            else:
                row_idx = 0
            card_y = band_y_px + 18 + row_idx * 44
            prev_label_right = card_x + card_w

            # Leader line from port center to nameplate
            p.setPen(QPen(col, 1.8))
            p.drawLine(QPointF(p_c.x(), band_y_px + 10), QPointF(p_c.x(), card_y))

            crect = QRectF(card_x, card_y, card_w, card_h)
            p.setBrush(QBrush(QColor(255, 255, 255)))
            p.setPen(QPen(col, 2.0))
            p.drawRoundedRect(crect, 6, 6)

            p.setFont(QFont("PingFang SC", 12, QFont.Bold))
            p.setPen(QColor(30, 39, 46))
            p.drawText(QRectF(card_x, card_y + 2, card_w, 19), Qt.AlignCenter, pname)
            p.setFont(QFont("PingFang SC", 10))
            p.setPen(col)
            z_txt = f"{ZONE_LABELS.get(zdom, zdom)} · Z{int(round(info.get('z', 55)))}"
            p.drawText(QRectF(card_x, card_y + 20, card_w, 18), Qt.AlignCenter, z_txt)

    # Footer craft metrics bar
    if craft_audit:
        checks = craft_audit.get("checks", {})
        parts = []
        name_map = {
            "panel_zone_isolation": "底板强弱电隔离",
            "panel_x_shadow": "底板零遮挡",
            "bundle_coplanarity": "同组齐平度",
            "no_weaving": "零跨束编织",
            "power_signal_exterior_cross": "强弱电分层",
            "horizontal_duct_priority": "横槽优先入槽",
            "no_duct_hairpin": "槽内零折返",
        }
        for k, lbl in name_map.items():
            st = checks.get(k, {}).get("status", "?")
            parts.append(f"{lbl}: {'✓' if st == 'PASS' else '✗'}")
        footer = "   |   ".join(parts)
        p.setFont(QFont("PingFang SC", 13, QFont.Medium))
        p.setPen(QColor(45, 52, 54))
        p.drawText(
            QRectF(20, canvas.height() - 42, canvas.width() - 40, 32),
            Qt.AlignCenter,
            footer,
        )

    p.end()
    canvas.save(str(output_png), "PNG")
    return Path(output_png)
