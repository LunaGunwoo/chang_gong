#!/usr/bin/env python3
"""Generate printable DICT_APRILTAG_25h9 tags, A4 PDF sheet, and cardinal layout JSON."""

from __future__ import annotations

import argparse
import json
import math
import zlib
from pathlib import Path

import cv2
import numpy as np

TAG_FAMILY = "DICT_APRILTAG_25h9"
PX_PER_MM = 12  # 304.8 DPI: exact A4 millimeter scale for 25h9 tags and 25mm checkerboard
A4_WIDTH_MM = 210.0
A4_HEIGHT_MM = 297.0
A4_WIDTH_PT = A4_WIDTH_MM * 72.0 / 25.4
A4_HEIGHT_PT = A4_HEIGHT_MM * 72.0 / 25.4

CARDINAL_TAGS = (
    (1, "east", "EAST (+X)"),
    (2, "west", "WEST (-X)"),
    (3, "south", "SOUTH (-Y)"),
    (4, "north", "NORTH (+Y)"),
)
DEFAULT_BOAT_ID = 0
DEFAULT_TARGET_ID = 20


def _dictionary(family: str = TAG_FAMILY):
    if not family.startswith("DICT_APRILTAG_") or not hasattr(cv2.aruco, family):
        raise ValueError(f"unknown OpenCV AprilTag family {family!r}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family))


def flat_tag_corners(
    center_xyz: tuple[float, float, float] | list[float],
    size_m: float,
    tag_x_yaw_deg: float = 0.0,
) -> list[list[float]]:
    """Return [TL, TR, BR, BL] world XYZ corners for a horizontal tag facing +Z."""
    if not math.isfinite(size_m) or size_m <= 0:
        raise ValueError("size_m must be positive and finite")
    if not math.isfinite(tag_x_yaw_deg):
        raise ValueError("tag_x_yaw_deg must be finite")
    center = np.asarray(center_xyz, dtype=np.float64)
    if center.shape != (3,) or not np.isfinite(center).all():
        raise ValueError("center_xyz must have 3 finite coordinates")

    rad = math.radians(tag_x_yaw_deg)
    ux = np.array([math.cos(rad), math.sin(rad), 0.0], dtype=np.float64)
    uy = np.array([-math.sin(rad), math.cos(rad), 0.0], dtype=np.float64)
    half = size_m / 2.0

    corners = (
        center - half * ux + half * uy,  # TL (0)
        center + half * ux + half * uy,  # TR (1)
        center + half * ux - half * uy,  # BR (2)
        center - half * ux - half * uy,  # BL (3)
    )
    return [[round(float(v), 6) for v in corner] for corner in corners]


def _draw_dashed_rect(
    image: np.ndarray,
    pt1: tuple[int, int],
    pt2: tuple[int, int],
    color: int = 175,
    thickness: int = 1,
    dash_px: int = 18,
    gap_px: int = 12,
) -> None:
    x0, y0 = pt1
    x1, y1 = pt2
    for x in range(x0, x1, dash_px + gap_px):
        xe = min(x + dash_px, x1)
        cv2.line(image, (x, y0), (xe, y0), color, thickness)
        cv2.line(image, (x, y1), (xe, y1), color, thickness)
    for y in range(y0, y1, dash_px + gap_px):
        ye = min(y + dash_px, y1)
        cv2.line(image, (x0, y), (x0, ye), color, thickness)
        cv2.line(image, (x1, y), (x1, ye), color, thickness)


def render_tag_card(
    tag_id: int,
    black_size_mm: float,
    title: str,
    subtitle: str = "",
    *,
    family: str = TAG_FAMILY,
    px_per_mm: int = PX_PER_MM,
    is_boat: bool = False,
) -> tuple[np.ndarray, tuple[int, int, int, int]]:
    """Render one tag card with a clean quiet zone and outer cut/corner guides."""
    if not math.isfinite(black_size_mm) or black_size_mm <= 0:
        raise ValueError("black_size_mm must be positive")
    dictionary = _dictionary(family)
    if not 0 <= tag_id < len(dictionary.bytesList):
        raise ValueError(f"tag_id {tag_id} out of range for {family} (0..{len(dictionary.bytesList) - 1})")

    grid_cells = int(dictionary.markerSize) + 2
    base_marker = cv2.aruco.generateImageMarker(dictionary, tag_id, grid_cells)
    tag_px = round(black_size_mm * px_per_mm)
    tag_img = cv2.resize(base_marker, (tag_px, tag_px), interpolation=cv2.INTER_NEAREST)

    quiet_mm = max(black_size_mm / float(grid_cells), 10.0)
    quiet_px = round(quiet_mm * px_per_mm)

    pad_top_px = round((10.5 if is_boat else 7.5) * px_per_mm)
    pad_bottom_px = round(8.5 * px_per_mm)
    pad_left_px = round(5.0 * px_per_mm)
    pad_right_px = round((14.0 if is_boat else 5.0) * px_per_mm)

    card_w = pad_left_px + quiet_px + tag_px + quiet_px + pad_right_px
    card_h = pad_top_px + quiet_px + tag_px + quiet_px + pad_bottom_px
    card = np.full((card_h, card_w), 255, dtype=np.uint8)

    # Cut guide strictly on outer perimeter (outside the entire quiet zone)
    _draw_dashed_rect(card, (1, 1), (card_w - 2, card_h - 2), color=185, thickness=1)

    tag_x0 = pad_left_px + quiet_px
    tag_y0 = pad_top_px + quiet_px
    tag_x1 = tag_x0 + tag_px
    tag_y1 = tag_y0 + tag_px
    card[tag_y0:tag_y1, tag_x0:tag_x1] = tag_img

    font = cv2.FONT_HERSHEY_SIMPLEX
    scale_hdr = max(0.45, 0.055 * px_per_mm)
    scale_sub = max(0.36, 0.042 * px_per_mm)
    thick_hdr = max(1, round(px_per_mm / 7))
    thick_sub = max(1, round(px_per_mm / 9))

    # Top title strictly above quiet zone
    header_text = f"25h9 ID {tag_id} | {title}"
    cv2.putText(
        card,
        header_text,
        (pad_left_px + round(1.5 * px_per_mm), round(4.8 * px_per_mm)),
        font,
        scale_hdr,
        20,
        thick_hdr,
        cv2.LINE_AA,
    )

    # Corner indices strictly outside the quiet zone
    quiet_y0 = pad_top_px
    quiet_y1 = tag_y1 + quiet_px
    cv2.putText(card, "0:TL", (tag_x0, quiet_y0 - round(0.8 * px_per_mm)), font, scale_sub * 0.85, 80, thick_sub, cv2.LINE_AA)
    cv2.putText(card, "1:TR", (tag_x1 - round(7.5 * px_per_mm), quiet_y0 - round(0.8 * px_per_mm)), font, scale_sub * 0.85, 80, thick_sub, cv2.LINE_AA)
    cv2.putText(card, "3:BL", (tag_x0, quiet_y1 + round(3.3 * px_per_mm)), font, scale_sub * 0.85, 80, thick_sub, cv2.LINE_AA)
    cv2.putText(card, "2:BR", (tag_x1 - round(7.5 * px_per_mm), quiet_y1 + round(3.3 * px_per_mm)), font, scale_sub * 0.85, 80, thick_sub, cv2.LINE_AA)

    # Bottom footer strictly below quiet zone
    footer = f"Black: {black_size_mm:.0f}mm ({black_size_mm / 1000:.3f}m)"
    if subtitle:
        footer = f"{footer} | {subtitle}"
    cv2.putText(
        card,
        footer,
        (pad_left_px + round(1.0 * px_per_mm), card_h - round(1.6 * px_per_mm)),
        font,
        scale_sub * 0.9,
        30,
        thick_sub,
        cv2.LINE_AA,
    )

    if is_boat:
        # +X arrow strictly right of quiet zone
        qx1 = tag_x1 + quiet_px
        cy = (tag_y0 + tag_y1) // 2
        ax0 = qx1 + round(1.5 * px_per_mm)
        ax1 = card_w - round(2.5 * px_per_mm)
        if ax1 > ax0 + 8:
            cv2.arrowedLine(card, (ax0, cy), (ax1, cy), 20, max(2, round(px_per_mm / 5)), tipLength=0.35)
        cv2.putText(
            card,
            "+X",
            (qx1 + round(1.5 * px_per_mm), cy - round(2.5 * px_per_mm)),
            font,
            scale_sub,
            20,
            thick_sub,
            cv2.LINE_AA,
        )
        cv2.putText(
            card,
            "yaw=0",
            (qx1 + round(1.2 * px_per_mm), cy + round(4.5 * px_per_mm)),
            font,
            scale_sub * 0.78,
            60,
            thick_sub,
            cv2.LINE_AA,
        )
        # +Y indicator above quiet zone center
        cx = (tag_x0 + tag_x1) // 2
        cv2.arrowedLine(
            card,
            (cx, quiet_y0 - round(0.8 * px_per_mm)),
            (cx, quiet_y0 - round(4.5 * px_per_mm)),
            20,
            max(2, round(px_per_mm / 6)),
            tipLength=0.45,
        )
        cv2.putText(
            card,
            "+Y",
            (cx + round(1.8 * px_per_mm), quiet_y0 - round(1.8 * px_per_mm)),
            font,
            scale_sub * 0.85,
            20,
            thick_sub,
            cv2.LINE_AA,
        )

    return card, (tag_x0, tag_y0, tag_x1, tag_y1)


def _new_a4_page(page_num: int, total_pages: int, px_per_mm: int) -> tuple[np.ndarray, int]:
    page_w = round(A4_WIDTH_MM * px_per_mm)
    page_h = round(A4_HEIGHT_MM * px_per_mm)
    page = np.full((page_h, page_w), 255, dtype=np.uint8)

    font = cv2.FONT_HERSHEY_SIMPLEX
    margin_x = round(12.0 * px_per_mm)
    cv2.putText(
        page,
        f"VisionBoat AprilTag 25h9 - Print at 100% Actual Size (Page {page_num}/{total_pages})",
        (margin_x, round(13.0 * px_per_mm)),
        font,
        0.062 * px_per_mm,
        15,
        max(1, round(px_per_mm / 6)),
        cv2.LINE_AA,
    )

    # 100 mm calibration scale bar
    bar_x0 = margin_x
    bar_y = round(19.0 * px_per_mm)
    bar_w = round(100.0 * px_per_mm)
    cv2.line(page, (bar_x0, bar_y), (bar_x0 + bar_w, bar_y), 20, max(2, round(px_per_mm / 6)))
    for mm_tick in range(0, 101, 10):
        tx = bar_x0 + round(mm_tick * px_per_mm)
        tick_h = round((3.0 if mm_tick % 50 == 0 else 1.8) * px_per_mm)
        cv2.line(page, (tx, bar_y - tick_h), (tx, bar_y + tick_h), 20, max(1, round(px_per_mm / 8)))
    cv2.putText(
        page,
        "100 mm scale check (measure before cutting)",
        (bar_x0 + bar_w + round(4.0 * px_per_mm), bar_y + round(1.5 * px_per_mm)),
        font,
        0.044 * px_per_mm,
        40,
        max(1, round(px_per_mm / 9)),
        cv2.LINE_AA,
    )
    cv2.line(page, (margin_x, round(24.5 * px_per_mm)), (page_w - margin_x, round(24.5 * px_per_mm)), 190, 1)
    body_top_y = round(27.0 * px_per_mm)
    return page, body_top_y


def _place(page: np.ndarray, card: np.ndarray, x: int, y: int) -> None:
    h, w = card.shape[:2]
    page_h, page_w = page.shape[:2]
    if x < 0 or y < 0 or x + w > page_w or y + h > page_h:
        raise ValueError(f"tag card ({w}x{h}) placed at ({x},{y}) exceeds A4 page ({page_w}x{page_h})")
    page[y : y + h, x : x + w] = card


def _draw_pool_reference_diagram(width_px: int, height_px: int, px_per_mm: int) -> np.ndarray:
    panel = np.full((height_px, width_px), 255, dtype=np.uint8)
    _draw_dashed_rect(panel, (1, 1), (width_px - 2, height_px - 2), color=185, thickness=1)
    font = cv2.FONT_HERSHEY_SIMPLEX
    thick = max(1, round(px_per_mm / 9))

    cv2.putText(
        panel,
        "Pool Coordinate Reference (1.20 m)",
        (round(4.0 * px_per_mm), round(6.5 * px_per_mm)),
        font,
        0.045 * px_per_mm,
        15,
        max(1, round(px_per_mm / 7)),
        cv2.LINE_AA,
    )

    cx = width_px // 2
    cy = round(height_px * 0.48)
    rad = round(min(width_px, height_px) * 0.25)
    cv2.circle(panel, (cx, cy), rad, 50, max(2, round(px_per_mm / 6)), cv2.LINE_AA)
    cv2.arrowedLine(panel, (cx - rad + 8, cy), (cx + rad + round(4 * px_per_mm), cy), 70, thick, tipLength=0.12)
    cv2.arrowedLine(panel, (cx, cy + rad - 8), (cx, cy - rad - round(4 * px_per_mm)), 70, thick, tipLength=0.12)

    cv2.putText(panel, "(0,0)", (cx + 6, cy + round(4 * px_per_mm)), font, 0.036 * px_per_mm, 60, thick, cv2.LINE_AA)
    cv2.putText(panel, "ID 4 NORTH (+Y)", (cx - round(17 * px_per_mm), cy - rad - round(6.5 * px_per_mm)), font, 0.036 * px_per_mm, 20, thick, cv2.LINE_AA)
    cv2.putText(panel, "ID 3 SOUTH (-Y)", (cx - round(17 * px_per_mm), cy + rad + round(8.5 * px_per_mm)), font, 0.036 * px_per_mm, 20, thick, cv2.LINE_AA)
    cv2.putText(panel, "ID 2 W", (cx - rad - round(17 * px_per_mm), cy + round(1.5 * px_per_mm)), font, 0.035 * px_per_mm, 20, thick, cv2.LINE_AA)
    cv2.putText(panel, "ID 1 E", (cx + rad + round(5.5 * px_per_mm), cy + round(1.5 * px_per_mm)), font, 0.035 * px_per_mm, 20, thick, cv2.LINE_AA)

    notes = [
        "Corner order: 0:TL -> 1:TR -> 2:BR -> 3:BL",
        "Boat: ID 0 (mount ONLY ONE size)",
        "Target (opt): ID 20 | Z up, +X East, +Y North",
    ]
    y_note = height_px - round(15.5 * px_per_mm)
    for line in notes:
        cv2.putText(panel, line, (round(4.0 * px_per_mm), y_note), font, 0.033 * px_per_mm, 35, thick, cv2.LINE_AA)
        y_note += round(5.2 * px_per_mm)
    return panel


def build_a4_pages(
    fixed_mm: float = 80.0,
    boat_mm: float = 60.0,
    boat_alt_mm: float = 50.0,
    target_mm: float = 60.0,
    *,
    px_per_mm: int = PX_PER_MM,
) -> list[np.ndarray]:
    """Build 3 grayscale A4 print pages for 25h9 E/W/S/N, Boat (2 sizes), and Target."""
    page_w = round(A4_WIDTH_MM * px_per_mm)
    page_h = round(A4_HEIGHT_MM * px_per_mm)
    safe_bottom_y = page_h - round(10.0 * px_per_mm)

    pages: list[np.ndarray] = []
    pairs = (
        (1, CARDINAL_TAGS[0], CARDINAL_TAGS[1]),
        (2, CARDINAL_TAGS[2], CARDINAL_TAGS[3]),
    )
    for page_num, top_spec, bottom_spec in pairs:
        page, body_top_y = _new_a4_page(page_num, 3, px_per_mm)
        card_top, _ = render_tag_card(top_spec[0], fixed_mm, top_spec[2], "Fixed Tank Anchor", px_per_mm=px_per_mm)
        card_bot, _ = render_tag_card(bottom_spec[0], fixed_mm, bottom_spec[2], "Fixed Tank Anchor", px_per_mm=px_per_mm)
        avail_h = safe_bottom_y - body_top_y
        total_h = card_top.shape[0] + card_bot.shape[0]
        gap_y = (avail_h - total_h) // 3
        if gap_y < round(3.0 * px_per_mm):
            raise ValueError(f"fixed_mm={fixed_mm} is too large to fit two cards cleanly on A4")
        y1 = body_top_y + gap_y
        y2 = y1 + card_top.shape[0] + gap_y
        _place(page, card_top, (page_w - card_top.shape[1]) // 2, y1)
        _place(page, card_bot, (page_w - card_bot.shape[1]) // 2, y2)
        pages.append(page)

    # Page 3: Boat ID 0 (primary + compact alternative) + Target ID 20 + Reference diagram
    page3, body_top_y = _new_a4_page(3, 3, px_per_mm)
    boat_main, _ = render_tag_card(
        DEFAULT_BOAT_ID, boat_mm, "BOAT PRIMARY", "Mount ONLY ONE ID 0", px_per_mm=px_per_mm, is_boat=True
    )
    boat_alt, _ = render_tag_card(
        DEFAULT_BOAT_ID, boat_alt_mm, "BOAT COMPACT", "Mount ONLY ONE ID 0", px_per_mm=px_per_mm, is_boat=True
    )
    target_card, _ = render_tag_card(
        DEFAULT_TARGET_ID, target_mm, "TARGET (OPTIONAL)", "Water/Goal Tag", px_per_mm=px_per_mm
    )

    row1_w = boat_main.shape[1] + boat_alt.shape[1]
    side_margin = round(7.0 * px_per_mm)
    gap_x = (page_w - 2 * side_margin - row1_w)
    if gap_x < round(3.0 * px_per_mm):
        raise ValueError("boat_mm and boat_alt_mm do not fit side-by-side on A4")
    x_left = side_margin
    x_right = page_w - side_margin - boat_alt.shape[1]
    y_row1 = body_top_y + round(6.0 * px_per_mm)
    _place(page3, boat_main, x_left, y_row1)
    _place(page3, boat_alt, x_right, y_row1 + (boat_main.shape[0] - boat_alt.shape[0]) // 2)

    row1_bottom = y_row1 + max(boat_main.shape[0], boat_alt.shape[0])
    diag_w = page_w - 2 * side_margin - target_card.shape[1] - round(6.0 * px_per_mm)
    diag_h = max(target_card.shape[0], round(90.0 * px_per_mm))
    if diag_w < round(65.0 * px_per_mm) or row1_bottom + diag_h + round(10.0 * px_per_mm) > safe_bottom_y:
        raise ValueError("target_mm is too large to fit Page 3 layout on A4")
    diagram = _draw_pool_reference_diagram(diag_w, diag_h, px_per_mm)

    y_row2 = row1_bottom + (safe_bottom_y - row1_bottom - diag_h) // 2
    _place(page3, target_card, side_margin, y_row2 + (diag_h - target_card.shape[0]) // 2)
    _place(page3, diagram, page_w - side_margin - diag_w, y_row2)
    pages.append(page3)
    return pages


def render_checkerboard_a4(
    cols: int = 9,
    rows: int = 6,
    square_mm: float = 25.0,
    *,
    px_per_mm: int = PX_PER_MM,
) -> np.ndarray:
    """Render an exact-scale landscape A4 calibration checkerboard (cols x rows inner corners)."""
    if cols < 3 or rows < 3 or not math.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("cols/rows must be >= 3 and square_mm must be positive")
    page_w = round(A4_HEIGHT_MM * px_per_mm)
    page_h = round(A4_WIDTH_MM * px_per_mm)
    board_w = round((cols + 1) * square_mm * px_per_mm)
    board_h = round((rows + 1) * square_mm * px_per_mm)

    margin_min = round(8.0 * px_per_mm)
    x0 = (page_w - board_w) // 2
    y0 = round(21.0 * px_per_mm)
    if x0 < margin_min or y0 + board_h > page_h - margin_min:
        raise ValueError("checkerboard does not fit inside landscape A4 with safe margins")

    page = np.full((page_h, page_w), 255, dtype=np.uint8)
    font = cv2.FONT_HERSHEY_SIMPLEX
    margin_x = round(12.0 * px_per_mm)
    cv2.putText(
        page,
        f"VisionBoat Calibration Checkerboard ({cols}x{rows} inner corners, {square_mm:.0f}mm square) - Print 100% Actual Size",
        (margin_x, round(9.5 * px_per_mm)),
        font,
        0.052 * px_per_mm,
        15,
        max(1, round(px_per_mm / 7)),
        cv2.LINE_AA,
    )
    bar_y = round(14.8 * px_per_mm)
    bar_w = round(100.0 * px_per_mm)
    cv2.line(page, (margin_x, bar_y), (margin_x + bar_w, bar_y), 20, max(2, round(px_per_mm / 6)))
    for mm_tick in range(0, 101, 10):
        tx = margin_x + round(mm_tick * px_per_mm)
        tick_h = round((2.4 if mm_tick % 50 == 0 else 1.4) * px_per_mm)
        cv2.line(page, (tx, bar_y - tick_h), (tx, bar_y + tick_h), 20, max(1, round(px_per_mm / 8)))
    cv2.putText(
        page,
        "100 mm scale check",
        (margin_x + bar_w + round(4.0 * px_per_mm), bar_y + round(1.3 * px_per_mm)),
        font,
        0.040 * px_per_mm,
        40,
        max(1, round(px_per_mm / 9)),
        cv2.LINE_AA,
    )
    cv2.line(page, (margin_x, round(18.5 * px_per_mm)), (page_w - margin_x, round(18.5 * px_per_mm)), 190, 1)

    sq_px = square_mm * px_per_mm
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                rx0 = x0 + round(c * sq_px)
                rx1 = x0 + round((c + 1) * sq_px)
                ry0 = y0 + round(r * sq_px)
                ry1 = y0 + round((r + 1) * sq_px)
                page[ry0:ry1, rx0:rx1] = 0
    return page


def write_grayscale_pdf(pages: list[np.ndarray], output_path: Path, *, landscape: bool = False) -> None:
    """Write grayscale uint8 A4 page images into an exact-scale PDF 1.4 document."""
    if not pages:
        raise ValueError("at least one page is required")
    pdf_w_pt = A4_HEIGHT_PT if landscape else A4_WIDTH_PT
    pdf_h_pt = A4_WIDTH_PT if landscape else A4_HEIGHT_PT

    objects: list[bytes] = []

    def add_obj(body: bytes) -> int:
        objects.append(body)
        return len(objects)

    catalog_id = add_obj(b"")  # placeholder 1
    pages_id = add_obj(b"")    # placeholder 2
    page_ids: list[int] = []

    for index, page in enumerate(pages, start=1):
        if page.ndim != 2 or page.dtype != np.uint8:
            raise ValueError("each PDF page must be a 2D uint8 grayscale image")
        height, width = page.shape
        compressed = zlib.compress(np.ascontiguousarray(page).tobytes(), level=6)
        img_header = (
            f"<< /Type /XObject /Subtype /Image /Width {width} /Height {height} "
            f"/ColorSpace /DeviceGray /BitsPerComponent 8 /Filter /FlateDecode "
            f"/Length {len(compressed)} >>\nstream\n"
        ).encode("ascii")
        img_id = add_obj(img_header + compressed + b"\nendstream")

        content_bytes = (
            f"q\n{pdf_w_pt:.4f} 0 0 {pdf_h_pt:.4f} 0 0 cm\n/Im{index} Do\nQ\n"
        ).encode("ascii")
        content_id = add_obj(
            f"<< /Length {len(content_bytes)} >>\nstream\n".encode("ascii")
            + content_bytes
            + b"\nendstream"
        )
        page_dict = (
            f"<< /Type /Page /Parent {pages_id} 0 R "
            f"/MediaBox [0 0 {pdf_w_pt:.4f} {pdf_h_pt:.4f}] "
            f"/Resources << /XObject << /Im{index} {img_id} 0 R >> >> "
            f"/Contents {content_id} 0 R >>"
        ).encode("ascii")
        page_ids.append(add_obj(page_dict))

    kids = " ".join(f"{pid} 0 R" for pid in page_ids)
    objects[catalog_id - 1] = f"<< /Type /Catalog /Pages {pages_id} 0 R >>".encode("ascii")
    objects[pages_id - 1] = f"<< /Type /Pages /Kids [{kids}] /Count {len(page_ids)} >>".encode("ascii")

    pdf = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets: list[int] = [0]
    for obj_id, body in enumerate(objects, start=1):
        offsets.append(len(pdf))
        pdf.extend(f"{obj_id} 0 obj\n".encode("ascii"))
        pdf.extend(body)
        pdf.extend(b"\nendobj\n")

    xref_offset = len(pdf)
    pdf.extend(f"xref\n0 {len(objects) + 1}\n".encode("ascii"))
    pdf.extend(b"0000000000 65535 f \n")
    for offset in offsets[1:]:
        pdf.extend(f"{offset:010d} 00000 n \n".encode("ascii"))
    pdf.extend(
        f"trailer\n<< /Size {len(objects) + 1} /Root {catalog_id} 0 R >>\nstartxref\n{xref_offset}\n%%EOF\n".encode("ascii")
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_bytes(bytes(pdf))


def _parse_xyz(raw: str) -> tuple[float, float, float]:
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 3:
        raise ValueError(f"expected X,Y,Z coordinates, got {raw!r}")
    x, y, z = map(float, parts)
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError(f"non-finite coordinates in {raw!r}")
    return x, y, z


def build_cardinal_layout(
    *,
    east_xyz: tuple[float, float, float],
    west_xyz: tuple[float, float, float],
    south_xyz: tuple[float, float, float],
    north_xyz: tuple[float, float, float],
    fixed_mm: float = 80.0,
    boat_mm: float = 60.0,
    water_z_m: float = 0.0,
    tag_yaw_deg: float = 0.0,
    boat_forward_yaw_deg: float = 0.0,
) -> dict:
    """Create a vision/layout JSON dict from measured E/W/S/N tag center coordinates."""
    fixed_m = fixed_mm / 1000.0
    boat_m = boat_mm / 1000.0
    return {
        "tag_family": TAG_FAMILY,
        "world_tags": {
            "1": flat_tag_corners(east_xyz, fixed_m, tag_yaw_deg),
            "2": flat_tag_corners(west_xyz, fixed_m, tag_yaw_deg),
            "3": flat_tag_corners(south_xyz, fixed_m, tag_yaw_deg),
            "4": flat_tag_corners(north_xyz, fixed_m, tag_yaw_deg),
        },
        "boat": {
            "id": DEFAULT_BOAT_ID,
            "tag_size_m": round(boat_m, 6),
            "forward_yaw_deg": float(boat_forward_yaw_deg),
            "reference_offset_m": [0, 0, 0],
        },
        "water_z_m": float(water_z_m),
        "tank_bounds_xy_m": [-0.6, -0.6, 0.6, 0.6],
        "max_reprojection_error_px": 4,
    }


def generate_all_assets(
    out_dir: Path,
    *,
    fixed_mm: float = 80.0,
    boat_mm: float = 60.0,
    boat_alt_mm: float = 50.0,
    target_mm: float = 60.0,
    px_per_mm: int = PX_PER_MM,
) -> dict[str, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    outputs: dict[str, Path] = {}

    specs = [
        (DEFAULT_BOAT_ID, boat_mm, "BOAT PRIMARY", "Mount ONLY ONE ID 0", f"tag25h9_00_boat_{boat_mm:.0f}mm.png", True),
        (DEFAULT_BOAT_ID, boat_alt_mm, "BOAT COMPACT", "Mount ONLY ONE ID 0", f"tag25h9_00_boat_{boat_alt_mm:.0f}mm.png", True),
        (1, fixed_mm, "EAST (+X)", "Fixed Tank Anchor", f"tag25h9_01_east_{fixed_mm:.0f}mm.png", False),
        (2, fixed_mm, "WEST (-X)", "Fixed Tank Anchor", f"tag25h9_02_west_{fixed_mm:.0f}mm.png", False),
        (3, fixed_mm, "SOUTH (-Y)", "Fixed Tank Anchor", f"tag25h9_03_south_{fixed_mm:.0f}mm.png", False),
        (4, fixed_mm, "NORTH (+Y)", "Fixed Tank Anchor", f"tag25h9_04_north_{fixed_mm:.0f}mm.png", False),
        (DEFAULT_TARGET_ID, target_mm, "TARGET (OPTIONAL)", "Water/Goal Tag", f"tag25h9_20_target_{target_mm:.0f}mm.png", False),
    ]
    for tag_id, size_mm, title, subtitle, filename, is_boat in specs:
        card, _ = render_tag_card(tag_id, size_mm, title, subtitle, px_per_mm=px_per_mm, is_boat=is_boat)
        path = out_dir / filename
        if not cv2.imwrite(str(path), card):
            raise OSError(f"failed to write {path}")
        outputs[filename] = path

    pages = build_a4_pages(fixed_mm, boat_mm, boat_alt_mm, target_mm, px_per_mm=px_per_mm)
    pdf_path = out_dir / "apriltag_25h9_a4_print.pdf"
    write_grayscale_pdf(pages, pdf_path)
    outputs[pdf_path.name] = pdf_path

    board = render_checkerboard_a4(cols=9, rows=6, square_mm=25.0, px_per_mm=px_per_mm)
    board_png = out_dir / "checkerboard_9x6_25mm_a4.png"
    if not cv2.imwrite(str(board_png), board):
        raise OSError(f"failed to write {board_png}")
    outputs[board_png.name] = board_png
    board_pdf = out_dir / "checkerboard_9x6_25mm_a4.pdf"
    write_grayscale_pdf([board], board_pdf, landscape=True)
    outputs[board_pdf.name] = board_pdf
    return outputs


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=Path("vision/tags_25h9"))
    parser.add_argument("--fixed-mm", type=float, default=80.0, help="black-square side for E/W/S/N tags (mm)")
    parser.add_argument("--boat-mm", type=float, default=60.0, help="primary black-square side for boat ID 0 (mm)")
    parser.add_argument("--boat-alt-mm", type=float, default=50.0, help="compact black-square side for boat ID 0 (mm)")
    parser.add_argument("--target-mm", type=float, default=60.0, help="black-square side for optional target ID 20 (mm)")

    parser.add_argument("--make-layout", action="store_true", help="write cardinal layout JSON instead of rendering tags")
    parser.add_argument("--east", help="measured center X,Y,Z (m) of East tag ID 1")
    parser.add_argument("--west", help="measured center X,Y,Z (m) of West tag ID 2")
    parser.add_argument("--south", help="measured center X,Y,Z (m) of South tag ID 3")
    parser.add_argument("--north", help="measured center X,Y,Z (m) of North tag ID 4")
    parser.add_argument("--water-z-m", type=float, default=0.0, help="measured water surface Z (m)")
    parser.add_argument("--tag-yaw-deg", type=float, default=0.0, help="world yaw of fixed tags' printed +X (deg)")
    parser.add_argument("--boat-forward-yaw-deg", type=float, default=0.0, help="boat bow yaw from tag +X (deg)")
    parser.add_argument("--layout-out", type=Path, default=Path("vision/layout.local.json"))
    args = parser.parse_args()

    if args.make_layout:
        missing = [name for name in ("east", "west", "south", "north") if getattr(args, name) is None]
        if missing:
            parser.error(f"--make-layout requires --east, --west, --south, and --north (missing: {', '.join(missing)})")
        layout = build_cardinal_layout(
            east_xyz=_parse_xyz(args.east),
            west_xyz=_parse_xyz(args.west),
            south_xyz=_parse_xyz(args.south),
            north_xyz=_parse_xyz(args.north),
            fixed_mm=args.fixed_mm,
            boat_mm=args.boat_mm,
            water_z_m=args.water_z_m,
            tag_yaw_deg=args.tag_yaw_deg,
            boat_forward_yaw_deg=args.boat_forward_yaw_deg,
        )
        args.layout_out.parent.mkdir(parents=True, exist_ok=True)
        args.layout_out.write_text(json.dumps(layout, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(f"Wrote cardinal 25h9 layout: {args.layout_out}")
        return

    outputs = generate_all_assets(
        args.out_dir,
        fixed_mm=args.fixed_mm,
        boat_mm=args.boat_mm,
        boat_alt_mm=args.boat_alt_mm,
        target_mm=args.target_mm,
    )
    print(json.dumps({name: str(path) for name, path in outputs.items()}, indent=2))


if __name__ == "__main__":
    main()
