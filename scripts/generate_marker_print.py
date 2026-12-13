#!/usr/bin/env python3
"""Export the simulation's nested marker as PNG and actual-size A3 tiles.

Requires OpenCV contrib, Pillow and reportlab. Run from any directory.
"""
from pathlib import Path

import numpy as np
from PIL import Image
from reportlab.lib.pagesizes import A3
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

from generate_nested_marker import marker_image


ROOT = Path(__file__).resolve().parents[1]
NAME = 'aruco_DICT_7X7_250_ID35_900mm_ID228_100mm'
SIZE = 950.0  # mm: 900 mm marker plus a 25 mm white margin on each side.
COLS, ROWS = 4, 3
BLEED = 5.0  # Each tile extends 5 mm past its assembly boundary.


def draw_marker(pdf, cells):
    """Draw lossless vector runs, with the source's upper-left orientation."""
    unit = SIZE / cells.shape[0]
    pdf.setFillColorRGB(0, 0, 0)
    for y, row in enumerate(cells):
        edges = np.diff(np.r_[False, row == 0, False].astype(int))
        for start, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
            pdf.rect(start * unit * mm, (SIZE - (y + 1) * unit) * mm,
                     (end - start) * unit * mm, unit * mm, stroke=0, fill=1)


def main():
    output = ROOT / 'docs/print'
    output.mkdir(parents=True, exist_ok=True)
    # Trim only the outer quiet zone; preserve the simulation marker pixels.
    image = np.pad(marker_image()[180:-180, 180:-180], 45, constant_values=255)
    Image.fromarray(image).save(output / f'{NAME}.png', dpi=(image.shape[0] * 25.4 / SIZE,) * 2)
    # 5 px divides both the 45 px margin and the 20 px inner-marker cells.
    cells = image[2::5, 2::5]
    assert np.array_equal(np.repeat(np.repeat(cells, 5, axis=0), 5, axis=1), image)
    # A single actual-size sheet for a print shop / large-format printer.
    original = output / f'{NAME}_full_size.pdf'
    pdf = canvas.Canvas(str(original), pagesize=(SIZE * mm, SIZE * mm), pageCompression=1)
    pdf.setTitle('Dual ArUco - ID35 900 mm / ID228 100 mm - Actual size')
    pdf.setAuthor('precision-landing')
    draw_marker(pdf, cells)
    pdf.showPage()
    pdf.save()
    path = output / f'{NAME}_{COLS * ROWS}xA3.pdf'
    pdf = canvas.Canvas(str(path), pagesize=A3, pageCompression=1)
    pdf.setTitle(f'Dual ArUco - ID35 900 mm / ID228 100 mm - {COLS * ROWS} A3 tiles')
    pdf.setAuthor('precision-landing')
    width, height = (value / mm for value in A3)
    tile_w, tile_h = SIZE / COLS, SIZE / ROWS
    left, bottom = (width - tile_w) / 2, (height - tile_h) / 2
    for row in range(ROWS):
        for col in range(COLS):
            number = row * COLS + col + 1
            pdf.setFont('Helvetica-Bold', 10)
            pdf.drawString(10 * mm, (height - 11) * mm,
                           f'DUAL ARUCO | ROW {row+1}/{ROWS}  COL {col+1}/{COLS} | PAGE {number}/{COLS * ROWS}')
            pdf.setFont('Helvetica', 8)
            pdf.drawString(10 * mm, (height - 16) * mm,
                           'A3 portrait | 100% / Actual Size | Disable Fit / Shrink')
            pdf.saveState()
            clip = pdf.beginPath()
            clip.rect((left - BLEED) * mm, (bottom - BLEED) * mm,
                      (tile_w + 2 * BLEED) * mm, (tile_h + 2 * BLEED) * mm)
            pdf.clipPath(clip, stroke=0, fill=0)
            pdf.translate((left - col * tile_w) * mm,
                          (bottom - (ROWS - row - 1) * tile_h) * mm)
            draw_marker(pdf, cells)
            pdf.restoreState()
            # Cut/registration ticks stay outside the artwork, including bleed.
            pdf.setLineWidth(0.3)
            for x in (left, left + tile_w):
                for y in (bottom, bottom + tile_h):
                    sign_y = -1 if y == bottom else 1
                    sign_x = -1 if x == left else 1
                    pdf.line(x * mm, (y + sign_y * 6) * mm,
                             x * mm, (y + sign_y * 9) * mm)
                    pdf.line((x + sign_x * 6) * mm, y * mm,
                             (x + sign_x * 9) * mm, y * mm)
            pdf.setFont('Helvetica', 8)
            pdf.drawString(10 * mm, 11 * mm, f'Assembly: {COLS} columns x {ROWS} rows | Shared overlap: 10 mm')
            pdf.drawString(10 * mm, 6 * mm, 'Final: 950 x 950 mm | Outer ID35: 900 mm | Inner ID228: 100 mm')
            # Independent scale check outside the marker area.
            x, y = (width - 60) * mm, 15 * mm
            pdf.line(x, y, x + 50 * mm, y)
            for tick_x in (x, x + 50 * mm):
                pdf.line(tick_x, y - mm, tick_x, y + mm)
            pdf.setFont('Helvetica', 7)
            pdf.drawCentredString(x + 25 * mm, y + 2 * mm, '50 mm - verify with ruler')
            pdf.showPage()
    pdf.save()
    print(output / f'{NAME}.png')
    print(original)
    print(path)


if __name__ == '__main__':
    main()
