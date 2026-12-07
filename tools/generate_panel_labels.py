"""Rebuild the inspection labels from the panel transforms in the Gazebo field."""
import re
import struct
import xml.etree.ElementTree as ET
from itertools import groupby
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

MESHES = Path(__file__).resolve().parents[1] / 'models/new-solar-field/meshes'
# Interleaved 2 of 5 digit patterns, in narrow-module units.
WIDTHS = ('11331', '31113', '13113', '33111', '11313',
          '31311', '13311', '11133', '31131', '13131')
FIRST_SERIAL = 240520803869
LABEL_SCALE = 0.30  # 28.2 cm wide by 9 cm high.
HEIGHT = 0.540545 + 0.048837 + 0.125  # Camera mount, axle offset and wheel radius.


def barcode_runs(serial):
    runs = [1, 1, 1, 1]
    for bar, space in zip(serial[::2], serial[1::2]):
        for pair in zip(WIDTHS[int(bar)], WIDTHS[int(space)]):
            runs.extend(map(int, pair))
    return runs + [3, 1, 1]


def write_stl(name, triangles):
    with (MESHES / name).open('wb') as stream:
        stream.write(bytes(80) + struct.pack('<I', len(triangles)))
        stream.writelines(triangles)


def main():
    field = ET.parse(MESHES / 'model.dae')
    panels = [n for n in field.findall('.//{*}visual_scene/{*}node')
              if re.fullmatch(r'Cube(?:\.\d+)?', n.get('id'))
              and n.find('{*}node/{*}instance_geometry') is not None]
    paper, ink = [], []
    font = ImageFont.load_default()
    for index, panel in enumerate(panels):
        matrix = list(map(float, panel.find('{*}matrix').text.split()))
        x, y = matrix[3], matrix[7]
        # Face an inspection aisle, including on both outermost rows.
        normal = 1 if y < 0 else -1
        surface = y + normal * (abs(matrix[5]) + 0.003)

        def rectangle(mesh, left, bottom, width, height, offset):
            vertices = [(x - normal * u * LABEL_SCALE, surface + normal * offset, HEIGHT + v * LABEL_SCALE)
                        for u, v in [(left, bottom), (left + width, bottom),
                                     (left + width, bottom + height), (left, bottom + height)]]
            for indices in [(0, 1, 2), (0, 2, 3)]:
                coords = [c for i in indices for c in vertices[i]]
                mesh.append(struct.pack('<12fH', 0, normal, 0, *coords, 0))

        serial = str(FIRST_SERIAL + index)
        rectangle(paper, -0.47, -0.15, 0.94, 0.30, 0)
        runs = barcode_runs(serial)
        module = 0.94 / (sum(runs) + 22)
        left = -0.47 + 11 * module
        for i, run in enumerate(runs):
            if i % 2 == 0:
                rectangle(ink, left, -0.023, run * module, 0.145, 0.001)
            left += run * module

        caption = 'S/N: ' + serial
        image = Image.new('1', (len(caption) * 6, 11))
        ImageDraw.Draw(image).text((0, 0), caption, font=font, fill=1)
        pixel = 0.007
        for row in range(image.height):
            columns = (c for c in range(image.width) if image.getpixel((c, row)))
            for _, group in groupby(enumerate(columns), lambda item: item[1] - item[0]):
                span = [c for _, c in group]
                rectangle(ink, (span[0] - image.width / 2) * pixel,
                          -0.046 - row * pixel, len(span) * pixel, pixel, 0.001)
    write_stl('panel_labels.stl', paper)
    write_stl('panel_print.stl', ink)


if __name__ == '__main__':
    main()
