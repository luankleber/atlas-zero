"""Regressões de datum e máscara independentes de um servidor Gazebo."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]


class FieldReferenceTest(unittest.TestCase):
    def test_datum_matches_world_origin(self):
        world = ET.parse(ROOT / 'worlds/solar-field.world')
        coordinates = world.find('.//spherical_coordinates')
        datum = yaml.safe_load((ROOT / 'config/navsat_transform.yaml').read_text())
        self.assertEqual(
            datum['navsat_transform_node']['ros__parameters']['datum'][:2],
            [float(coordinates.findtext(key)) for key in ('latitude_deg', 'longitude_deg')],
        )

    def test_row_entries_are_inside_the_allowed_base_mask(self):
        entries = yaml.safe_load((ROOT / 'config/entradas_fileiras.yaml').read_text())['entradas']
        self.assertTrue(entries)
        self.assertEqual(len(entries), len({entry['nome'] for entry in entries}))
        metadata = yaml.safe_load((ROOT / 'maps/atlas_keepout_base.yaml').read_text())
        mask = cv2.imread(str(ROOT / 'maps' / metadata['image']), cv2.IMREAD_GRAYSCALE)
        x0, y0, _ = metadata['origin']
        for entry in entries:
            with self.subTest(entry=entry['nome']):
                x = int((entry['x'] - x0) // metadata['resolution'])
                y = mask.shape[0] - 1 - int((entry['y'] - y0) // metadata['resolution'])
                self.assertTrue(0 <= x < mask.shape[1] and 0 <= y < mask.shape[0])
                self.assertGreater(mask[y, x], 127)

    def test_masks_cover_physical_row_landmarks(self):
        def load_map(name):
            metadata = yaml.safe_load((ROOT / f'maps/{name}.yaml').read_text())
            image = cv2.imread(str(ROOT / 'maps' / metadata.pop('image')), cv2.IMREAD_GRAYSCALE)
            return metadata, image

        metadata, physical = load_map('atlas_keepout')
        base_metadata, base = load_map('atlas_keepout_base')
        self.assertEqual(metadata.pop("mode"), "trinary")
        self.assertEqual(base_metadata.pop("mode"), "scale")
        self.assertEqual(metadata, base_metadata)
        self.assertEqual(physical.shape, base.shape)
        self.assertTrue(np.all(base[physical == 0] == 0))
        self.assertTrue(np.any((physical > 0) & (base == 0)))
        origin_x, origin_y, _ = metadata['origin']
        resolution = metadata['resolution']
        for x, y in [(-5.82, 4.23), (-5.82, 7.30), (-5.82, 10.40),
                     (-5.82, 13.49), (14.85, 4.23), (31.01, 13.49)]:
            col = int((x - origin_x) // resolution)
            row = physical.shape[0] - 1 - int((y - origin_y) // resolution)
            self.assertEqual(physical[row, col], 0, (x, y))


if __name__ == '__main__':
    unittest.main()
