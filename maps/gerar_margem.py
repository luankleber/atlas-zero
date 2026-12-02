"""Gera a máscara para o centro de condução a partir da zona proibida física."""
from pathlib import Path

import cv2
import numpy as np
import yaml

directory = Path(__file__).resolve().parent
metadata = yaml.safe_load((directory / 'atlas_keepout.yaml').read_text())
mask = cv2.imread(str(directory / metadata['image']), cv2.IMREAD_GRAYSCALE)
# Raio circunscrito ao footprint assimétrico, padding e meia diagonal da célula.
params = yaml.safe_load((directory.parent / 'config/nav2_params.yaml').read_text())
costmap = params['global_costmap']['global_costmap']['ros__parameters']
footprint = yaml.safe_load(costmap['footprint'])
radius = max(np.hypot(x, y) for x, y in footprint)
# Conservar a distância mínima de 0,95 m já validada entre a rota e os trackers.
clearance = max(0.95, radius + costmap['footprint_padding'] + metadata['resolution'] / np.sqrt(2))
free = np.pad((mask > 127).astype(np.uint8), 1)
distance = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
meters = distance * metadata['resolution']
# Faixa de custo gradual além do limite rígido para favorecer o meio do corredor.
fraction = np.clip((meters - clearance) / 0.90, 0.0, 1.0)
result = np.where(meters > clearance, 128 + 126 * fraction, 0).astype(np.uint8)
if not cv2.imwrite(str(directory / 'atlas_keepout_base.pgm'), result):
    raise OSError('Falha ao salvar a máscara de navegação')
