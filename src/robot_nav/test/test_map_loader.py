import math

import numpy as np
from PIL import Image
import pytest
import yaml

from robot_nav.simple_map_publisher import load_map


def test_map_pixels_thresholds_and_origin(tmp_path):
    Image.fromarray(np.array([[0, 255], [205, 0]], dtype=np.uint8)).save(tmp_path / 'map.pgm')
    metadata = dict(image='map.pgm', resolution=0.05, origin=[-2, -3, math.pi],
                    negate=0, free_thresh=0.196, occupied_thresh=0.65)
    filename = tmp_path / 'map.yaml'
    filename.write_text(yaml.safe_dump(metadata))
    grid = load_map(filename)
    assert (grid.info.width, grid.info.height) == (2, 2)
    assert list(grid.data) == [-1, 100, 100, 0]
    assert grid.info.origin.position.x == -2
    assert grid.info.origin.orientation.z == pytest.approx(1)
    metadata['image'] = 'missing.pgm'
    filename.write_text(yaml.safe_dump(metadata))
    with pytest.raises(FileNotFoundError):
        load_map(filename)
