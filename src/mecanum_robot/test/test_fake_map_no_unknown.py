"""Map giả dùng để demo không được có vùng unknown (3 chấm đen cũ)."""

from pathlib import Path

import numpy as np
import pytest

PGM = Path.home() / "maps" / "fake_preview_seed42.pgm"


@pytest.mark.skipif(not PGM.is_file(), reason="demo map chưa được tạo trên máy này")
def test_fake_map_has_only_free_and_occupied():
    data = PGM.read_bytes()
    end = data.index(b"255\n") + len(b"255\n")
    gray = np.frombuffer(data[end:], dtype=np.uint8)
    values = set(np.unique(gray).tolist())
    assert values <= {0, 255}
    assert 140 not in values  # UNKNOWN của map_saver → cost 255 → chấm đen
