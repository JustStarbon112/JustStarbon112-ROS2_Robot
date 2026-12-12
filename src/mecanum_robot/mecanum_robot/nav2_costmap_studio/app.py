"""Entry point: ``ros2 run mecanum_robot costmap_studio --map <map.yaml>``."""
from __future__ import annotations

import argparse
import sys

from PyQt5.QtWidgets import QApplication

from .main_window import MainWindow


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Nav2 Costmap Studio (offline only)")
    parser.add_argument("--map", dest="map_yaml", default=None, help="occupancy map YAML để mở lúc khởi động")
    args = parser.parse_args(argv)
    app = QApplication.instance() or QApplication(sys.argv[:1])
    window = MainWindow(args.map_yaml)
    window.show()
    return app.exec_()
