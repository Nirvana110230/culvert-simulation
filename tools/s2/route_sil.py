"""Use the inherited route manager with S1.1's padded physical footprint."""
from pathlib import Path
import sys


def main():
    source = Path(sys.argv.pop(1))
    sys.path.insert(0, str(source))
    import route_manager
    from route_geometry import StaticGrid

    class PhysicalGrid(StaticGrid):
        def footprint_free(self, pose, half_length=.41, half_width=.31):
            return super().footprint_free(pose, max(.41, half_length), max(.31, half_width))

    route_manager.StaticGrid = PhysicalGrid
    route_manager.main()


if __name__ == '__main__':
    main()
