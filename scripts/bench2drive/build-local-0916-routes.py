from pathlib import Path
import sys

WORKSPACE_ROOT = Path(__file__).resolve().parents[2]
SRC_ROOT = WORKSPACE_ROOT / "src"
if str(SRC_ROOT) not in sys.path:
    sys.path.insert(0, str(SRC_ROOT))

from fsd_interop.local_route_pack import main


if __name__ == "__main__":
    raise SystemExit(main())
