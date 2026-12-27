#!/usr/bin/env python3
"""What is wrong with the connection to the robot? (moves nothing)

    python tests/diagnose_connection.py --host 172.26.34.149

The same as ``pib3-diagnose``, for a checkout that is not installed.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pib3.tools.diagnose import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
