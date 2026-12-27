"""Files that pib3 downloads once and keeps: voices and models."""

import logging
import threading
import urllib.request
from pathlib import Path

logger = logging.getLogger(__name__)

#: Where they are kept, one folder per kind.
CACHE_DIR = Path.home() / ".cache" / "pib3"


def download(url: str, target: Path) -> None:
    """Save ``url`` as ``target``.

    The data goes to a temporary name first, so that a download that broke
    off is never taken for the file.

    Raises:
        OSError: if there is no connection or no such file
            (``urllib.error.HTTPError`` is an OSError).
    """
    target.parent.mkdir(parents=True, exist_ok=True)
    partial = target.with_name(f"{target.name}.{threading.get_ident()}.part")
    try:
        with urllib.request.urlopen(url, timeout=30) as response, open(partial, "wb") as file:
            while block := response.read(1 << 20):
                file.write(block)
        partial.replace(target)
    finally:
        partial.unlink(missing_ok=True)
