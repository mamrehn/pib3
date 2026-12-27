"""MkDocs hook: links for the references in pib3's docstrings.

The docstrings refer to other parts of pib3 as Python editors and Sphinx
expect it, e.g. ``:meth:`~pib3.backends.RobotBackend.stop```. MkDocs does not
know this notation and would print ``:meth:`` in front of the name. This hook
turns it into ``stop()``, with a link if that is described on the same page.
"""

import re

_REFERENCE = re.compile(
    r":(meth|func|class|attr|data|mod|exc|obj|const):<code>(~?)([\w.]+)(?:\(\))?</code>")


def on_page_content(html, page, config, files):
    anchors = re.findall(r'id="(pib3\.[\w.]+)"', html)

    def show(match):
        kind, short, name = match.groups()
        text = name.rsplit(".", 1)[-1] if short else name
        if kind in ("meth", "func"):
            text += "()"
        targets = [a for a in anchors if a == name or a.endswith("." + name)]
        code = f"<code>{text}</code>"
        return f'<a href="#{targets[0]}">{code}</a>' if targets else code

    return _REFERENCE.sub(show, html)
