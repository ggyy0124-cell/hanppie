"""Check that every Python module declares a static ``__all__`` in the agreed position.

``__all__`` must be a list or tuple of string literals, placed after the module
docstring, ``from __future__`` imports and the other imports, and before any other
statement. Ruff has no rule for this layout, so it is checked here.
"""

from __future__ import annotations

import ast
import sys
from pathlib import Path

__all__: list[str] = []


def _is_all_assignment(node: ast.stmt) -> bool:
    if isinstance(node, ast.Assign):
        targets = node.targets
    elif isinstance(node, ast.AnnAssign):
        targets = [node.target]
    else:
        return False
    return any(isinstance(target, ast.Name) and target.id == "__all__" for target in targets)


def _is_static(value: ast.expr | None) -> bool:
    return isinstance(value, ast.List | ast.Tuple) and all(
        isinstance(item, ast.Constant) and isinstance(item.value, str) for item in value.elts
    )


def _check(path: Path) -> list[str]:
    body = ast.parse(path.read_text(encoding="utf-8"), filename=str(path)).body
    index = 0
    if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
        index = 1
    while index < len(body) and isinstance(body[index], ast.Import | ast.ImportFrom):
        index += 1
    found = [node for node in body if _is_all_assignment(node)]
    if not found:
        return [f"{path}:1: missing static __all__ (use [] when nothing is exported)"]
    first = found[0]
    errors = []
    if len(found) > 1:
        errors.append(f"{path}:{found[1].lineno}: __all__ is assigned more than once")
    if not _is_static(first.value):
        errors.append(f"{path}:{first.lineno}: __all__ must be a list or tuple of string literals")
    if index >= len(body) or body[index] is not first:
        errors.append(
            f"{path}:{first.lineno}: __all__ must directly follow the docstring and imports"
        )
    return errors


def main(argv: list[str]) -> int:
    errors = [error for name in argv if name.endswith(".py") for error in _check(Path(name))]
    for error in errors:
        print(error)
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
