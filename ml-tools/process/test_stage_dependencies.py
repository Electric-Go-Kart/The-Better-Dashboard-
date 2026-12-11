import ast
import unittest
from pathlib import Path


class StageDependenciesTest(unittest.TestCase):
    def test_only_optional_debug_references_visualization_modules(self):
        root = Path(__file__).resolve().parents[1]
        for stage in ("ingest", "process"):
            for path in (root / stage).rglob("*.py"):
                if path in (Path(__file__).resolve(), root / "process" / "optional_debug.py"):
                    continue
                with self.subTest(path=path.relative_to(root)):
                    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
                    for node in ast.walk(tree):
                        if isinstance(node, ast.Import):
                            names = [alias.name for alias in node.names]
                        elif isinstance(node, ast.ImportFrom):
                            names = [node.module or ""]
                        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
                            names = [node.value]
                        else:
                            continue
                        for name in names:
                            parts = name.replace("\\", "/").replace(".", "/").split("/")
                            self.assertNotIn("visualization", parts, f"{path}:{node.lineno}")


if __name__ == "__main__":
    unittest.main()
