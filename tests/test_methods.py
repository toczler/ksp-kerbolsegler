"""Every self.method() the Mission class calls must exist in it.

Added 06.12.2026: methods copied from another autopilot without their helpers
(guard, module_fields) only failed in the game, on the launch pad.
"""
import ast
from pathlib import Path
import unittest

SOURCE = Path(__file__).resolve().parents[1] / "kerbolsegler/autopilot.py"


class MethodsExistTests(unittest.TestCase):
    def test_no_missing_self_methods(self):
        tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Mission")
        defined = {n.name for n in cls.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
        assigned = {t.attr for n in ast.walk(cls) if isinstance(n, (ast.Assign, ast.AnnAssign))
                    for t in (n.targets if isinstance(n, ast.Assign) else [n.target])
                    if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) and t.value.id == "self"}
        missing = sorted({n.func.attr for n in ast.walk(cls)
                          if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                          and isinstance(n.func.value, ast.Name) and n.func.value.id == "self"}
                         - defined - assigned)
        self.assertEqual(missing, [])


if __name__ == "__main__":
    unittest.main()
