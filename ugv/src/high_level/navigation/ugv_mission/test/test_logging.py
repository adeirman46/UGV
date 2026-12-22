"""No line of ours logs at two severities. rclpy raises "Logger severity cannot be changed between calls" for one, and
the node dies: on 2026-12-22 `(logger.info if ok else logger.warn)(text)` took mission_node down, and with it the
console's GPS, position and AUTONOMOUS. Write if / else with a call in each."""

import ast
from pathlib import Path

LEVELS = {"debug": 10, "info": 20, "warn": 30, "warning": 30, "error": 40, "fatal": 50}
SRC = Path(__file__).resolve().parents[3]                 # ugv/src/high_level


def two_severities(source):
    """The line numbers of `a.info if x else b.warn` (called there, or kept to be called)."""
    out = []
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.IfExp) and isinstance(node.body, ast.Attribute) and isinstance(node.orelse, ast.Attribute):
            a, b = LEVELS.get(node.body.attr), LEVELS.get(node.orelse.attr)
            if a and b and a != b:
                out.append(node.lineno)
    return out


def test_it_finds_the_line_that_killed_mission_node():
    assert two_severities("(self.get_logger().info if ok else self.get_logger().warn)(\n    f'{x}')\n") == [1]
    assert two_severities("log = lg.error if bad else lg.info\nlog('x')\n") == [1]
    assert two_severities("if ok:\n    lg.info(t)\nelse:\n    lg.warn(t)\n") == []


def test_no_node_logs_at_two_severities_from_one_line():
    files = [p for p in SRC.rglob("*.py") if not {"vendor", "build", "install"} & set(p.parts)]
    assert len(files) > 50, SRC
    bad = [f"{p.relative_to(SRC)}:{n}" for p in files for n in two_severities(p.read_text(encoding="utf-8"))]
    assert not bad, bad
