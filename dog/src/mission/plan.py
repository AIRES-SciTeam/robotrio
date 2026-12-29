"""Чтение переходов из Mermaid-схемы миссии."""

from importlib.resources import files
import re

_EDGE = re.compile(r"^([A-Z][A-Z_0-9]*|\[\*\])\s+-->\s+([A-Z][A-Z_0-9]*|\[\*\])(?:\s*:\s*.+)?$")
_STATE = re.compile(r'^state "([^"]+)" as ([A-Z][A-Z_0-9]*)$')


class MissionPlan:
    def __init__(self):
        source = files("mission").joinpath("plan.mmd").read_text(encoding="utf-8")
        lines = source.splitlines()
        if not lines or lines[0].strip() != "stateDiagram-v2":
            raise ValueError("plan.mmd must start with stateDiagram-v2")
        self.edges: set[tuple[str, str]] = set()
        self.labels: dict[str, str] = {}
        for number, line in enumerate(lines[1:], 2):
            line = line.strip()
            if not line or line.startswith("%%"):
                continue
            if line.startswith("state "):
                match = _STATE.fullmatch(line)
                if match is None:
                    raise ValueError(f"Invalid plan.mmd state at line {number}: {line}")
                self.labels[match.group(2)] = match.group(1)
                continue
            match = _EDGE.fullmatch(line)
            if match is None:
                raise ValueError(f"Invalid plan.mmd transition at line {number}: {line}")
            self.edges.add((match.group(1), match.group(2)))

    def allows(self, source: str, target: str) -> bool:
        return (source, target) in self.edges
