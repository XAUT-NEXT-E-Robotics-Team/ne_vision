import re
import time
from collections import deque
from pathlib import Path


class Logs:
    def __init__(self, path):
        self.lines = deque(maxlen=3000)
        self.path = Path(path).expanduser() if path else None
        self.serial = 0

    def __call__(self, text, level=None):
        text = re.sub(r"\x1b\[[0-9;]*m", "", text)
        match = re.search(
            r"\b(trace|debug|info|warn(?:ing)?|error|critical)\b", text, re.IGNORECASE
        )
        level = (
            (level or (match.group().upper() if match else "INFO"))
            .replace("WARNING", "WARN")
            .replace("CRITICAL", "ERROR")
        )
        self.serial += 1
        line = dict(
            id=self.serial, time=time.strftime("%H:%M:%S"), level=level, text=text
        )
        self.lines.append(line)
        if self.path:
            try:
                with self.path.open("a") as f:
                    f.write(f"{line['time']} [{level}] {text}\n")
            except OSError:
                self.path = None

    def export(self):
        return "\n".join(f"{l['time']} [{l['level']}] {l['text']}" for l in self.lines)
