"""S1-09：关节运动 CSV 日志。

一行一个采样点；schema 固定并带 schema_version，元数据另存 meta.json。
"""

import csv
import json
import subprocess
from pathlib import Path

SCHEMA_VERSION = 1
COLUMNS = (
    ["t", "seed"]
    + [f"q{i}" for i in range(1, 8)]
    + [f"qd{i}" for i in range(1, 8)]
    + [f"ctrl{i}" for i in range(1, 8)]
    + ["ee_x", "ee_y", "ee_z", "grip", "table_dist"]
)


def git_commit(repo="."):
    try:
        return subprocess.check_output(
            ["git", "-C", str(repo), "rev-parse", "--short", "HEAD"], text=True
        ).strip()
    except Exception:
        return "unknown"


class CsvLogger:
    """上下文管理器：with CsvLogger(path, meta=...) as log: log.log({...})。"""

    def __init__(self, path, meta=None, columns=COLUMNS):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.columns = list(columns)
        self._fh = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._fh, fieldnames=self.columns)
        self._writer.writeheader()
        self.rows = 0
        self.meta_path = None
        if meta is not None:
            self.meta_path = self.path.with_name(self.path.stem + ".meta.json")
            payload = {"schema_version": SCHEMA_VERSION, "columns": self.columns}
            payload.update(meta)
            self.meta_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
            )

    def log(self, row):
        missing = [c for c in self.columns if c not in row]
        if missing:
            raise KeyError(f"缺少字段：{missing}")
        self._writer.writerow({c: row[c] for c in self.columns})
        self.rows += 1

    def close(self):
        if not self._fh.closed:
            self._fh.flush()
            self._fh.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


def read_log(path):
    with Path(path).open(newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))
