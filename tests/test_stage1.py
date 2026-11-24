"""S1-08/09 的测试：判据排除了底座，日志能写能读。"""

import sys
from pathlib import Path

import mujoco
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from control.motion_log import COLUMNS, CsvLogger, read_log
from control.penetration import (
    min_table_distance,
    penetration_depth,
    robot_geoms,
    table_contacts,
)

MODEL = "robot_description/panda/scene_tabletop.xml"


@pytest.fixture
def world():
    m = mujoco.MjModel.from_xml_path(MODEL)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    return m, d


def test_base_is_excluded(world):
    """底座天生贴桌面，必须被排除，否则判据永远报接触。"""
    m, d = world
    bodies = {m.body(m.geom_bodyid[g]).name for g in robot_geoms(m)}
    assert "link0" not in bodies
    assert {"hand", "left_finger", "right_finger"} & bodies


def test_home_has_clearance(world):
    """home 姿态手离桌约 0.5 m，判据应给出正间隙。"""
    m, d = world
    dist, body = min_table_distance(m, d)
    assert dist > 0.1
    assert body is not None


def test_penetration_depth_is_zero_when_clear(world):
    m, d = world
    depth, _ = penetration_depth(m, d, tol=0.001)
    assert depth == 0.0


def test_contacts_only_report_moving_parts(world):
    m, d = world
    hits = table_contacts(m, d)
    assert all(body != "link0" for body, _ in hits)


def test_logger_roundtrip(tmp_path):
    path = tmp_path / "motion.csv"
    row = {"t": 0.0, "seed": 7}
    row.update({c: 0.0 for c in COLUMNS if c not in row})
    row["q1"] = 0.25
    with CsvLogger(path, meta={"model": MODEL, "seed": 7}) as log:
        log.log(row)
        row2 = dict(row, t=0.01)
        log.log(row2)

    rows = read_log(path)
    assert len(rows) == 2
    assert float(rows[0]["q1"]) == pytest.approx(0.25)
    assert list(rows[0].keys()) == COLUMNS

    meta = path.with_name("motion.meta.json")
    assert meta.exists()
    assert '"schema_version": 1' in meta.read_text(encoding="utf-8")


def test_logger_rejects_missing_field(tmp_path):
    with CsvLogger(tmp_path / "x.csv") as log:
        with pytest.raises(KeyError):
            log.log({"t": 0.0})
