"""统计函数的单元测试：数值用教科书/手算核对，不是"跑通就算过"。"""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from evaluation.stats import mcnemar_exact, required_n, wilson_ci


def test_wilson_ci_matches_hand_computation():
    """72/100 的 95% Wilson 区间约为 (0.625, 0.799)。"""
    lo, hi = wilson_ci(72, 100)
    assert lo == pytest.approx(0.6251, abs=2e-3)
    assert hi == pytest.approx(0.7986, abs=2e-3)


def test_wilson_ci_at_boundaries():
    """全失败时下界为 0、上界不为 0；全成功时上界为 1。"""
    lo, hi = wilson_ci(0, 10)
    assert lo == 0.0
    assert hi == pytest.approx(0.2775, abs=2e-3)

    lo, hi = wilson_ci(10, 10)
    assert hi == pytest.approx(1.0, abs=1e-9)   # 浮点：0.9999999999999999
    assert lo == pytest.approx(0.7225, abs=2e-3)


def test_wilson_ci_rejects_bad_input():
    with pytest.raises(ValueError):
        wilson_ci(5, 0)
    with pytest.raises(ValueError):
        wilson_ci(11, 10)


def test_mcnemar_is_symmetric_and_sane():
    """b/c 对调结果相同；10 vs 30 在 n=40 时应显著。"""
    p = mcnemar_exact(10, 30)
    assert p == pytest.approx(mcnemar_exact(30, 10))
    assert p < 0.05

    assert mcnemar_exact(0, 0) == 1.0          # 完全一致：无证据
    assert mcnemar_exact(5, 5) == pytest.approx(1.0, abs=1e-9)


def test_required_n_for_ten_points():
    """72% -> 82%，alpha=0.05, power=0.8：约 274 次/组。"""
    n = required_n(0.72, 0.82)
    assert 250 <= n <= 300


def test_required_n_grows_with_smaller_effect():
    """效应越小，需要的样本越多。"""
    assert required_n(0.72, 0.82) > required_n(0.72, 0.92)


def test_required_n_rejects_bad_input():
    with pytest.raises(ValueError):
        required_n(0.5, 0.5)
    with pytest.raises(ValueError):
        required_n(0.72, 0.82, alpha=0.03)
