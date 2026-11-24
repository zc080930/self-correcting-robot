"""实验统计：Wilson 区间、McNemar 精确检验、样本量估算。

对应协议「统计」一节：
- 成功率报 n / k / 百分比 + 95% Wilson 区间；
- 配对场景（同一初始状态跑两个方法）用 McNemar，不用独立双样本检验；
- 先算样本量再跑，不跑完再找显著性。
"""

from math import ceil, comb, sqrt

# 常用分位数，避免为了三个数引入 scipy
_Z_ALPHA = {0.10: 1.6448536269514722, 0.05: 1.959963984540054, 0.01: 2.5758293035489004}
_Z_POWER = {0.80: 0.8416212335729143, 0.90: 1.2815515655446004, 0.95: 1.6448536269514722}


def wilson_ci(k: int, n: int, z: float = _Z_ALPHA[0.05]) -> tuple[float, float]:
    """二项比例的 Wilson 置信区间。

    比正态近似（p ± z·sqrt(p(1-p)/n)）更适合小样本和接近 0/1 的比例：
    后者在 k=0 或 k=n 时会给出宽度为 0 的区间，明显不合理。
    """
    if n <= 0:
        raise ValueError("n 必须为正")
    if not 0 <= k <= n:
        raise ValueError(f"k 必须在 [0, n]，收到 k={k}, n={n}")

    p = k / n
    denom = 1.0 + z * z / n
    centre = (p + z * z / (2.0 * n)) / denom
    half = z * sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / denom
    return max(0.0, centre - half), min(1.0, centre + half)


def mcnemar_exact(b: int, c: int) -> float:
    """McNemar 精确检验（双侧）。

    b / c 是配对表里两种"不一致"的格数：只有我成功、只有 baseline 成功。
    一致的那些（都成功/都失败）不提供区分信息，所以不进公式。
    """
    if b < 0 or c < 0:
        raise ValueError("b、c 必须非负")
    n = b + c
    if n == 0:
        return 1.0  # 两组结果完全一致，没有证据表明有差异

    tail = sum(comb(n, i) for i in range(min(b, c) + 1))
    p = 2.0 * tail / (2 ** n)
    return min(1.0, p)


def required_n(p1: float, p2: float, alpha: float = 0.05, power: float = 0.8) -> int:
    """两组独立比例比较所需的每组样本量（正态近似）。

    用来回答"要跑多少次才够"，例如 p1=0.72, p2=0.82 -> 约 274 次/组。
    """
    for name, value in (("p1", p1), ("p2", p2)):
        if not 0.0 < value < 1.0:
            raise ValueError(f"{name} 必须在 (0, 1)，收到 {value}")
    if p1 == p2:
        raise ValueError("两组比例相同，无法估算样本量")
    if alpha not in _Z_ALPHA:
        raise ValueError(f"alpha 只支持 {sorted(_Z_ALPHA)}，收到 {alpha}")
    if power not in _Z_POWER:
        raise ValueError(f"power 只支持 {sorted(_Z_POWER)}，收到 {power}")

    z_a, z_b = _Z_ALPHA[alpha], _Z_POWER[power]
    p_bar = (p1 + p2) / 2.0
    numerator = (
        z_a * sqrt(2.0 * p_bar * (1.0 - p_bar))
        + z_b * sqrt(p1 * (1.0 - p1) + p2 * (1.0 - p2))
    ) ** 2
    return ceil(numerator / (p1 - p2) ** 2)
