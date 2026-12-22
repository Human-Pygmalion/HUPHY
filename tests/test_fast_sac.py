"""FastSAC 체크포인트 읽기 테스트 — torch 없이 실행됨.

    PYTHONPATH=src python3 -m pytest tests/test_fast_sac.py -q

`config/policies/fastsac_walk/` 의 **진짜 가중치 파일**을 읽음. 형식이 바뀌면 여기서 걸림.
학습 쪽 출력과 같은지는 `test_deploy.py` 의 참조 입출력 대조가 봄.
"""

import zipfile
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from huphy.control import deploy, fast_sac

REPO = Path(__file__).resolve().parent.parent
POLICY = deploy.load(REPO / "config" / "policies" / "fastsac_walk")
WEIGHTS = POLICY.weights_path()
SPEC = POLICY.spec
RSL_RL_WEIGHTS = deploy.load(REPO / "config" / "policies" / "newwalk").weights_path()


@pytest.fixture(scope="module")
def loaded():
    return fast_sac.load(WEIGHTS, spec=SPEC, action_dim=len(POLICY.order))


# ===========================================================================
# 읽기
# ===========================================================================
class TestLoad:
    def test_the_file_is_in_the_repo(self):
        assert WEIGHTS.is_file(), f"{WEIGHTS} 가 없음"

    def test_input_and_output_sizes(self, loaded):
        assert loaded.obs_dim == SPEC.obs_dim == 45
        assert loaded.action_dim == 12

    def test_action_bias_is_zero(self, loaded):
        assert np.all(loaded.action_bias == 0.0)

    def test_action_scale_reaches_the_far_clip_bound(self, loaded):
        """학습 쪽 `verify_mjlab.py` 가 assert 하는 관계.

            action_scale = max(|자르기 끝 - 오프셋|) / 0.25
        """
        want = []
        for joint, scale in zip(POLICY.order, POLICY.scale):
            low, high = (np.radians(v) for v in POLICY.limits_deg[joint])
            offset = np.radians(POLICY.default_pose_deg[joint])
            want.append(max(abs(low - offset), abs(high - offset)) / scale)
        np.testing.assert_allclose(loaded.action_scale, want, atol=1e-5)

    def test_a_mismatched_spec_is_refused(self):
        wrong = replace(SPEC, obs_dim=SPEC.obs_dim + 1, name="wrong")
        with pytest.raises(ValueError, match=f"{SPEC.obs_dim}개인데 wrong"):
            fast_sac.load(WEIGHTS, spec=wrong)

    def test_a_mismatched_action_count_is_refused(self):
        with pytest.raises(ValueError, match="출력이 12개인데"):
            fast_sac.load(WEIGHTS, spec=SPEC, action_dim=6)

    def test_an_rsl_rl_file_is_refused(self):
        """rsl_rl 체크포인트에는 `obs_normalizer_state` 가 없음."""
        with pytest.raises(ValueError, match="obs_normalizer_state"):
            fast_sac.load(RSL_RL_WEIGHTS, spec=SPEC)

    def test_a_non_checkpoint_is_refused(self, tmp_path):
        broken = tmp_path / "broken.pt"
        with zipfile.ZipFile(broken, "w") as z:
            z.writestr("x/other.bin", b"0000")
        with pytest.raises(ValueError, match="data.pkl"):
            fast_sac.load(broken, spec=SPEC)


# ===========================================================================
# 계산
# ===========================================================================
class TestForward:
    def test_it_is_deterministic_and_finite(self, loaded):
        x = np.linspace(-1.0, 1.0, 45, dtype=np.float32)
        a, b = loaded(x), loaded(x)
        assert np.all(np.isfinite(a))
        np.testing.assert_array_equal(a, b)

    def test_the_output_never_exceeds_action_scale(self, loaded):
        """tanh 출력이라 아무리 큰 입력이어도 |행동| <= action_scale."""
        rng = np.random.default_rng(0)
        for _ in range(50):
            action = loaded(rng.normal(0.0, 100.0, 45).astype(np.float32))
            assert np.all(np.abs(action) <= loaded.action_scale + 1e-6)

    def test_different_inputs_give_different_outputs(self, loaded):
        a = loaded(np.zeros(45, dtype=np.float32))
        b = loaded(np.full(45, 0.3, dtype=np.float32))
        assert not np.allclose(a, b)


class TestLayerNorm:
    def test_it_matches_the_definition(self):
        x = np.array([1.0, 2.0, 4.0, -3.0], dtype=np.float32)
        w = np.array([1.0, 2.0, 0.5, 1.0], dtype=np.float32)
        b = np.array([0.0, 0.1, 0.0, -0.2], dtype=np.float32)
        mean = x.mean()
        var = ((x - mean) ** 2).mean()          # n 으로 나눔 (torch 와 같음)
        want = (x - mean) / np.sqrt(var + 1e-5) * w + b
        np.testing.assert_allclose(fast_sac._layer_norm(x, w, b), want, rtol=1e-6)

    def test_a_constant_vector_becomes_the_bias(self):
        x = np.full(8, 3.0, dtype=np.float32)
        out = fast_sac._layer_norm(x, np.ones(8, np.float32), np.full(8, 0.5, np.float32))
        np.testing.assert_allclose(out, 0.5)


class TestSilu:
    def test_values(self):
        x = np.array([-2.0, 0.0, 2.0])
        np.testing.assert_allclose(fast_sac._silu(x), x / (1.0 + np.exp(-x)))
        assert fast_sac._silu(np.array([0.0]))[0] == 0.0

    def test_large_negative_goes_to_zero(self):
        assert abs(fast_sac._silu(np.array([-30.0]))[0]) < 1e-10
