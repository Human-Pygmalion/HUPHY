"""FastSAC 체크포인트(`.pt`)를 읽어 부를 수 있는 함수로 만듦.

`rsl_rl.py` 와 같은 일을 함 -- **torch 없이 numpy 로만.** 다른 것은 신경망 모양과
파일 안의 이름뿐이고, `.pt` 를 여는 방법(zip + pickle, 텐서 자리만 가로챔)은
`rsl_rl.py` 의 것을 그대로 씀.

어느 로더를 쓸지는 계약의 `checkpoints.<이름>.format` 이 정함 (`deploy.LOADERS`).


## 무엇을 꺼내나

    actor_state_dict
      net.0 / net.3 / net.6        완전연결 3층. 층마다 LayerNorm(net.1/4/7) 뒤 SiLU
      fc_mu.0                      출력층 (행동 12개)
      action_scale / action_bias   tanh 출력을 늘리고 옮기는 값
    obs_normalizer_state
      _mean / _std                 학습 중에 쌓인 관찰 통계

층 크기는 파일에서 읽음 (지금 것은 45 -> 512 -> 256 -> 128 -> 12).

`fc_logstd` 는 학습 때 탐색용이라 안 씀 -- 실물에서는 평균 행동(`fc_mu`)을 그대로 씀.
`qnet_*`·`critic_obs_normalizer_state` 도 안 씀. 학습에만 쓰이고 입력 항목이 다름.


## 한 번 계산

학습 쪽 `export_onnx.py` 의 `DeterministicActor.forward` 와 같은 식임.

    x = (관찰 - mean) / (std + 1e-2)
    x = SiLU(LayerNorm(W x + b))         x 3
    행동 = tanh(W_mu x + b_mu) * action_scale + action_bias

**rsl_rl 과 달리 출력에 상한이 있음.** tanh 가 -1~1 로 묶고 `action_scale` 이 그
폭을 정함. 학습 쪽은 관절마다

    action_scale = max(|자르기 하한 - 오프셋|, |자르기 상한 - 오프셋|) / 0.25

로 두었고 (`verify_mjlab.py` 가 이 값과 같은지 assert 함, `action_bias` 는 전부 0),
그래서 목표각 = 오프셋 + 0.25 x 행동 은 **오프셋에서 먼 쪽 범위 끝까지만** 감.
가까운 쪽으로는 범위를 넘을 수 있고 그것은 `deploy.joint_targets` 의 자르기가 막음
-- 학습 쪽 `verification.json` 의 `targets_at_clip_bound` 가 그 횟수임.
목표각을 만드는 식은 rsl_rl 정책과 같음.
"""

from __future__ import annotations

import io
import zipfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from . import rsl_rl
from .policy import PolicySpec

ACTOR_KEY = "actor_state_dict"
NORM_KEY = "obs_normalizer_state"
HIDDEN_PREFIX = "net."
MU_PREFIX = "fc_mu.0."

NORM_EPS = rsl_rl.NORM_EPS
"""정규화에서 표준편차에 더하는 값. FastSAC 의 `EmpiricalNormalization` 도 1e-2 임
(`export_onnx.py`: `norm["_std"] + 0.01`)."""

LAYER_NORM_EPS = 1e-5
"""LayerNorm 의 분모에 더하는 값. `torch.nn.LayerNorm` 기본값이고 학습 쪽이 바꾸지 않음
(`export_onnx.py` 가 `nn.LayerNorm(out_size)` 로 만들어 원본과 대조해 통과함)."""


def _read(path: "str | Path") -> Tuple[Dict[str, Any], Any, str]:
    """`.pt` 를 열어 (체크포인트 전체, zip, 안쪽 폴더 이름) 을 냄."""
    archive = zipfile.ZipFile(str(path))
    names = [n for n in archive.namelist() if n.endswith("data.pkl")]
    if not names:
        raise ValueError(f"{path}: data.pkl 이 없음. FastSAC 체크포인트가 아님")
    root = names[0].rsplit("/", 1)[0]
    loaded = rsl_rl._Unpickler(io.BytesIO(archive.read(names[0]))).load()
    if not isinstance(loaded, dict) or ACTOR_KEY not in loaded or NORM_KEY not in loaded:
        have = sorted(loaded) if isinstance(loaded, dict) else type(loaded).__name__
        raise ValueError(f"{path}: {ACTOR_KEY} 나 {NORM_KEY} 가 없음 (있는 것: {have})")
    return loaded, archive, root


def _array(entry: Dict[str, Any], archive: Any, root: str) -> np.ndarray:
    """텐서 하나를 numpy 로. **float32 가 아니면 멈춤.**

    `.pt` 안에서는 자료형을 알 수 없어서 (`rsl_rl._Unpickler` 가 torch 클래스를
    껍데기로 바꿈) 덩어리의 바이트 수 / 원소 수로 봄. 학습이 bf16 혼합 정밀도
    (`args.amp_dtype`)라 가중치가 2바이트로 저장됐을 가능성을 여기서 걸러 냄.
    """
    raw = archive.read(f"{root}/data/{entry['storage']['key']}")
    count = int(entry["storage"]["count"])
    if count and len(raw) != 4 * count:
        raise ValueError(
            f"텐서 원소 하나가 {len(raw) / count:g}바이트임. float32(4바이트)만 읽음")
    return rsl_rl._array(entry, archive, root)


def _hidden(state: Dict[str, Any], archive: Any, root: str
            ) -> List[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    """`net.N` 을 (Linear W, b, LayerNorm w, b) 묶음으로. 번호 순.

    2차원 weight 가 Linear, 바로 다음 번호의 1차원 weight 가 그 층의 LayerNorm 임.
    SiLU 는 가중치가 없어 번호만 차지함 (0,1,_ 3,4,_ 6,7,_).
    """
    numbers = sorted({int(k.split(".")[1]) for k in state if k.startswith(HIDDEN_PREFIX)})
    if not numbers:
        raise ValueError("net.* 층이 하나도 없음")
    entries: Dict[int, Tuple[np.ndarray, np.ndarray]] = {}
    for n in numbers:
        weight = state.get(f"{HIDDEN_PREFIX}{n}.weight")
        bias = state.get(f"{HIDDEN_PREFIX}{n}.bias")
        if weight is None or bias is None:
            raise ValueError(f"net.{n} 의 weight 나 bias 가 없음")
        entries[n] = (_array(weight, archive, root), _array(bias, archive, root))

    out = []
    pending: Optional[Tuple[np.ndarray, np.ndarray]] = None
    for n in numbers:
        weight, bias = entries[n]
        if weight.ndim == 2:
            if pending is not None:
                raise ValueError(f"net.{n} 앞의 Linear 층에 LayerNorm 이 없음")
            pending = (weight, bias)
        else:
            if pending is None or weight.shape != (pending[0].shape[0],):
                raise ValueError(f"net.{n} 의 LayerNorm 이 앞 Linear 층과 안 맞음")
            out.append((pending[0], pending[1], weight, bias))
            pending = None
    if pending is not None:
        raise ValueError("마지막 Linear 층에 LayerNorm 이 없음")
    for (w, _, _, _), (w_next, _, _, _) in zip(out, out[1:]):
        if w_next.shape[1] != w.shape[0]:
            raise ValueError(f"층 크기가 이어지지 않음 ({w.shape[0]} -> {w_next.shape[1]})")
    return out


def _layer_norm(x: np.ndarray, weight: np.ndarray, bias: np.ndarray) -> np.ndarray:
    """LayerNorm. 한 벡터 안에서 평균 0·분산 1 로 맞춘 뒤 늘리고 옮김.

        (x - 평균) / sqrt(분산 + 1e-5) * weight + bias

    분산은 n 으로 나눈 것 (torch 와 같음, n-1 이 아님).
    """
    mean = x.mean()
    var = np.mean((x - mean) ** 2)
    return (x - mean) / np.sqrt(var + LAYER_NORM_EPS) * weight + bias


def _silu(x: np.ndarray) -> np.ndarray:
    """SiLU.  x * sigmoid(x) = x / (1 + exp(-x))."""
    return x / (1.0 + np.exp(-x))


def load(path: "str | Path", *, spec: PolicySpec, action_dim: Optional[int] = None):
    """체크포인트를 읽어 **벡터를 받아 행동을 내는 함수**를 냄.

    `rsl_rl.load` 와 같은 모양임 -- 부르는 쪽(`deploy.DeployPolicy.load_model`)은
    어느 로더인지 모름. 정규화·tanh·`action_scale` 까지 안에서 함.

    입력 개수가 `spec` 과, 출력 개수가 `action_dim` 과 다르면 여기서 멈춤.
    학습 설정이 tanh·LayerNorm 을 안 쓴 것이면 계산식이 달라서 멈춤.
    """
    checkpoint, archive, root = _read(path)
    state = checkpoint[ACTOR_KEY]

    args = checkpoint.get("args")
    if isinstance(args, dict):
        if args.get("use_tanh") is False or args.get("use_layer_norm") is False:
            raise ValueError(
                f"{path}: tanh·LayerNorm 을 쓴 FastSAC actor 만 읽음 "
                f"(use_tanh={args.get('use_tanh')}, use_layer_norm={args.get('use_layer_norm')})")

    hidden = _hidden(state, archive, root)
    for key in (f"{MU_PREFIX}weight", f"{MU_PREFIX}bias", "action_scale", "action_bias"):
        if key not in state:
            raise ValueError(f"{path}: {ACTOR_KEY} 에 {key} 가 없음")
    mu_w = _array(state[f"{MU_PREFIX}weight"], archive, root)
    mu_b = _array(state[f"{MU_PREFIX}bias"], archive, root)
    scale = _array(state["action_scale"], archive, root).reshape(-1)
    bias = _array(state["action_bias"], archive, root).reshape(-1)

    obs_dim = hidden[0][0].shape[1]
    out_dim = mu_w.shape[0]
    if mu_w.shape[1] != hidden[-1][0].shape[0]:
        raise ValueError(f"{path}: fc_mu 입력 {mu_w.shape[1]} != 마지막 층 {hidden[-1][0].shape[0]}")
    if scale.size != out_dim or bias.size != out_dim:
        raise ValueError(f"{path}: action_scale/bias 가 {scale.size}개인데 출력은 {out_dim}개임")
    if obs_dim != spec.obs_dim:
        raise ValueError(
            f"{path}: 신경망 입력이 {obs_dim}개인데 {spec.name} 은 {spec.obs_dim}개임. "
            f"정책 이름이 파일과 맞는지 볼 것"
        )
    if action_dim is not None and out_dim != action_dim:
        raise ValueError(
            f"{path}: 신경망 출력이 {out_dim}개인데 관절 순서는 {action_dim}개임"
        )

    norm = checkpoint[NORM_KEY]
    mean = _array(norm["_mean"], archive, root).reshape(-1)
    std = _array(norm["_std"], archive, root).reshape(-1)
    if mean.size != obs_dim or std.size != obs_dim:
        raise ValueError(f"{path}: 정규화 값이 {mean.size}개인데 입력은 {obs_dim}개임")
    std = std + NORM_EPS

    def model(vector: np.ndarray) -> np.ndarray:
        x = (np.asarray(vector, dtype=np.float32) - mean) / std
        for weight, b, ln_w, ln_b in hidden:
            x = _silu(_layer_norm(weight @ x + b, ln_w, ln_b))
        return np.tanh(mu_w @ x + mu_b) * scale + bias

    model.obs_dim = obs_dim          # type: ignore[attr-defined]
    model.action_dim = out_dim       # type: ignore[attr-defined]
    model.action_scale = scale       # type: ignore[attr-defined]
    model.action_bias = bias         # type: ignore[attr-defined]
    return model
