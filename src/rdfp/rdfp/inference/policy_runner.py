"""ACT 정책 실행 — 체크포인트를 불러 관측 하나에서 정규화된 행동 chunk 를 낸다.

이 패키지에서 **torch · lerobot 을 쓰는 유일한 모듈**이다. 둘은 학습 venv(rdfp-train,
``lerobot==0.4.4``)에만 있으므로, 그 site-packages 를 ``PYTHONPATH`` **끝에** 붙여야
import 된다(앞에 두면 ROS 패키지를 가린다 — docs/python_env_guide.md).
``scripts/run_act_inference.sh`` 가 그렇게 띄운다.

⚠️ venv 에 **numpy 2 호환 scipy 가 있어야 한다.** 없으면 lerobot 이 선택적으로 부르는
scipy 를 시스템 dist-packages(numpy 1.x 로 빌드한 apt 판)에서 찾아
``numpy.dtype size changed`` 로 죽는다(rdfp-train ``inference`` 그룹, 2026-12-13 실측).

``select_action()`` 을 쓰지 않고 ``predict_action_chunk()`` 를 부른다 — 앞의 것은 앙상블을
켜면 호출 횟수 기반 앙상블러, 끄면 행동 큐를 돌린다. 시간 기준 처리는 ``planner`` 가 한다.
"""
from __future__ import annotations

from typing import Any, Sequence

import numpy as np

from .checkpoint import POSTPROCESSOR_FILE, PREPROCESSOR_FILE, CheckpointInfo

OBS_STATE = 'observation.state'
OBS_IMAGES = 'observation.images'


class ActPolicyRunner:
    """``ACTPolicy`` + 전처리기 + 후처리기.

    입력은 학습 로더와 같게 만든다: 영상은 RGB ``(3, H, W)`` float ``[0, 1]``
    (``rdfp_train.dataset.to_float_images`` 와 같은 변환), 상태는 float32 ``qpos``.
    """

    def __init__(self, info: CheckpointInfo, device: str = 'cuda') -> None:
        import torch
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.processor import PolicyProcessorPipeline
        from lerobot.processor.converters import policy_action_to_transition, transition_to_policy_action

        self._torch = torch
        self.info = info
        if device.startswith('cuda') and not torch.cuda.is_available():
            raise RuntimeError(f'device {device!r} requested but CUDA is not available')
        self.device = device
        path = str(info.path)
        self.policy = ACTPolicy.from_pretrained(path)
        self.policy.config.device = device
        self.policy.to(device).eval()
        self.preprocessor = PolicyProcessorPipeline.from_pretrained(
            path, config_filename=PREPROCESSOR_FILE, overrides={'device_processor': {'device': device}})
        self.postprocessor = PolicyProcessorPipeline.from_pretrained(
            path, config_filename=POSTPROCESSOR_FILE, to_transition=policy_action_to_transition,
            to_output=transition_to_policy_action)

        cfg = self.policy.config
        self.chunk_size = int(cfg.chunk_size)
        self.image_key = f'{OBS_IMAGES}.{info.camera_name}'
        if self.image_key not in cfg.input_features:
            raise ValueError(f'checkpoint has no input {self.image_key!r} (inputs: {list(cfg.input_features)})')
        self.image_shape = tuple(cfg.input_features[self.image_key].shape)       # (3, H, W)
        # 추가 카메라(손목 등) — 이름은 체크포인트의 `extra_cameras` 가 정한다.
        self.extra_keys = tuple(f'{OBS_IMAGES}.{name}' for name, _ in info.extra_cameras)
        missing = [k for k in self.extra_keys if k not in cfg.input_features]
        if missing:
            raise ValueError(f'checkpoint has no input {missing} (inputs: {list(cfg.input_features)})')
        # 반대로 정책이 먹는데 rdfp_spec.json 이 모르는 카메라가 있으면 채울 방법이 없다.
        image_inputs = {k for k in cfg.input_features if k.startswith(OBS_IMAGES + '.')}
        unknown = image_inputs - {self.image_key, *self.extra_keys}
        if unknown:
            raise ValueError(f'policy expects image inputs {sorted(unknown)} that rdfp_spec.json does not map '
                             'to a camera topic')
        self.extra_shapes = tuple(tuple(cfg.input_features[k].shape) for k in self.extra_keys)
        self.state_dim = int(cfg.input_features[OBS_STATE].shape[0])
        self.action_dim = int(cfg.output_features['action'].shape[0])

    def reset(self) -> None:
        """회차 시작. 정책 내부의 행동 큐 · 앙상블러를 비운다."""
        self.policy.reset()

    def _to_tensor(self, rgb: np.ndarray, shape: tuple, what: str):
        c, h, w = shape
        if rgb.shape != (h, w, c) or rgb.dtype != np.uint8:
            raise ValueError(f'{what} image must be uint8 {(h, w, c)}, got {rgb.dtype} {rgb.shape}')
        image = self._torch.from_numpy(np.ascontiguousarray(rgb)).to(self.device, non_blocking=True)
        return image.permute(2, 0, 1).float().div_(255.0)

    def predict(self, rgb: np.ndarray, qpos: np.ndarray, extra: Sequence[np.ndarray] = ()) -> np.ndarray:
        """관측 하나 → **정규화 공간**의 chunk ``(chunk_size, action_dim)`` float32.

        ``extra`` 는 추가 카메라 영상(RGB HWC uint8)을 ``info.extra_cameras`` 순서로 준다.
        """
        torch = self._torch
        if len(extra) != len(self.extra_keys):
            raise ValueError(f'expected {len(self.extra_keys)} extra camera image(s), got {len(extra)}')
        state = np.asarray(qpos, dtype=np.float32)
        if state.shape != (self.state_dim,):
            raise ValueError(f'qpos must have shape ({self.state_dim},), got {state.shape}')
        if not np.all(np.isfinite(state)):
            raise ValueError(f'qpos has non-finite values: {state.tolist()}')
        obs: dict[str, Any] = {self.image_key: self._to_tensor(rgb, self.image_shape, 'camera'),
                               OBS_STATE: torch.from_numpy(state)}
        for key, shape, img in zip(self.extra_keys, self.extra_shapes, extra):
            obs[key] = self._to_tensor(img, shape, key)
        batch = self.preprocessor(obs)
        chunk = self.policy.predict_action_chunk(batch)[0]
        return chunk.float().cpu().numpy()

    def unnormalize(self, values: np.ndarray) -> np.ndarray:
        """정규화 공간의 행동들 ``(m, action_dim)`` → 물리 단위(팔 rad · 그리퍼 one-hot)."""
        torch = self._torch
        arr = np.asarray(values, dtype=np.float32)
        if arr.ndim != 2 or arr.shape[1] != self.action_dim:
            raise ValueError(f'values must be (m, {self.action_dim}), got {arr.shape}')
        out = self.postprocessor(torch.from_numpy(arr).unsqueeze(0))[0]
        return out.float().cpu().numpy()

    def warmup(self, iterations: int = 3) -> None:
        """첫 호출의 지연(실측 238 ms — CUDA 초기화 · 커널 선택)을 기동 때 치른다."""
        c, h, w = self.image_shape
        rgb = np.zeros((h, w, c), dtype=np.uint8)
        qpos = np.zeros(self.state_dim, dtype=np.float32)
        extra = [np.zeros((h_, w_, c_), dtype=np.uint8) for c_, h_, w_ in self.extra_shapes]
        for _ in range(max(1, iterations)):
            chunk = self.predict(rgb, qpos, extra)
            self.unnormalize(chunk[:2])
        if self.device.startswith('cuda'):
            self._torch.cuda.synchronize()
        self.reset()
