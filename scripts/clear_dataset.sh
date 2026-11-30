#!/usr/bin/env bash
# DB 스키마를 비우고 **`FrameRouter` 가 만든 mp4**(`videos/`)를 지운다.
#
# ⚠️ **이것만으로는 판이 안 비워진다 — 세션 레코더의 mp4 가 남는다.**
#
#   이 스크립트가 지우는 `videos/` 는 **rosbag 의 이미지 토픽에서 mp4 를 뽑는**
#   `FrameRouter` 의 출력 자리다. 수집 경로는 그쪽이 아니라 **세션 레코더**이고
#   (`recordings/`), 녹화 목록에서 카메라 토픽을 뺐으므로 `videos/` 는 보통
#   **비어 있다.** 즉 이름과 달리 실질적으로 **DB 만 지운다.**
#
#   수집한 것을 전부 지우려면 덩어리가 **다섯**이다:
#     DB · 적재 대기 bag · 보관 bag · 레코더 mp4(`recordings/`) · 학습 샘플(`datasets/`)
#   전부 지우려면 `scripts/reset_dataset.sh --config <적재에 쓴 설정>` 을 쓴다
#   (docs/collect/데이터셋_적재_운영_가이드.md §8.6). ⚠️ 이 스크립트는 `--config` 를 받지
#   않는다 — 기본 설정 파일의 DB 를 지우고 영상 경로는 `$RDFP_VIDEOS_DIR` 에서 가져온다.
#
# 먼저 스택을 내린다 — 수집 노드가 살아 있으면 레코더가 지우는 족족 다시 쓴다.
set -euo pipefail

# **영상 자리에는 숨은 기본값이 없다** (2026-11-27). 수집 스크립트가 `~/rdfp_data` 대체값을
# 없앴으므로 여기도 맞춘다 — 남겨 두면 rdfp_env 없이 돌린 이 스크립트만 엉뚱한 자리를 본다.
# **DB 를 지우기 전에** 확인한다 — 뒤에서 멈추면 DB 만 지워진 채 끝난다.
RDFP_VIDEOS_DIR="${RDFP_VIDEOS_DIR:-}"
if [[ -z "$RDFP_VIDEOS_DIR" ]]; then
    echo "[clear] RDFP_VIDEOS_DIR 가 없다 — rdfp_env 를 켠다 (아무것도 지우지 않았다)" >&2
    exit 1
fi

ros2 run rdfp init-db --drop --yes

echo "Clearing video files in ${RDFP_VIDEOS_DIR}..."
rm -rf "${RDFP_VIDEOS_DIR:?}"/*

# 남은 것을 알려 준다 — "다 지웠다"고 오해하는 것이 이 스크립트의 함정이다. 레코더 mp4 는
# 데이터 루트가 아니라 `image_pipeline.yaml` 의 자리에 있다(rdfp_env 가 `RDFP_RECORDINGS_DIR` 로 낸다).
leftovers=()
[[ -n "${RDFP_RECORDINGS_DIR:-}" ]] && leftovers+=("$RDFP_RECORDINGS_DIR")
if [[ -n "${RDFP_DATA_ROOT:-}" ]]; then
    for leftover in datasets rosbag rosbag_imported; do leftovers+=("$RDFP_DATA_ROOT/$leftover"); done
fi
for dir in "${leftovers[@]+"${leftovers[@]}"}"; do
    [[ -d "$dir" ]] || continue
    n="$(find "$dir" -type f 2>/dev/null | wc -l)"
    [[ "$n" -gt 0 ]] \
        && echo "[clear] 남아 있음: $dir ($n 파일, $(du -sh "$dir" | cut -f1))" >&2
done
echo "[clear] 전부 지우려면: scripts/reset_dataset.sh --config <적재에 쓴 설정> (운영 가이드 §8.6)" >&2
