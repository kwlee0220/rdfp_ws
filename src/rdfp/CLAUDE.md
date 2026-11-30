# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Scope of this file

This is a package-level CLAUDE.md scoped to the `rdfp` ament_python package. The
workspace-root [`../../CLAUDE.md`](../../CLAUDE.md) is authoritative for build
commands, cross-package architecture, the dataset pipeline overview, coding
conventions, and the "important non-obvious behaviors" list — read that first.
This file only adds package-internal details that aren't covered there.

## Authoritative READMEs (more detail than CLAUDE summaries)

When in doubt, the in-tree READMEs are the source of truth — CLAUDE.md is a
hint sheet, not a spec.

- [README.md](README.md) — full package walkthrough: manual collection steps,
  the teleop key map, `rdfp_image_recorder`/`image_recorder_node` parameter
  tables, the `session_control_node` state machine + topic QoS, the dataset
  CLI reference, and the replay GUI overview. (`MoveGroupClient` / `camera_node`
  are control-layer APIs documented under `docs/control/`.) Update this file
  (not just CLAUDE.md) when public behavior changes. **명령 표기가 두 가지다** —
  §3 활용 절차는 `rdfpctl` 이름(머리의 **명령 표기** 표가 하위 명령과 짝짓는다),
  §9 데이터셋 CLI 는 이 패키지의 console script 레퍼런스라 `ros2 run rdfp …` 이름이다.
  console script 를 더하거나 바꾸면 두 곳을 함께 고친다.
- [launch/README.md](launch/README.md) — per-launch / per-helper inventory and
  the Panda startup ordering rationale.
- [rdfp/recorder/README.md](rdfp/recorder/README.md) — `FFMpegMp4Recorder`
  internals; the two ROS adapter nodes (`image_recorder_node`,
  `rdfp_image_recorder`) are documented in the package-level README.

Detailed user/dev guides live under the workspace `docs/` tree (not in the
package) — [docs/collect/](../../docs/collect/) (세션 · 레코더 · 적재 · 재생),
[docs/control/](../../docs/control/) (카메라 · MoveIt · 그리퍼 · scene),
[docs/learning/](../../docs/learning/) (학습 데이터 결정 · 사양). 색인은 [docs/INDEX.md](../../docs/INDEX.md).

## Adding a console script

`setup.py` is the single source of truth for `ros2 run rdfp <name>` entries (control-layer scripts moved to `robot_control`, `robot_twin` to `robot_twin`) —
there is no `entry_points.txt` or plugin registry. After editing the
`console_scripts` list:

1. Run `colcon build --packages-select rdfp` from the workspace root (not from
   here — see workspace CLAUDE for why).
2. Re-`source install/setup.bash`. The new name will not be discoverable via
   `ros2 run` until the `lib/rdfp/` shim is regenerated.

Reminder from the workspace CLAUDE: dataset CLIs are deliberately split into
sibling `*_cmd.py` modules; do **not** re-introduce a `dataset <sub>` argparse
dispatcher. The user-facing single entry point is `rdfpctl` (workspace package
`src/rdfpctl/`), which only **forwards** to these scripts — it does not
reimplement them, so new behavior still goes into a `*_cmd.py` here.

### rdfpctl 과 맞물리는 곳

`rdfpctl` 의 명령 표(`src/rdfpctl/rdfpctl/commands.py`)가 이 패키지의 console
script 다수(`import` · `export` · `replay` · `init-db` · `stats` · `list` ·
`episode-delete` · `mapping` · `replay-gui` · `rosbag`)와 launch
(`rdfp_collect.launch.py` · `teleop_mirror.launch.py`)를 이름으로 가리킨다
(상세: [docs/rdfpctl_사용자_가이드.md](../../docs/rdfpctl_사용자_가이드.md) 5장 · 10장).

1. **이름을 지우거나 바꾸면 `rdfpctl` 시험이 깨진다** —
   `test_every_forwarded_target_exists` 가 이 `setup.py` 의
   `'name = module:func'` 줄과 `launch/` 파일을 직접 읽어 대조한다. 의도된 변경이면
   `commands.py` 와 사용자 문서의 **명령 표기** 표를 함께 고친다.
2. **사람이 직접 부르는 명령은 하이픈 이름이다**(`init-db` · `episode-delete` ·
   `replay-gui`). 노드 실행 파일(`*_node` · `teleop_keyboard` · `session_teleop` ·
   `teleop_retarget` · `clutch_pedal` · `rdfp_image_recorder`)은 launch 의
   `executable=` 이 가리키므로 밑줄 그대로 둔다. 사용자 명령의 이름을 바꿀 때는 옛
   이름을 **알림을 내는 별칭**으로 남긴다 — `replay_gui = …:main_legacy_name` 이
   선례이고, `rdfpctl` 시험이 두 이름이 다 있는지 본다.
3. **새 사용자 명령을 더하면 `rdfpctl` 명령 표에도 한 줄을 넣는다.** 노드는 넣지
   않는다(launch 가 띄운다).
4. **`rdfpctl` 은 `ros2 run rdfp …` 을 `exec` 로 넘긴다** — 이 패키지의 CLI 가
   받는 신호 · 종료 코드 · 작업 디렉터리는 직접 불렀을 때와 같다. 상대 경로 인자
   (`--config config/…`)는 사용자의 cwd 기준이다.

## setup.py data_files — what gets installed to share/

The `data_files` list installs three globs into `share/rdfp/`:

| Source glob | Installed to | Purpose |
|---|---|---|
| `launch/*.py` | `share/rdfp/launch/` | launch entry points (helpers live in `robot_control`) |
| `config/*` | `share/rdfp/config/` | YAML configs (`replay_panda_mock.yaml`, `teleop_mirror.yaml`) — `image_pipeline.yaml` · `panda.rviz` 는 `robot_control` 소유다 |
| `rdfp/dataset/sql/*.sql` | `share/rdfp/dataset/sql/` | DB schema bootstrap scripts used by `init-db` |

If you add a new top-level config directory or a new SQL file location, extend
`data_files` — `find_packages` does not pick non-Python assets. The SQL glob in
particular is easy to miss because the source path is under the Python source
tree.

## Dependency split (apt vs pip)

`package.xml` declares apt-installable deps (`python3-yaml`, `python3-opencv`,
`ffmpeg`, ROS message packages). The dataset post-processor additionally
requires pip-only packages that are intentionally **not** in `package.xml`
because no current apt version satisfies them:

```bash
pip install --user 'mcap' 'mcap-ros2-support' 'pydantic>=2' 'psycopg[binary]>=3'
```

`rosdep install` will not catch these. New code under `rdfp/dataset/` or
`rdfp/rosbag/` that pulls in additional pip-only deps should also be documented
in the README.md §4 "의존성" section, not just installed locally.

## Two image recorder nodes — don't confuse them

There are **two** `sensor_msgs/Image` → MP4 recorder nodes in the package, both
backed by `FFMpegMp4Recorder` but with different control surfaces:

- `image_recorder_node` (`rdfp.recorder.image_recorder_node`) — external
  start/stop services (`/image_recorder/start_session`,
  `/image_recorder/stop_session`); single recording per service call. **No
  launch starts it** since 2026-09-13 — run it by hand.
- `rdfp_image_recorder` (`rdfp.recorder.rdfp_image_recorder_node`) —
  subscribes `/session` (`SessionCommand`) and **auto-records IN_EPISODE
  windows**, timestamp-based segmentation via a `pending_image_queue`. Also
  emits a per-frame `.jsonl` sidecar and a **per-episode** `metadata.json`
  (에피소드 키 · topic · codec · fps; 2026-09-18 이전에는 prefix 당 한 파일이라
  에피소드마다 덮어썼다). Used by
  `rdfp_collect.launch.py` (its **only** recorder — `enable_image_recorder` gates it).

Both names show up across the codebase — match the launch file to the right
node when reviewing changes.

## rosbag2 sessions without metadata.yaml are silently skipped

`rdfp.rosbag.catalog.discover_splits` treats any session directory without a
`metadata.yaml` as "still recording or abnormally terminated" and excludes it
from import. Consequence: if `rosbag2` was killed with SIGKILL (or crashed),
`ros2 run rdfp import` finishes successfully with an **empty summary** and no
error (`rdfpctl import` 도 같다 — 같은 명령으로 넘긴다). To recover, run:

```bash
ros2 bag reindex -s mcap /data/rdfp/rosbag/<YYYY-MM-DD>/<session_dir>
```

This rebuilds `metadata.yaml` from the `.mcap` file order; the bag is then
importable. 예방은 녹화를 SIGINT 로 끝내는 것이다 — `rdfpctl bag record` 와
`scripts/rosbag.sh` 가 끝까지 `exec` 로 넘기는 이유가 이것이라(사슬 끝이
`ros2 bag record` 와 같은 PID), 그 사이에 `exec` 없는 단계를 끼우면 안 된다. If `import` ever logs `found 0 finalized split(s)` despite the
rosbag_dir containing `.mcap` files, this is almost always the cause.

## Replay subsystem coupling

`rdfp/dataset/replay_gui_cmd.py` (Tk GUI, exposed as the `replay-gui`
console_script — `replay_gui` 는 알림을 내는 옛 이름 별칭; `rdfpctl gui replay`) wires together two single-shot replayers from
`rdfp/dataset/db/`:

- `TopicMessageReplayer` — non-image topics, single worker over a heap merge.
  Rejects image topics in `__init__` (`ValueError`); use `Mp4ImageReplayer`
  instead for images.
- `Mp4ImageReplayer` — per-image-topic, decoder thread + publisher thread +
  bounded queue.

Both expose the same `start(start_time, first_history_time)` /
`stop()` / `close()` / `error` / `join()` interface so the GUI can drive them
in lock-step. Lifecycle is **one-shot** — calling `start()` twice raises
`RuntimeError('… already started')`. `close()` skips publisher
destroy / `cv2.VideoCapture.release()` if a worker thread is still alive after
the 2 s join timeout (leak is the lesser evil vs. use-after-destroy).

The "Topics to replay" listbox in the GUI starts with **all entries
unchecked** by design; do not flip the default back to `BooleanVar(value=True)`
without rationale.

`replay_panda_mock.launch.py` spawns exactly one arm adapter, selected by the
`replay_arm_path` argument — `ee_twist` (default), `target_joint_cmds`, or
`none`. Both non-`none` paths end at `/panda_arm_controller/joint_trajectory`,
so they must never run together; the launch enforces this in `_build_actions`
and raises `RuntimeError` on an unknown value. The `ee_twist` path additionally
needs `servo_auto_start_node` because `moveit_servo` ignores input until
`start_servo` is called. Full structure / usage / pitfalls:
[docs/collect/replay_mock_stack_guide.md](../../docs/collect/replay_mock_stack_guide.md).

## Tests live next to source

Subpackage tests are colocated under `rdfp/<sub>/tests/` — six suites
(`dataset`, `recorder`, `rosbag`, `teleop`) — `camera`/`scene` 은 `robot_control`, `twin` 은 `robot_twin` 으로 이동했다. The `test/` dir
that `package.xml` and `setup.py` still reference **does not exist**, so the
ament linters never run; see the workspace CLAUDE.md "Tests". When adding
tests:

- Pure-Python tests (no `rclpy` / `sensor_msgs`) should stay importable without
  sourcing ROS — many existing dataset tests guard ROS imports behind
  `pytest.importorskip` so `PYTHONPATH=.:$PYTHONPATH pytest …` works in a clean
  shell. **Always append `:$PYTHONPATH`**; a bare `PYTHONPATH=.` replaces the
  ROS entry and breaks ROS imports even in a sourced shell (workspace CLAUDE.md
  "Tests").
- ROS-dependent tests should `pytest.importorskip('rclpy')` (or the specific
  message package) at module top so they self-skip outside a sourced env rather
  than erroring during collection — an unguarded module aborts the **whole run**,
  not just itself. Put the guard **above** the `rdfp.*` imports and mark those
  `# noqa: E402`; use `pytest.mark.skipif` on a single test when the rest of the
  module is ROS-free (`test_dataset_import_cmd.py`).
- Check the dependency *transitively*, not by what the test file imports:
  `ingest/test_filters.py` exercises pure-Python filter logic but `pipeline`
  pulls in `sensor_msgs`, and `test_topic_message_replayer.py` stubs every ROS
  object while the module under test imports `builtin_interfaces` at top level.
