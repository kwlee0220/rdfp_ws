"""DB 스키마 사전 검증.

후처리 시작 시점에 아래 항목을 확인한다 (설계서 5.3).
  1. `sessions` 테이블 존재 + 필수 컬럼 존재.
  2. `topics` 테이블 존재 + 필수 컬럼 존재.
  3. 대상 토픽의 메시지 타입에 대응되는 테이블이 존재.
  4. 각 비-session 테이블에 `episode_id` 컬럼이 존재하고 `sessions(id)` 를
     참조하는 FK 가 정의되어 있음.
  5. 각 비-session 테이블에 `topic_id` 컬럼이 존재하고 `topics(id)` 를
     참조하는 FK 가 정의되어 있음.

하나라도 실패하면 `SchemaCheckError` 를 발생시킨다.
"""

from __future__ import annotations

from typing import Iterable, Optional

import psycopg


# 각 대상 테이블의 필수 컬럼 리스트 (생성 컬럼·인덱스는 검증 대상 아님).
REQUIRED_COLUMNS: dict[str, list[str]] = {
    'sessions':        ['id', 'start_sec', 'start_nanosec', 'stop_sec', 'stop_nanosec',
                        'task_label', 'success', 'metadata'],
    'topics':          ['id', 'topic_name', 'topic_type'],
    'pose_stampeds':   ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'position', 'orientation'],
    'twist_stampeds':  ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'twist'],
    'joint_states':    ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'joint_names',
                        'position', 'velocity', 'effort'],
    'joint_jogs':      ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'joint_names', 'displacements', 'velocities', 'duration'],
    'target_joint_states': ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                            'positions', 'velocities', 'accelerations', 'effort',
                            'tfs_sec', 'tfs_nanosec'],
    'gripper_cmds':    ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'goal'],
    'gripper_states':  ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'goal', 'width', 'stalled', 'at_goal'],
    'scene_objects':   ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'frame_id', 'objects'],
    # 팔 동작 연산의 실행 궤적(L2)과 결과. 둘은 `operation_id` 로 짝지어 쓰며, 그 값이
    # 없으면 학습의 관절-계획 레이블을 만들 수 없다.
    'motion_trajectories': ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                            'operation_id', 'velocity_scaling', 'time_scaling',
                            'joint_names', 'points', 'duration_sec'],
    'motion_events':   ['id', 'episode_id', 'topic_id', 'stamp_sec', 'stamp_nanosec',
                        'operation_id', 'operation', 'result', 'truncated_at_sec',
                        'target_kind'],
    'image_frames':    ['id', 'episode_id', 'topic_id', 'frame_index',
                        'stamp_sec', 'stamp_nanosec'],
    'image_streams':   ['id', 'episode_id', 'topic_id', 'mp4_path', 'codec',
                        'pixel_format', 'container_fps', 'frame_id',
                        'width', 'height', 'frame_count', 'created_at'],
    # 적재 메타 (2026-11-23) — 출처 · 적재 단위 · 동적 매핑. 메시지 테이블이 아니다.
    'ingest_sources':  ['source_id', 'location', 'first_seen', 'last_seen'],
    'episode_sources': ['episode_id', 'source_id', 'adopted'],
    'ingest_units':    ['episode_id', 'topic_id', 'table_name', 'rows', 'adopted',
                        'completed_at'],
    'topic_tables':    ['type_name', 'table_name', 'schema_hash', 'schema_text', 'active',
                        'created_at'],
}

#: 적재 메타 테이블. 메시지 테이블처럼 행 수를 에피소드별로 세거나 export 하지 않는다.
META_TABLES: frozenset[str] = frozenset(
    {'ingest_sources', 'episode_sources', 'ingest_units', 'topic_tables'})


# sessions 와 topics 는 자식 row 가 FK 로 참조하는 룩업 테이블이며, 비-session/
# 비-topics 테이블만 FK 검증 루프(_verify_fk) 의 대상이다.
_LOOKUP_TABLES: frozenset[str] = frozenset({'sessions', 'topics'})

# FK 열이 없는 것이 **정상인** 테이블 — 열별로 다르다 (`episode_sources` 는 토픽과 무관하다).
_NO_FK: dict[str, frozenset[str]] = {
    'episode_id': frozenset({'ingest_sources', 'topic_tables'}),
    'topic_id': frozenset({'ingest_sources', 'topic_tables', 'episode_sources'}),
}


class SchemaCheckError(RuntimeError):
    """스키마 검증 실패를 나타내는 예외."""


def ensure_schema(
    conn: psycopg.Connection,
    required_tables: Iterable[str],
) -> None:
    """요구되는 테이블/컬럼/FK 가 모두 갖춰졌는지 검증한다.

    Args:
        conn: 열려 있는 PostgreSQL 커넥션.
        required_tables: 반드시 존재해야 하는 테이블 이름 목록. `sessions` 는
            호출 측이 포함하지 않아도 자동 추가된다.

    Raises:
        SchemaCheckError: 테이블 누락, 컬럼 누락, 또는 episode_id/topic_id FK 누락.
    """
    needed = set(required_tables) | {'sessions', 'topics'}
    unknown = needed - set(REQUIRED_COLUMNS)
    if unknown:
        raise SchemaCheckError(
            f'schema check asked for unknown tables (not registered): {sorted(unknown)}'
        )

    with conn.cursor() as cur:
        cur.execute("""
            SELECT table_name, column_name
            FROM   information_schema.columns
            WHERE  table_schema = current_schema()
              AND  table_name = ANY(%s)
        """, (list(needed),))
        present: dict[str, set[str]] = {}
        for table, col in cur.fetchall():
            present.setdefault(table, set()).add(col)

    # 빠진 테이블과 열을 **한 번에** 모은다 — 하나씩 멈추면 안내대로 `init-db` 를 돌린 뒤에야
    # 낡은 열이 드러나 같은 실패를 두 번 겪는다(2026-12-06 실제로 그랬다).
    missing_tables = sorted(t for t in needed if t not in present)
    stale_columns = {t: sorted(set(REQUIRED_COLUMNS[t]) - present[t])
                     for t in sorted(needed) if t in present}
    stale_columns = {t: cols for t, cols in stale_columns.items() if cols}
    if missing_tables or stale_columns:
        episodes = _count_episodes(conn) if 'sessions' in present else 0
        raise SchemaCheckError(_describe_mismatch(missing_tables, stale_columns, episodes))

    _verify_fk(conn, needed, column='episode_id', parent_table='sessions',
               parent_column='id')
    _verify_fk(conn, needed, column='topic_id', parent_table='topics',
               parent_column='id')


def _count_episodes(conn: psycopg.Connection) -> Optional[int]:
    """`sessions` 의 행 수를 센다. 세지 못하면 None 이다 — 안내문을 만들 뿐이라 실패를 올리지 않는다."""
    try:
        with conn.cursor() as cur:
            cur.execute('SELECT count(*) FROM sessions')
            return int(cur.fetchone()[0])
    except psycopg.Error:
        conn.rollback()
        return None


def _describe_mismatch(missing_tables: list[str], stale_columns: dict[str, list[str]],
                       episodes: Optional[int]) -> str:
    """스키마 불일치를 설명하고 고치는 법을 붙인다.

    `init-db` 는 `CREATE … IF NOT EXISTS` 라 **빠진 테이블은 만들지만 있는 테이블에 열을 더하지
    않는다.** 그래서 열이 모자라면 `init-db` 만 안내해서는 안 되고, 다시 만드는 길(`--drop`)과
    그것이 지우는 양(에피소드 수)을 함께 보인다.
    """
    parts = []
    if missing_tables:
        parts.append(f'required tables not found in schema: {missing_tables}')
    if stale_columns:
        listed = ', '.join(f'{t}: {cols}' for t, cols in stale_columns.items())
        parts.append(f'tables predate the current schema (missing columns — {listed})')
    if not stale_columns:
        parts.append('run `ros2 run rdfp init-db` once to create them '
                     '(idempotent — existing rows are kept)')
        return '; '.join(parts)
    if episodes is None:
        held = 'could not count the episodes it holds'
    elif episodes == 0:
        held = 'it holds no episodes, so nothing is lost'
    else:
        held = f'it holds {episodes} episode(s) that would be DELETED'
    parts.append('`init-db` creates missing tables but never alters existing ones; '
                 f'recreate the schema with `ros2 run rdfp init-db --drop --yes` ({held}), '
                 'or add the columns by hand following rdfp/dataset/sql/schema.sql')
    return '; '.join(parts)


def _verify_fk(conn: psycopg.Connection, needed: Iterable[str], *,
               column: str, parent_table: str, parent_column: str,) -> None:
    """비-session/topics 테이블의 FK 컬럼이 지정 부모를 참조하는지 확인한다."""
    children = [t for t in needed
                if t not in _LOOKUP_TABLES and t not in _NO_FK.get(column, ())]
    if not children:
        return
    with conn.cursor() as cur:
        cur.execute("""
            SELECT    tc.table_name
            FROM      information_schema.table_constraints  AS tc
            JOIN      information_schema.key_column_usage   AS kcu
                ON    tc.constraint_name = kcu.constraint_name
                AND   tc.table_schema    = kcu.table_schema
            JOIN      information_schema.constraint_column_usage AS ccu
                ON    tc.constraint_name = ccu.constraint_name
                AND   tc.table_schema    = ccu.table_schema
            WHERE     tc.constraint_type = 'FOREIGN KEY'
              AND     tc.table_schema    = current_schema()
              AND     tc.table_name      = ANY(%s)
              AND     kcu.column_name    = %s
              AND     ccu.table_name     = %s
              AND     ccu.column_name    = %s
        """, (children, column, parent_table, parent_column))
        ok = {row[0] for row in cur.fetchall()}

    missing = [t for t in children if t not in ok]
    if missing:
        raise SchemaCheckError(
            f'tables missing {column} FK to {parent_table}({parent_column}): '
            f'{sorted(missing)}'
        )


__all__ = ['META_TABLES', 'REQUIRED_COLUMNS', 'SchemaCheckError', 'ensure_schema']
