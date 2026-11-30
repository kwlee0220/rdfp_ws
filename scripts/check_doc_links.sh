#!/usr/bin/env bash
# 문서 링크 검사 — docs/ 안의 markdown 상대 링크와 코드·설정이 적은 docs/ 경로가 실재하는지 본다.
# 출력이 없으면 전부 유효하다. 문서를 옮기거나 이름을 바꾼 뒤 반드시 돌린다.
cd "$(dirname "$0")/.."
# 1) docs 안의 markdown 상대 링크
while IFS= read -r f; do
  grep -oE '\]\(([^)]+\.md)(#[^)]*)?\)' "$f" | sed -E 's/^\]\(//; s/\)$//; s/#.*//' | sort -u |
  while read -r l; do
    case "$l" in http*|file:*) echo "EXTERNAL  $f -> $l"; continue;; esac
    p="$(printf '%b' "${l//%/\\x}")"
    [ -e "$(dirname "$f")/$p" ] || echo "BROKEN    $f -> $l"
  done
done < <(find docs -name '*.md')
# 2) 코드·설정·루트 문서의 docs/ 경로
#    `../` · `./` 로 시작하는 상대 경로는 **그 파일 자리 기준**으로 본다. 앞부분을 떼고 루트
#    기준으로만 보면 다른 저장소를 가리키는 링크(`../../../../mdtpy/…/docs/…`)를 깨졌다고
#    오판하고, 반대로 `../` 가 하나 모자란 상대 경로는 우연히 통과시킨다(2026-11-27 둘 다 있었다).
#    그 밖의 경로(`docs/…`, `$X/docs/…`)는 `docs/` 부터 워크스페이스 루트 기준으로 본다.
grep -rnoE '[A-Za-z0-9_가-힣./%-]*docs/[A-Za-z0-9_가-힣./%-]+\.md' \
  --include='*.py' --include='*.yaml' --include='*.yml' --include='*.sh' \
  --include='*.md' --include='*.json' --include='*.list' \
  src scripts config CLAUDE.md README.md 2>/dev/null |
while IFS=: read -r f n l; do
  p="$(printf '%b' "${l//%/\\x}")"
  case "$p" in
    ../*|./*) p="$(dirname "$f")/$p" ;;
    *) p="docs/${p#*docs/}" ;;
  esac
  [ -e "$p" ] || echo "BROKEN    $f:$n -> $l"
done
