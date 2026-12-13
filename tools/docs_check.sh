#!/usr/bin/env bash
# tools/docs_check.sh — kiểm tra bộ tài liệu phối hợp agent có được cập nhật không.
#
# Dùng:
#   ./tools/docs_check.sh            # báo lỗi + cảnh báo
#   ./tools/docs_check.sh --strict   # coi cảnh báo là lỗi (dùng trước khi commit)
#
# Exit code: 0 = PASS, 1 = có lỗi.

set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || { echo "Không vào được $ROOT"; exit 2; }

strict=0
[ "${1:-}" = "--strict" ] && strict=1

fail=0
warn=0
ok()   { printf '  OK    %s\n' "$1"; }
bad()  { printf '  FAIL  %s\n' "$1"; fail=$((fail+1)); }
note() { printf '  WARN  %s\n' "$1"; warn=$((warn+1)); }

echo "== 1. File tài liệu bắt buộc =="
for f in AGENTS.md docs/GOAL.md docs/STATUS.md docs/CHANGELOG.md docs/DECISIONS.md docs/CLAIMS.md; do
    if [ -s "$f" ]; then ok "$f"
    else bad "thiếu hoặc rỗng: $f"; fi
done

echo "== 2. docs/STATUS.md có mới hơn code không =="
if [ -f docs/STATUS.md ]; then
    newer="$(find src pi tools scripts firmware app.py \
        \( -name build -o -name install -o -name __pycache__ -o -name .pytest_cache -o -name node_modules \) -prune -o \
        -type f \( -name '*.py' -o -name '*.sh' -o -name '*.yaml' -o -name '*.yml' \
                   -o -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.ino' \
                   -o -name 'Dockerfile' -o -name '*.service' \) \
        -newer docs/STATUS.md -print 2>/dev/null | head -20)"
    if [ -z "$newer" ]; then
        ok "STATUS.md mới hơn mọi file code"
    else
        bad "code mới hơn docs/STATUS.md — cập nhật STATUS.md trước khi commit:"
        printf '%s\n' "$newer" | sed 's/^/          /'
    fi
fi

echo "== 3. Entry gần nhất trong CHANGELOG =="
if [ -f docs/CHANGELOG.md ] && grep -qE '^## [0-9]{4}-[0-9]{2}-[0-9]{2}' docs/CHANGELOG.md; then
    last="$(grep -E '^## [0-9]{4}-[0-9]{2}-[0-9]{2}' docs/CHANGELOG.md | head -1)"
    ok "entry: ${last#"## "}"
    last_date="$(printf '%s' "$last" | grep -oE '[0-9]{4}-[0-9]{2}-[0-9]{2}' | head -1)"
    if last_epoch="$(date -d "$last_date" +%s 2>/dev/null)"; then
        age=$(( ( $(date +%s) - last_epoch ) / 86400 ))
        [ "$age" -gt 7 ] && note "entry cuối đã $age ngày — kiểm tra lại trạng thái"
    fi
else
    bad "CHANGELOG.md chưa có entry đúng định dạng '## YYYY-MM-DD HH:MM · <Agent>'"
fi

echo "== 4. Claim còn treo =="
if [ -f docs/CLAIMS.md ]; then
    active="$(awk '/^## Đang claim/{f=1;next} /^## /{f=0} f' docs/CLAIMS.md \
        | grep -E '^\|.*\|.*[0-9]{4}-[0-9]{2}-[0-9]{2}' | grep -v 'Khu vực' || true)"
    if [ -z "$active" ]; then
        ok "không còn claim nào"
    else
        note "còn claim đang mở (nhớ xoá sau khi xong):"
        printf '%s\n' "$active" | sed 's/^/          /'
    fi
fi

echo "== 5. Link tới AGENTS.md ở file gốc =="
grep -q 'AGENTS\.md' README.md 2>/dev/null \
    && ok "README.md" || bad "README.md thiếu link tới AGENTS.md"
grep -q 'AGENTS\.md' docs/PROJECT_STATE_AND_RECOVERY.md 2>/dev/null \
    && ok "docs/PROJECT_STATE_AND_RECOVERY.md" || bad "docs/PROJECT_STATE_AND_RECOVERY.md thiếu link tới AGENTS.md"

echo "== 6. Dấu vết merge/xung đột =="
conflict="$(grep -rnE '^(<<<<<<<|>>>>>>>)' --include='*.md' --include='*.py' --include='*.sh' \
    --exclude-dir=build --exclude-dir=install --exclude-dir=log --exclude-dir=__pycache__ . 2>/dev/null | head -5)"
if [ -z "$conflict" ]; then
    ok "không có dấu vết merge"
else
    bad "phát hiện dấu vết merge:"
    printf '%s\n' "$conflict" | sed 's/^/          /'
fi

echo
echo "----------------------------------------"
printf 'Kết quả: %d lỗi, %d cảnh báo\n' "$fail" "$warn"

if [ "$fail" -gt 0 ]; then exit 1; fi
if [ "$strict" -eq 1 ] && [ "$warn" -gt 0 ]; then exit 1; fi
exit 0
