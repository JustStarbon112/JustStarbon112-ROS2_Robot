# Điều phối giữa các agent

> File này chỉ là **con trỏ**. Nội dung điều phối thật nằm ở bộ tài liệu dưới đây.

| Việc | File |
|---|---|
| Cửa ngõ chung cho mọi agent (đọc trước tiên) | [`AGENTS.md`](AGENTS.md) |
| Mục tiêu cuối cùng + định nghĩa hoàn thành | [`docs/GOAL.md`](docs/GOAL.md) |
| Trạng thái hiện tại (phase, ai đang làm gì, số đo) | [`docs/STATUS.md`](docs/STATUS.md) |
| Nhật ký thay đổi & bàn giao giữa agent | [`docs/CHANGELOG.md`](docs/CHANGELOG.md) |
| Quyết định kiến trúc đã chốt (ADR) | [`docs/DECISIONS.md`](docs/DECISIONS.md) |
| Khoá khu vực đang sửa (chống ghi đè) | [`docs/CLAIMS.md`](docs/CLAIMS.md) |
| Kế hoạch kỹ thuật + số đo audit | [`docs/PLAN_CAMERA_LIDAR_AI.md`](docs/PLAN_CAMERA_LIDAR_AI.md) |

## Quy trình 1 dòng

**Claim (`docs/CLAIMS.md`) → sửa code → test → `docs/CHANGELOG.md` → `docs/STATUS.md` → xoá claim → `tools/docs_check.sh`.**

Tài liệu chia việc của agent cũ đã hết hiệu lực; bản lịch sử giữ ở
[`docs/archive/COORDINATION_2026-10-25.md`](docs/archive/COORDINATION_2026-10-25.md).
Không dùng danh sách agent, phân chia file, PID/process, baud hay giả thuyết tunnel
trong bản lưu đó làm hướng dẫn vận hành hiện tại.

Trước khi làm việc trên Pi, đọc [`tools/TUNNEL.md`](tools/TUNNEL.md); chỉ chạy **một**
`app.py`/controller và **một** chủ sở hữu `map→odom` tại một thời điểm.
