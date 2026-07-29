# CodeGraph + Obsidian — hướng dẫn cài đặt & sử dụng

Gửi file này cho Claude Code (ví dụ: *"đọc file CODEGRAPH_OBSIDIAN_GUIDE.md và tự setup theo hướng dẫn"*) — phần 1 được viết để **agent tự kiểm tra và cài đặt**, tự bỏ qua bước nào đã có sẵn. Phần 2 trở đi là hướng dẫn dùng hàng ngày cho con người đọc.

---

## Phần 1 — Dành cho agent: tự kiểm tra & cài đặt

Thực hiện tuần tự, mỗi bước **kiểm tra trước khi cài** — không cài lại cái đã có.

### Bước 1: Kiểm tra CodeGraph đã cài chưa

```bash
which codegraph && codegraph --version
```

- Nếu có output (vd `1.1.6`) → đã cài, **bỏ qua bước cài**, sang Bước 2.
- Nếu không có → cài:
  ```bash
  npm install -g @colbymchenry/codegraph
  ```

### Bước 2: Kiểm tra CodeGraph đã đăng ký vào Codex chưa

```bash
claude mcp list | grep codegraph
```

- Thấy `codegraph: codegraph serve --mcp - ✔ Connected` → đã đăng ký, bỏ qua.
- Chưa có → đăng ký tự động (non-interactive, cài global, tự thêm quyền):
  ```bash
  codegraph install -y
  ```
  (Lệnh này tự nhận diện Claude Code/Cursor/Codex CLI/opencode đang có trên máy và đăng ký MCP server phù hợp.)

### Bước 3: Index từng repo cần dùng

Mỗi repo con có index **riêng** — không dùng chung 1 index cho cả monorepo. Với project này, cần init ở **4 chỗ**:

```bash
# 1. Project chính (trừ AURA, WISE, AEGIS — 3 submodule bên dưới có index riêng)
cd /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module && codegraph init

# 2. AURA
cd /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA && codegraph init

# 3. WISE
cd /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/2_WISE  && codegraph init

# 4. AEGIS
cd /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/3_AEGIS && codegraph init

# 5. PX4-Autopilot gốc (nếu cần đọc code firmware/PX4, không phải Detect_and_Respond_Module)
/home/nahhao74/PX4-Autopilot && codegraph init
```

Kiểm tra trước khi init lại (tránh mất công index lại từ đầu):

```bash
codegraph status <path>   # báo đã có .codegraph/ và số symbol đã index chưa
```

Nếu đã có `.codegraph/` trong thư mục → bỏ qua, không cần `init` lại (index tự động sync khi code đổi, xem daemon log).

### Bước 4: Kiểm tra Obsidian vault MCP đã đăng ký chưa

```bash
claude mcp list | grep obsidian
```

- Đã thấy vault cần dùng (vd `obsidian-vault-v2: ... - ✔ Connected`) → bỏ qua.
- Chưa có → hỏi người dùng: *"vault Obsidian của bạn nằm ở đâu (đường dẫn thư mục)? Nếu chưa có, tôi tạo mới ở đâu?"* rồi đăng ký:
  ```bash
  claude mcp add <ten-vault> -- npx -y @bitbonsai/mcpvault@latest /duong/dan/toi/vault
  ```
  Ví dụ dùng đúng của project này:
  ```bash
  claude mcp add obsidian-vault-v2 -- npx -y @bitbonsai/mcpvault@latest ~/obsidian-vault-v2
  ```
  Vault là 1 thư mục Obsidian bình thường — nếu team đã có vault chung dạng git repo, `git clone` nó về máy rồi trỏ đường dẫn vào đó thay vì tạo vault rỗng mới.

### Bước 5 (khuyến nghị, không bắt buộc): cài plugin `claude-obsidian`

Plugin này cung cấp các skill quản lý vault (`save`, `wiki-query`, `wiki-lint`...). Kiểm tra trước:

```bash
claude plugin list | grep claude-obsidian
```

- Đã cài → bỏ qua.
- Chưa có → cài:
  ```bash
  claude plugin marketplace add AgriciDaniel/claude-obsidian
  claude plugin install claude-obsidian@agricidaniel-claude-obsidian
  ```

### Bước 6: Xác nhận setup xong

```bash
claude mcp list
```

Kỳ vọng thấy cả `codegraph` và vault Obsidian đều `✔ Connected`. Nếu 1 trong 2 báo lỗi/pending, đọc thông báo lỗi cụ thể trước khi báo cáo lại cho người dùng — đừng tự đoán nguyên nhân.

---

## Phần 2 — CodeGraph dùng để làm gì

Index code thành knowledge graph cục bộ (SQLite), trả lời "code nằm ở đâu / hoạt động thế nào" nhanh hơn hẳn 1 vòng grep/Read thủ công — 1 câu hỏi trả về source verbatim của symbol liên quan + ai gọi ai.

**Cách dùng**: hỏi thẳng agent ("X hoạt động sao", "Y nằm ở đâu") hoặc dùng CLI `codegraph explore "<tên symbol>"`. Nếu đang hỏi về 1 repo khác project hiện tại (vd hỏi về HALO trong khi đang đứng ở project chính), cần chỉ rõ project đó cho agent biết để nó trỏ đúng index.

**Giới hạn cần biết**: query quá rộng hoặc 1 hàm quá dài có thể bị cắt bớt output (giới hạn ngân sách/lần gọi, không phải lỗi). Xử lý đúng là hỏi hẹp lại (đúng tên symbol) hoặc giảm số file trả về — không có cách nào loại bỏ hoàn toàn giới hạn này (đã kiểm chứng: Aider, Serena và cả CodeGraph đều gặp giới hạn tương tự, không ai giải quyết bằng phân trang).

## Phần 3 — Obsidian vault dùng để làm gì

CodeGraph biết "code hiện tại ra sao" nhưng **không nhớ lý do đằng sau 1 quyết định** giữa các phiên làm việc. Vault Obsidian bù vào chỗ đó: mỗi note ghi lại *vì sao* làm thế này, bug gì đã sửa, tradeoff gì đã cân nhắc — không paste code vào note.

Cấu trúc thường dùng:
```
vault/
├── wiki/
│   ├── modules/     # 1 note / module, đặt tên <project>--<module>.md
│   ├── index.md     # catalog tổng
│   ├── log.md       # nhật ký append-only, mới nhất ở TRÊN
│   └── hot.md        # cache ngắn của phiên gần nhất, đọc đầu tiên mỗi phiên
```

**Luồng dùng thực tế**:
- Hỏi "code này hoạt động sao / bug ở đâu" → CodeGraph trả lời trực tiếp.
- Hỏi "vì sao lại làm thế này / quyết định gì đã chọn" → agent đọc `hot.md` → `index.md` → note module cụ thể; nếu cần xem code hiện tại thì quay lại gọi CodeGraph (code có thể đã đổi từ lúc note được viết).
- Sau khi sửa xong việc quan trọng → cập nhật note + thêm dòng vào `log.md` + ghi đè `hot.md`.

## Phần 4 — Lưu ý khi nhân rộng cho cả team

- Mỗi người tự index code trên máy mình (`.codegraph/` không commit vào git — nằm trong `.gitignore`), không có index dùng chung qua mạng.
- Vault Obsidian **có thể chia sẻ chung** nếu team muốn cùng đọc/ghi 1 nguồn "why" — cách đơn giản nhất là để vault là 1 git repo, mỗi người `git clone` về máy rồi trỏ MCP server vào đường dẫn local đó, đồng bộ qua git push/pull như code bình thường.
- Kết hợp CodeGraph + Obsidian theo kiểu cross-reference (note trỏ ngược vào code qua đường dẫn/tên symbol) là cách team này tự tổng hợp từ 2 công cụ riêng lẻ đã được kiểm chứng — không phải 1 chuẩn có sẵn rộng rãi ngoài cộng đồng, nên đánh giá hiệu quả dựa trên trải nghiệm thực tế của team, đừng kỳ vọng tài liệu/hỗ trợ sẵn có từ nơi khác.
