# docs —— 项目文档索引

> 代码版本的快照与回退见 [`../backups/README.md`](../backups/README.md)（`backups/CHANGELOG.md` 里是每一轮的改动索引）。

| 文档 | 内容 | 最近更新 |
|---|---|---|
| [调试记录-小车入库-2026-11-23.md](./调试记录-小车入库-2026-11-23.md) | 小车入库项目的完整调试记录：17 节（故障时间线、根因清单、参数速查表、"能绕圈"代码全量审计、关键代码、编译烧录命令、标定清单、排障清单、检索索引、现象原话附录） | 2026-11-23 |

## 快速查阅

1. **VS Code 里看**：打开对应 `.md` 文件 → `Ctrl+Shift+V` 预览；或 `Ctrl+K` 然后 `V` 分屏预览。
2. **命令行看**：
   ```powershell
   Get-Content 'D:\Github\DS-XS-Test\docs\调试记录-小车入库-2026-11-23.md'
   ```
3. **按关键词查**（推荐，比翻文件快）：
   ```powershell
   Select-String -Path 'D:\Github\DS-XS-Test\docs\*.md' -Pattern 'MOTOR_ANTISPIN_MS' -Context 4,4
   ```
4. **看某一章**（例：参数速查表）：
   ```powershell
   Select-String -Path 'D:\Github\DS-XS-Test\docs\*.md' -Pattern '^## 5\.' -Context 0,60
   ```

## 约定

- 新增调试记录：`docs/调试记录-<模块>-<YYYY-MM-DD>.md`，并在上表追加一行。
- 时间线只追加、不改写历史结论；若结论被推翻，新加一行写「R14：推翻 R12 的判断，原因是……」。
