"""核查仓库或发布目录中的 Markdown 路径、手册页码和三个 VERSION 文件。"""
from pathlib import Path
from urllib.parse import unquote, urlsplit
import re

root = Path(__file__).resolve().parents[1]
version = (root / "VERSION").read_text(encoding="utf-8-sig").strip()
errors = []
count = 0

for name in ("固件/VERSION", "上位机/源码/VERSION"):
    if (root / name).read_text(encoding="utf-8-sig").strip() != version:
        errors.append(f"{name} 与项目版本 {version} 不同")

for doc in root.rglob("*.md"):
    if set(doc.parts) & {".venv", ".git", "build", "dist", "__pycache__"}:
        continue
    text = doc.read_text(encoding="utf-8-sig")
    for message in re.findall(r"\]\(([^)]+)\)", text):
        link = urlsplit(message)
        if link.scheme or link.netloc:
            continue
        count += 1
        path = (doc.parent / unquote(link.path)).resolve() if link.path else doc
        if not path.is_relative_to(root) or not path.exists():
            errors.append(f"{doc.relative_to(root)} 找不到 {message}")
        elif path.name == "KA工程手册.md" and link.fragment:
            anchor = f'id="{unquote(link.fragment)}"'
            if anchor not in path.read_text(encoding="utf-8"):
                errors.append(f"{doc.relative_to(root)} 页码失效 {message}")

for error in errors:
    print(error)
print(f"{version}，已检查 {count} 个相对链接，发现 {len(errors)} 个问题。")
raise SystemExit(1 if errors else 0)
