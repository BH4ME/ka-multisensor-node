"""从解压目录按 SHA256SUMS.txt 核对原文件。仅用 Python 标准库，不写入磁盘。"""
import hashlib
from pathlib import Path


def check_files(folder):
    manifest = folder / "SHA256SUMS.txt"
    if not manifest.is_file():
        print("没有找到 SHA256SUMS.txt，请先完整解压。")
        return 1

    failed = 0
    count = 0
    for line in manifest.read_text(encoding="utf-8-sig").splitlines():
        if not line:
            continue
        count += 1
        expected, name = line.split("  ", 1)
        file = (folder / name).resolve()
        if not file.is_relative_to(folder) or not file.is_file():
            print("找不到文件", name)
            failed += 1
            continue
        try:
            with file.open("rb") as stream:
                actual = hashlib.file_digest(stream, "sha256").hexdigest()
        except OSError as error:
            print("无法读取", name, error)
            failed += 1
            continue
        if actual != expected:
            print("内容有变化", name)
            failed += 1

    print(f"已核对 {count} 个文件，异常 {failed} 个。新建的文件不在核对范围内。")
    return 1 if failed or count == 0 else 0


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    raise SystemExit(check_files(root))
