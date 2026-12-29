import unittest
import zipfile
from pathlib import Path
from tempfile import TemporaryDirectory

from scripts.build_release import create_release_zip, sha256_file, write_checksums


class BuildReleaseTests(unittest.TestCase):
    def test_sha256_file(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "sample.txt"
            path.write_text("abc", encoding="utf-8")
            digest = sha256_file(path)
        self.assertEqual(
            digest,
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        )

    def test_write_checksums_excludes_checksum_file(self):
        with TemporaryDirectory() as temp_dir:
            artifact_dir = Path(temp_dir) / "ws302-reader-v2.8-test"
            artifact_dir.mkdir()
            (artifact_dir / "VERSION").write_text("v2.8\n", encoding="utf-8")
            (artifact_dir / "README.md").write_text("readme\n", encoding="utf-8")
            checksum_path = write_checksums(artifact_dir)
            text = checksum_path.read_text(encoding="utf-8")

        self.assertIn("VERSION", text)
        self.assertIn("README.md", text)
        self.assertNotIn("SHA256SUMS.txt", text)

    def test_create_release_zip_keeps_artifact_directory_prefix(self):
        with TemporaryDirectory() as temp_dir:
            artifact_dir = Path(temp_dir) / "ws302-reader-v2.8-test"
            artifact_dir.mkdir()
            (artifact_dir / "VERSION").write_text("v2.8\n", encoding="utf-8")
            write_checksums(artifact_dir)
            zip_path = Path(temp_dir) / "ws302-reader-v2.8-test.zip"
            create_release_zip(artifact_dir, zip_path)

            with zipfile.ZipFile(zip_path) as archive:
                names = sorted(archive.namelist())

        self.assertEqual(
            names,
            [
                "ws302-reader-v2.8-test/SHA256SUMS.txt",
                "ws302-reader-v2.8-test/VERSION",
            ],
        )


if __name__ == "__main__":
    unittest.main()
