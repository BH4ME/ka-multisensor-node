import contextlib
import io
import json
import os
import unittest
from argparse import Namespace
from pathlib import Path
from tempfile import TemporaryDirectory

from ws302_reader import cli
from ws302_reader.settings import (
    ReaderSettings,
    default_config_path,
    load_settings,
    save_settings,
    settings_from_dict,
    update_settings,
)


class SettingsTests(unittest.TestCase):
    def test_save_and_load_settings(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "settings.json"
            settings = ReaderSettings(port="COM7", baud=9600, parity="E", address=1)
            save_settings(settings, path)
            loaded = load_settings(path)
        self.assertEqual(loaded, settings)

    def test_settings_from_dict_validates_ranges(self):
        with self.assertRaises(ValueError):
            settings_from_dict({"address": 248})
        with self.assertRaises(ValueError):
            settings_from_dict({"parity": "X"})

    def test_update_settings_keeps_existing_values(self):
        settings = ReaderSettings(port="COM7", unit="m/s")
        updated = update_settings(settings, {"unit": "km/h", "port": ""})
        self.assertEqual(updated.port, "COM7")
        self.assertEqual(updated.unit, "km/h")

    def test_env_override_controls_default_config_path(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "custom.json"
            old_value = os.environ.get("WS302_READER_CONFIG")
            os.environ["WS302_READER_CONFIG"] = str(path)
            try:
                self.assertEqual(default_config_path(), path)
            finally:
                if old_value is None:
                    os.environ.pop("WS302_READER_CONFIG", None)
                else:
                    os.environ["WS302_READER_CONFIG"] = old_value

    def test_cli_config_set_show_and_reset(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "settings.json"
            old_value = os.environ.get("WS302_READER_CONFIG")
            os.environ["WS302_READER_CONFIG"] = str(path)
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(
                        cli.main(
                            [
                                "config",
                                "set",
                                "--port",
                                "COM7",
                                "--baud",
                                "9600",
                                "--parity",
                                "E",
                                "--address",
                                "1",
                                "--unit",
                                "km/h",
                            ]
                        ),
                        0,
                    )
                self.assertTrue(path.exists())

                buffer = io.StringIO()
                with contextlib.redirect_stdout(buffer):
                    self.assertEqual(cli.main(["config", "show"]), 0)
                shown = json.loads(buffer.getvalue())
                self.assertEqual(shown["port"], "COM7")
                self.assertEqual(shown["unit"], "km/h")

                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(cli.main(["config", "reset"]), 0)
                self.assertFalse(path.exists())
            finally:
                if old_value is None:
                    os.environ.pop("WS302_READER_CONFIG", None)
                else:
                    os.environ["WS302_READER_CONFIG"] = old_value

    def test_reader_args_are_filled_from_saved_settings(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "settings.json"
            old_value = os.environ.get("WS302_READER_CONFIG")
            os.environ["WS302_READER_CONFIG"] = str(path)
            try:
                save_settings(
                    ReaderSettings(
                        port="COM7",
                        baud=19200,
                        parity="N",
                        address=3,
                        count=4,
                        response_wait=0.2,
                        unit="mph",
                        interval=0.5,
                    )
                )
                args = Namespace(
                    port=None,
                    baud=None,
                    parity=None,
                    address=None,
                    count=None,
                    response_wait=None,
                    unit=None,
                    interval=None,
                )
                cli._apply_reader_settings(args)
            finally:
                if old_value is None:
                    os.environ.pop("WS302_READER_CONFIG", None)
                else:
                    os.environ["WS302_READER_CONFIG"] = old_value

        self.assertEqual(args.port, "COM7")
        self.assertEqual(args.baud, 19200)
        self.assertEqual(args.parity, "N")
        self.assertEqual(args.address, 3)
        self.assertEqual(args.count, 4)
        self.assertEqual(args.response_wait, 0.2)
        self.assertEqual(args.unit, "mph")
        self.assertEqual(args.interval, 0.5)


if __name__ == "__main__":
    unittest.main()
