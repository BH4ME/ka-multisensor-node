import unittest

from scripts.verify_reporting_control import evaluate_sample


def _sample(*, sequence=2, present_modules_mask=0, gas_co_ppm=None):
    telemetry = {
        "error_flags": 0,
        "time_valid": True,
        "sequence": sequence,
        "cycle_active": False,
        "power_domain_mask": 0,
        "present_modules_mask": present_modules_mask,
        "gas_co_ppm": gas_co_ppm,
    }
    status = {
        "error_flags": 0,
        "time_valid": True,
        "cycle_active": False,
        "power_domain_mask": 0,
    }
    return telemetry, status


class ReportingControlTests(unittest.TestCase):
    def test_schedule_dependent_fields_are_observed_without_rejecting_cadence(self):
        telemetry, status = _sample(
            present_modules_mask=1 << 4,
            gas_co_ppm=None,
        )

        result = evaluate_sample(
            telemetry,
            status,
            previous_sequence=1,
            sequence_gap=5.0,
            expected_interval_s=5,
        )

        self.assertTrue(result["accepted"])
        self.assertEqual(result["missing_fields"], ["gas_co_ppm"])
        self.assertFalse(result["required_present_fields"])

    def test_strict_present_field_mode_rejects_invalid_module_value(self):
        telemetry, status = _sample(
            present_modules_mask=1 << 4,
            gas_co_ppm=None,
        )

        result = evaluate_sample(
            telemetry,
            status,
            previous_sequence=1,
            sequence_gap=5.0,
            expected_interval_s=5,
            require_present_fields=True,
        )

        self.assertFalse(result["accepted"])
        self.assertIn("missing_fields=gas_co_ppm", result["reasons"])

    def test_report_cadence_still_fails_when_gap_is_out_of_range(self):
        telemetry, status = _sample()

        result = evaluate_sample(
            telemetry,
            status,
            previous_sequence=1,
            sequence_gap=20.0,
            expected_interval_s=5,
        )

        self.assertFalse(result["accepted"])
        self.assertTrue(
            any(reason.startswith("report_gap_out_of_range=") for reason in result["reasons"])
        )


if __name__ == "__main__":
    unittest.main()
