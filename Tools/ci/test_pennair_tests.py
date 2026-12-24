from contextlib import redirect_stdout
from io import StringIO
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import check_pennair_tests as checks


class RegressionReports(unittest.TestCase):
    def setUp(self):
        workspace = TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.root = Path(workspace.name)
        self.report = self.root / "unit-PositionSmoothing.xml"

    def test_requirements_follow_target_branch_and_available_tests(self):
        flight = checks.required_suites("advanced/flight", self.root)
        self.assertEqual(set(flight), {
            "unit-PositionSmoothing", "unit-RunwayTakeoffRotation", "unit-VtolRunwayStart",
            "unit-TransitionHeadingSettling", "functional-TailsitterFrame",
        })
        self.assertEqual(flight["unit-PositionSmoothing"], checks.DESCENT_CASE)
        self.assertEqual(checks.required_suites("pennair-main", self.root), {"unit-PositionSmoothing": None})
        source = self.root / checks.FLIGHT_SUITES["functional-TailsitterFrame"]
        source.parent.mkdir(parents=True)
        source.touch()
        self.assertEqual(set(checks.required_suites("research", self.root)),
                         {"unit-PositionSmoothing", "functional-TailsitterFrame"})

    def test_missing_empty_and_broken_reports_fail(self):
        self.assertFalse(checks.check_report(self.report, None)[1])
        for xml in ("<testsuites/>", "<testsuite>"):
            with self.subTest(xml=xml):
                self.report.write_text(xml)
                self.assertFalse(checks.check_report(self.report, None)[1])

    def test_incomplete_or_unsuccessful_cases_fail(self):
        for case in (
            '<testcase status="notrun" result="suppressed"/>',
            '<testcase status="run" result="skipped"/>',
            '<testcase status="run" result="completed"><skipped/></testcase>',
            '<testcase status="run" result="completed"><failure/></testcase>',
            '<testcase status="run" result="completed"><error/></testcase>',
        ):
            with self.subTest(case=case):
                self.report.write_text(f'<testsuite><testcase status="run" result="completed"/>{case}</testsuite>')
                self.assertFalse(checks.check_report(self.report, None)[1])

    def test_flight_summary_and_missing_descent(self):
        summary = self.root / "summary.md"
        env = {"GITHUB_BASE_REF": "advanced/flight", "GITHUB_STEP_SUMMARY": str(summary)}
        passing = '<testsuite><testcase status="run" result="completed" {}/></testsuite>'
        for suite in checks.FLIGHT_SUITES:
            (self.root / f"{suite}.xml").write_text(passing.format('name="example"'))
        self.report.write_text(passing.format(
            'classname="PositionSmoothingTest" name="landDescentProgressesWhileHorizontalReferenceIsFrozen"'))
        with patch.dict(os.environ, env), patch.object(sys, "argv", ["check", str(self.root)]), redirect_stdout(StringIO()):
            self.assertEqual(checks.main(), 0)
            self.assertEqual(summary.read_text().count("**PASS**"), 5)
            self.report.write_text(passing.format('name="unrelated"'))
            (self.root / "functional-TailsitterFrame.xml").unlink()
            self.assertEqual(checks.main(), 1)
            self.assertIn(checks.DESCENT_CASE, summary.read_text())
            self.assertIn("functional-TailsitterFrame | **FAIL** Missing test report", summary.read_text())


if __name__ == "__main__":
    unittest.main()
