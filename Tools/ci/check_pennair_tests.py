import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


RUNWAY = Path("src/modules/fw_mode_manager/runway_takeoff")
FLIGHT_SUITES = {
    "unit-RunwayTakeoffRotation": RUNWAY / "RunwayTakeoffRotationTest.cpp",
    "unit-VtolRunwayStart": RUNWAY / "VtolRunwayStartTest.cpp",
    "unit-TransitionHeadingSettling": Path("src/modules/navigator/TransitionHeadingSettlingTest.cpp"),
    "functional-TailsitterFrame": Path("src/modules/fw_att_control/TailsitterFrameTest.cpp"),
}
DESCENT_CASE = "PositionSmoothingTest.landDescentProgressesWhileHorizontalReferenceIsFrozen"


def required_suites(base_branch, root):
    flight = base_branch == "advanced/flight"
    suites = {"unit-PositionSmoothing": DESCENT_CASE if flight else None}
    for suite, source in FLIGHT_SUITES.items():
        if flight or (root / source).is_file():
            suites[suite] = None
    return suites


def check_report(path, required_case):
    try:
        cases = ET.parse(path).findall(".//testcase")
    except FileNotFoundError:
        return "Missing test report", False
    except (ET.ParseError, OSError):
        return "Unreadable test report", False

    if not cases:
        return "No tests ran", False
    passed = [
        f"{case.get('classname')}.{case.get('name')}"
        for case in cases
        if case.get("status") == "run" and case.get("result") == "completed"
        and all(case.find(tag) is None for tag in ("failure", "error", "skipped"))
    ]
    if required_case and required_case not in passed:
        return f"{required_case} missing or failed", False
    return f"{len(passed)} of {len(cases)} passed", len(passed) == len(cases)


def main():
    directory = Path(sys.argv[1])
    suites = required_suites(os.environ["GITHUB_BASE_REF"], Path.cwd())
    results = ["### Penn AiR regression tests", "", "| Suite | Result |", "|---|---|"]
    success = True
    for suite, required_case in suites.items():
        result, ok = check_report(directory / f"{suite}.xml", required_case)
        status = "PASS" if ok else "FAIL"
        results.append(f"| {suite} | **{status}** {result} |")
        success = success and ok

    summary = "\n".join(results)
    print(summary)
    if "GITHUB_STEP_SUMMARY" in os.environ:
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as output:
            print(summary, file=output)
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
