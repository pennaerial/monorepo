import os
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

import check_pennair_docs as docs


class RecordRequirements(unittest.TestCase):
    def test_firmware(self):
        for path in (
            "payload_controller/components/drivers/camera/camera.cpp",
            "ros_ws/src/sae/payload/config/apriltag_map.yaml",
            "ros_ws/src/sae/drone_costmap/src/drone_costmap.cpp",
            "gz-models/worlds/payload_aircraft.sdf",
            "gz-models/models/advanced_aircraft/model.sdf",
        ):
            with self.subTest(path=path):
                self.assertEqual(docs.required_records(path), {docs.BEHAVIOR, docs.INVENTORY})

    def test_tests(self):
        for path in (
            "payload_controller/tests/mission.cpp",
            "ros_ws/src/sae/payload/test/test_costmap.py",
            "ci/test_payload_scene.py",
        ):
            with self.subTest(path=path):
                self.assertEqual(docs.required_records(path), {docs.BEHAVIOR})

    def test_unrelated(self):
        for path in (
            "payload_controller/README.md",
            "ros_ws/src/common/vehicle.cpp",
            "ci/test_pennair_docs.py",
            ".github/workflows/pennair-docs.yml",
        ):
            with self.subTest(path=path):
                self.assertFalse(docs.required_records(path))


class GitChanges(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(directory.name)
        docs.git("init", "-q")
        docs.git("config", "core.autocrlf", "false")
        Path("records").mkdir()
        Path("payload_controller").mkdir()
        self.controller = Path("payload_controller/camera.cpp")
        self.controller.write_text("original")
        self.map = Path(docs.BEHAVIOR)
        self.map.write_text("landing path")
        self.inventory = Path(docs.INVENTORY)
        self.inventory.write_text("original change")
        self.base = self.snapshot()
        self.output = StringIO()

    def check(self, *args):
        with redirect_stdout(self.output):
            return docs.check(*args)

    def snapshot(self):
        docs.git("add", ".")
        return docs.git("write-tree").decode().strip()

    def test_untracked_test_needs_only_map(self):
        Path("payload_controller/CameraTest.cpp").write_text("check")
        self.assertEqual(self.check(self.base), 1)
        self.assertIn(docs.BEHAVIOR, self.output.getvalue())
        self.assertNotIn(docs.INVENTORY, self.output.getvalue())
        self.map.write_text("landing test")
        self.assertEqual(self.check(self.base), 0)

    def test_rename_out_of_firmware_counts_as_deletion(self):
        self.controller.rename("elsewhere.cpp")
        self.snapshot()
        self.assertEqual(self.check(self.base), 1)
        for path in docs.RECORDS:
            self.assertIn(path, self.output.getvalue())

    def test_working_tree_edits_do_not_count_for_pr(self):
        self.controller.write_text("changed")
        self.inventory.write_text("new rationale")
        self.map.write_text("landing   path\n")
        head = self.snapshot()
        self.map.write_text("new path")
        self.assertEqual(self.check(self.base, head), 1)
        self.assertEqual(self.check(self.base), 0)
        self.assertEqual(self.check(self.base, self.snapshot()), 0)

    def test_removed_or_blank_record_cannot_be_exempted(self):
        self.controller.unlink()
        self.map.unlink()
        self.inventory.write_text("  ")
        with patch.object(docs, "approved_by") as approval:
            self.assertEqual(self.check(self.base, self.snapshot(), {"number": 1}), 1)
            approval.assert_not_called()

    def test_docs_only_does_not_require_other_record(self):
        self.inventory.write_text("clarification")
        self.assertEqual(self.check(self.base, self.snapshot()), 0)


class ReviewExceptions(unittest.TestCase):
    pr = {"number": 7, "user": {"id": 1}, "head": {"sha": "current"}}
    approval = {
        "user": {"id": 2, "type": "User", "login": "reviewer"},
        "commit_id": "current",
        "state": "APPROVED",
        "body": "Reviewed.\r\nDocs-exempt: Renamed a local variable only.",
    }

    def test_approval_on_later_page(self):
        with patch.dict(os.environ, GITHUB_REPOSITORY="owner/project"):
            with patch.object(
                docs, "github", side_effect=[[[], [self.approval]], {"permission": "write"}]
            ) as api:
                self.assertEqual(docs.approved_by(self.pr), "reviewer")
                api.assert_called_with("repos/owner/project/collaborators/reviewer/permission")

    def test_ineligible_reviews(self):
        for change in (
            {"user": {"id": 1, "type": "User"}},
            {"user": {"id": 3, "type": "Bot"}},
            {"state": "COMMENTED"},
            {"state": "CHANGES_REQUESTED"},
            {"state": "DISMISSED"},
            {"commit_id": "old"},
            {"body": "Docs-exempt:  \nLooks good"},
            {"body": None},
        ):
            with self.subTest(change=change):
                permission = Mock(return_value="admin")
                review = dict(self.approval, **change)
                self.assertIsNone(docs.reviewer_exemption(self.pr, [review], permission))
                permission.assert_not_called()

    def test_reader_cannot_exempt(self):
        self.assertIsNone(docs.reviewer_exemption(self.pr, [self.approval], lambda login: "read"))

    def test_reviewer_withdraws_approval(self):
        for state in ("CHANGES_REQUESTED", "DISMISSED"):
            reviews = [self.approval, dict(self.approval, state=state)]
            self.assertIsNone(docs.reviewer_exemption(self.pr, reviews, lambda login: "write"))


if __name__ == "__main__":
    unittest.main()
