#!/usr/bin/env python3
"""Offline regression tests for randomized population and evaluation tools."""

from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from io import StringIO
from unittest.mock import patch

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from evaluate_run import summarize  # noqa: E402
import populate_warehouse as population  # noqa: E402
from populate_warehouse import model_radius, polygons_clear, sample_population  # noqa: E402


class Args:
    count = 5
    seed = 123
    map = None
    obstacle_margin = .05
    person_margin = .02
    robot_clearance = .5
    robot = [100.0, 100.0]
    clustered = False
    cluster_radius = 2.0
    min_separation = .8


class RandomizedTestingTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def model(self, name, x=.4, y=.2):
        directory = self.root / name
        directory.mkdir()
        sdf = directory / "model.sdf"
        sdf.write_text(
            '<sdf version="1.9"><model name="person"><link name="body">'
            '<collision name="body"><geometry><box><size>'
            f'{x} {y} 1.8</size></box></geometry></collision>'
            '</link></model></sdf>')
        return sdf

    def warehouse_map(self):
        image = self.root / "map.pgm"
        Image.new("L", (100, 100), 255).save(image)
        yaml = self.root / "map.yaml"
        yaml.write_text("image: map.pgm\nmode: trinary\nresolution: 0.1\n"
                        "origin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.1\n")
        return yaml

    def test_collision_box_radius(self):
        self.assertAlmostEqual(model_radius(self.model("box", .76, .33)),
                               ((.76 / 2) ** 2 + (.33 / 2) ** 2) ** .5)
        box = [(-.38, -.165), (.38, -.165), (.38, .165), (-.38, .165)]
        shifted = [(x, y + .4) for x, y in box]
        self.assertTrue(polygons_clear(box, shifted, .05))
        self.assertFalse(polygons_clear(box, shifted, .08))

    def test_sampling_is_reproducible_and_separated(self):
        args = Args()
        args.map = self.warehouse_map()
        models = {"MaleVisitorOnPhone": self.model("male"),
                  "casual_female": self.model("female")}
        _, first, _ = sample_population(args, models)
        _, second, _ = sample_population(args, models)
        self.assertEqual([item.record() for item in first], [item.record() for item in second])
        for index, person in enumerate(first):
            for other in first[index + 1:]:
                distance = ((person.x - other.x) ** 2 + (person.y - other.y) ** 2) ** .5
                self.assertGreaterEqual(distance, args.min_separation)

    def test_evaluation_metrics_and_duplicate(self):
        log = """Saved runtime start (0, 0, yaw 0), visiting 1 waypoints
Waypoint 1 visited, observed 2/2 headings
Return offset from start: 0.120 m
Search finished: visited=1 planned=1 incomplete=0 headings=2 action_failures=0 return=succeeded sim=12.00 s wall=13.00 s
Perception: arrays=20 nonempty=5 confirmed=3 tentative=1 pending=0
Confirmed person 10: (0.10, 0.00, 1.0), observations=3
Confirmed person 11: (0.20, 0.00, 1.0), observations=2
Confirmed person 12: (8.00, 8.00, 1.0), observations=4
"""
        truth = [{"name": "a", "xy_m": [0.0, 0.0]}, {"name": "b", "xy_m": [4.0, 4.0]}]
        result = summarize(log, truth, gate=1.0)
        metrics = result["evaluation"]
        self.assertEqual((metrics["true_positives"], metrics["false_positives"],
                          metrics["missed_people_count"], metrics["duplicate_track_count"]),
                         (1, 2, 1, 1))
        self.assertEqual(metrics["tentative_track_count"], 1)
        self.assertAlmostEqual(metrics["precision"], 1 / 3, places=6)
        self.assertEqual(result["run"]["return_to_start_accuracy_m"], .12)


class GazeboReliabilityTest(unittest.TestCase):
    name = "cse180_test_person_42_001"
    create = "/world/warehouse/create/blocking"
    remove = "/world/warehouse/remove/blocking"

    def setUp(self):
        sleeper = patch.object(population.time, "sleep")
        sleeper.start()
        self.addCleanup(sleeper.stop)

    @staticmethod
    def result(stdout="", stderr="", code=0):
        return subprocess.CompletedProcess(["gz"], code, stdout, stderr)

    def test_pose_retries_zero_exit_with_missing_model(self):
        valid = (f"Model: [42]\n  - Name: {self.name}\n"
                 "  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n"
                 "    [1.0 -2.0 0]\n    [0 0 0.9]\n")
        with patch.object(population, "run", side_effect=[
                self.result(f"No model named <{self.name}> was found"),
                self.result(valid)]) as run:
            self.assertEqual(population.model_pose(self.name), ([1., -2., 0.], .9))
        self.assertEqual(run.call_count, 2)

    def test_zero_exit_error_or_empty_list_cannot_prove_absence(self):
        with patch.object(population, "run", return_value=self.result(
                "Requesting state for world [warehouse]...", "Service call timed out")):
            with self.assertRaisesRegex(population.CommandError, "exit=0.*Service call timed out"):
                population.model_names()

    def test_requires_affirmative_boolean_service_reply(self):
        for reply in (self.result(""), self.result("data: false"), self.result("data: true", code=1)):
            with self.subTest(reply=reply), patch.object(population, "run", return_value=reply):
                with self.assertRaisesRegex(population.CommandError, "exit=.*stdout="):
                    population.request(self.create, "gz.msgs.EntityFactory", "name: test")

    def test_duplicate_servers_are_rejected(self):
        providers = {"tcp://172.18.0.1:58109", "tcp://172.18.0.1:57285"}
        with patch.object(population, "service_providers", return_value=(providers, "")):
            with self.assertRaisesRegex(population.CommandError, "Multiple Gazebo servers"):
                population.warehouse_provider()

    def test_create_waits_for_presence_and_pose_before_retrying_request(self):
        with patch.object(population, "model_names", return_value={"warehouse"}), \
                patch.object(population, "read_model_names", side_effect=[
                    {"warehouse"}, {self.name}, {self.name}]), \
                patch.object(population, "read_model_pose", side_effect=[
                    population.CommandError("pose temporarily unavailable"), ([1., 2., 0.], .5)]), \
                patch.object(population, "request", return_value="data: true") as request:
            result = population.spawn_entity(self.name, Path("model.sdf"), 1, 2, .5, self.create)
        self.assertEqual(result, ([1., 2., 0.], .5))
        request.assert_called_once()
        self.assertIn("allow_renaming: false", request.call_args[0][2])

    def test_missing_entity_after_successful_replies_retries_then_fails(self):
        with patch.object(population, "model_names", return_value={"warehouse"}), \
                patch.object(population, "read_model_names", return_value={"warehouse"}), \
                patch.object(population, "request", return_value="data: true") as request:
            with self.assertRaisesRegex(population.CommandError, "Could not verify create") as ctx:
                population.spawn_entity(self.name, Path("model.sdf"), 1, 2, .5, self.create)
        self.assertIn("data: true", str(ctx.exception))
        self.assertEqual(request.call_count, population.REQUEST_ATTEMPTS)
        self.assertTrue(all(call == request.call_args for call in request.call_args_list))

    def test_lost_create_reply_with_verified_pose_does_not_create_again(self):
        stderr = StringIO()
        with patch.object(population, "model_names", return_value={"warehouse"}), \
                patch.object(population, "read_model_names", return_value={self.name}), \
                patch.object(population, "read_model_pose", return_value=([1., 2., 0.], .5)), \
                patch.object(population, "request", side_effect=population.CommandError(
                    "exit=0, stderr='Service call timed out'")) as request, \
                patch("sys.stderr", stderr):
            result = population.spawn_entity(self.name, Path("model.sdf"), 1, 2, .5, self.create)
        self.assertEqual(result, ([1., 2., 0.], .5))
        self.assertIn("Service call timed out", stderr.getvalue())
        request.assert_called_once()

    def test_removal_requires_consecutive_valid_absence_observations(self):
        with patch.object(population, "model_names", return_value={self.name}), \
                patch.object(population, "read_model_names", side_effect=[
                    {"warehouse"}, population.CommandError("no state"),
                    {self.name}, {"warehouse"}, {"warehouse"}]), \
                patch.object(population, "request", return_value="data: true") as request:
            self.assertTrue(population.remove_entity(self.name, self.remove))
        request.assert_called_once()

    def test_removal_with_affirmative_reply_but_entity_still_present_fails(self):
        with patch.object(population, "model_names", return_value={self.name}), \
                patch.object(population, "read_model_names", return_value={self.name}), \
                patch.object(population, "request", return_value="data: true") as request:
            with self.assertRaisesRegex(population.CommandError, "Could not verify remove"):
                population.remove_entity(self.name, self.remove)
        self.assertEqual(request.call_count, population.REQUEST_ATTEMPTS)

    def test_clear_keeps_manifest_if_removal_cannot_be_verified(self):
        with tempfile.TemporaryDirectory() as temp:
            args = SimpleNamespace(state=Path(temp) / "current.json")
            population.write_json(args.state, {"spawned": [{"name": self.name}]})
            with patch.object(population, "require_safe_mutation"), \
                    patch.object(population, "mutation_services",
                                 return_value=("server", {"remove": self.remove})), \
                    patch.object(population, "model_names", return_value={self.name}), \
                    patch.object(population, "remove_entity", return_value=True), \
                    patch("builtins.print") as output:
                with self.assertRaisesRegex(population.CommandError, "Clear could not verify"):
                    population.command_clear(args)
            self.assertTrue(args.state.exists())
            output.assert_not_called()

    def test_spawn_failure_rolls_back_unverified_entity_and_preserves_failed_cleanup(self):
        for rollback_fails in (False, True):
            with self.subTest(rollback_fails=rollback_fails), tempfile.TemporaryDirectory() as temp:
                root = Path(temp)
                args = SimpleNamespace(dry_run=False, state=root / "current.json",
                                       output=root / "truth.json", plot=None, resource_root=[],
                                       remove_originals=False, seed=42)
                second = "cse180_test_person_42_002"
                people = [population.Candidate(name, "person", root / "model.sdf", .4, 1, 2, .5)
                          for name in (self.name, second)]
                names = {"warehouse"}

                def create(name, *unused):
                    names.add(name)
                    if name == second:
                        raise population.CommandError("pose not verified")
                    return [1., 2., 0.], .5

                def remove(name, service):
                    if name == second and rollback_fails:
                        raise population.CommandError("remove response was ambiguous")
                    names.remove(name)
                    return True

                with patch.object(population, "require_safe_mutation"), \
                        patch.object(population, "verify_world"), \
                        patch.object(population, "mutation_services",
                                     return_value=("server", {"create": self.create, "remove": self.remove})), \
                        patch.object(population, "find_models", return_value={}), \
                        patch.object(population, "sample_population", return_value=(None, people, [0, 0])), \
                        patch.object(population, "ground_truth", return_value={"population": 2}), \
                        patch.object(population, "model_names", side_effect=lambda: set(names)), \
                        patch.object(population, "spawn_entity", side_effect=create), \
                        patch.object(population, "remove_entity", side_effect=remove) as removal, \
                        patch("builtins.print"):
                    with self.assertRaisesRegex(population.CommandError, "pose not verified") as ctx:
                        population.command_spawn(args)
                self.assertFalse(args.output.exists())
                self.assertEqual([call[0][0] for call in removal.call_args_list], [second, self.name])
                self.assertEqual(args.state.exists(), rollback_fails)
                self.assertEqual(names, {"warehouse", second} if rollback_fails else {"warehouse"})
                expected = "remove response was ambiguous" if rollback_fails else "Rollback verified"
                self.assertIn(expected, str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
