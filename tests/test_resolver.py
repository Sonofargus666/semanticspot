import unittest
from pathlib import Path
from semantic_spot.resolver import GoalResolver

MAP_PATH = Path(__file__).resolve().parents[1] / "config" / "factory_map.json"

class GoalResolverTests(unittest.TestCase):
    def setUp(self):
        self.resolver = GoalResolver(MAP_PATH)

    def test_ambiguous_inspection_requires_clarification(self):
        result = self.resolver.resolve("Go to the inspection station")
        self.assertEqual(result.status, "ambiguous")
        self.assertIsNone(result.goal)
        self.assertEqual(len(result.candidate_ids), 2)

    def test_landmark_disambiguation(self):
        result = self.resolver.resolve("Go to the inspection station near the red machine")
        self.assertEqual(result.status, "resolved")
        self.assertEqual(result.goal["station_id"], "inspection_a")

    def test_clarification_by_number(self):
        self.resolver.resolve("Go to the inspection station")
        result = self.resolver.resolve("2")
        self.assertEqual(result.goal["station_id"], "inspection_b")

    def test_clarification_by_landmark(self):
        self.resolver.resolve("Go to the inspection station")
        result = self.resolver.resolve("near the blue cabinet")
        self.assertEqual(result.goal["station_id"], "inspection_b")

    def test_unique_destination(self):
        result = self.resolver.resolve("Go to the charging dock")
        self.assertEqual(result.goal["station_id"], "charging_a")

    def test_unknown_destination_no_goal(self):
        result = self.resolver.resolve("Go to the cafeteria")
        self.assertEqual(result.status, "not_found")
        self.assertIsNone(result.goal)

    def test_unknown_matching_qualifier_no_goal(self):
        result = self.resolver.resolve("Go to the inspection station near the green shelf")
        self.assertEqual(result.status, "not_found")
        self.assertIsNone(result.goal)

    def test_area_disambiguation(self):
        result = self.resolver.resolve("Go to the inspection station in the south")
        self.assertEqual(result.goal["station_id"], "inspection_b")

    def test_invalid_clarification_keeps_candidates(self):
        self.resolver.resolve("Go to the inspection station")
        result = self.resolver.resolve("3")
        self.assertEqual(result.status, "ambiguous")
        self.assertIsNone(result.goal)

if __name__ == "__main__":
    unittest.main()
