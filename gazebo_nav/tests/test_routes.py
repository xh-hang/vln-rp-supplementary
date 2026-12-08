import unittest

from navcore.routes import ROUTES


class TestRoutes(unittest.TestCase):
    def test_six_routes(self):
        self.assertEqual(len(ROUTES), 6)

    def test_all_flat_18(self):
        self.assertEqual(sum(len(r["episode_ids"]) for r in ROUTES), 18)


if __name__ == "__main__":
    unittest.main()
