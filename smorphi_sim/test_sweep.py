import tempfile
import unittest
from pathlib import Path

from sweep import check_seed_guard, completed_keys, expand_jobs, job_key


class SweepTests(unittest.TestCase):
    def test_reserved_seeds_require_final(self):
        with self.assertRaises(ValueError):
            check_seed_guard([100, 101], final=False)
        check_seed_guard([1, 50, 100], final=False)

    def test_resume_skips_existing_key(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "runs.csv"
            fields = ["seed", "method", "scenario", "budget", "trigger", "space", "crossing",
                      "w1", "w2", "w3", "k", "lambda", "theta_r"]
            p.write_text(",".join(fields) + "\n1,nearest,random,none,rule,fixed,binary,1,.5,5,1,5,.6\n")
            expected = dict(zip(fields, ["1", "nearest", "random", "none", "rule", "fixed",
                                         "binary", "1", ".5", "5", "1", "5", ".6"]))
            self.assertIn(job_key(expected), completed_keys(p))

    def test_grid_expands_all_requested_parameters(self):
        jobs = expand_jobs({"methods": ["proposed"], "scenarios": ["busy"],
                            "grid": {"w1": [1, 2], "w2": [0.5], "w3": [5],
                                     "k": [1], "lambda": [4], "theta_r": [0.6]}}, [1])
        self.assertEqual(len(jobs), 2)
        self.assertEqual({j["w1"] for j in jobs}, {1, 2})
        self.assertTrue(all(k in jobs[0] for k in ("w1", "w2", "w3", "k", "lambda", "theta_r")))


if __name__ == "__main__":
    unittest.main()
