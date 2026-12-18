import tempfile
import unittest
from pathlib import Path

from sweep import check_seed_guard, completed_keys, job_key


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


if __name__ == "__main__":
    unittest.main()
