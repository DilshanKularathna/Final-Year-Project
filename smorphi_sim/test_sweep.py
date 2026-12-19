import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path

from sweep import apply_final_params, check_seed_guard, completed_keys, expand_jobs, job_key


class SweepTests(unittest.TestCase):
    def test_reserved_seeds_require_final(self):
        with self.assertRaises(ValueError):
            check_seed_guard([100, 101], final=False)
        check_seed_guard([1, 50, 100], final=False)
        out = StringIO()
        with redirect_stdout(out):
            check_seed_guard([101, 200], final=True)
        self.assertEqual(out.getvalue().count("\n"), 1)

    def test_resume_skips_existing_key(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "runs.csv"
            fields = ["seed", "method", "scenario", "budget", "trigger", "space", "crossing",
                      "w1", "w2", "w3", "k", "lambda", "theta_r"]
            p.write_text(",".join(fields) + "\n1,nearest,random,none,rule,fixed,binary,1,.5,5,1,5,.6\n")
            expected = dict(zip(fields, ["1", "nearest", "random", "none", "rule", "fixed",
                                         "binary", "1", ".5", "5", "1", "5", ".6"]))
            self.assertIn(job_key(expected), completed_keys(p))
            alternate = dict(expected, crossing="avoidable")
            self.assertNotEqual(job_key(expected), job_key(alternate))

    def test_grid_expands_all_requested_parameters(self):
        jobs = expand_jobs({"methods": ["proposed"], "scenarios": ["busy"],
                            "grid": {"w1": [1, 2], "w2": [0.5], "w3": [5],
                                     "k": [1], "lambda": [4], "theta_r": [0.6]}}, [1])
        self.assertEqual(len(jobs), 2)
        self.assertEqual({j["w1"] for j in jobs}, {1, 2})
        self.assertTrue(all(k in jobs[0] for k in ("w1", "w2", "w3", "k", "lambda", "theta_r")))

    def test_setting_crossing_overrides_grid_and_ignored_arms_omit_it(self):
        settings = [
            {"method": "nearest", "trigger": "rule", "space": "fixed", "budget": "none"},
            {"method": "motion", "trigger": "rule", "space": "fixed", "budget": "none"},
            {"method": "proposed", "trigger": "fuzzy", "space": "activity",
             "budget": "none", "crossing": "avoidable"},
        ]
        jobs = expand_jobs({"scenarios": ["busy"], "settings": settings,
                            "grid": {"crossing": ["binary"]}}, [1])
        self.assertNotIn("crossing", jobs[0])
        self.assertNotIn("crossing", jobs[1])
        self.assertEqual(jobs[2]["crossing"], "avoidable")

    def test_final_params_preserve_arms_and_only_override_proposed(self):
        jobs = [
            {"method": "nearest", "crossing": None, "w2": 0.5},
            {"method": "motion", "crossing": None, "w2": 0.5},
            {"method": "proposed", "crossing": "binary", "w2": 0.5},
            {"method": "proposed", "crossing": "avoidable", "w2": 0.5},
        ]
        result = apply_final_params(jobs, {"method": "motion", "params": {"w2": 0.9, "k": 2}})
        self.assertEqual([j["method"] for j in result], ["nearest", "motion", "proposed", "proposed"])
        self.assertEqual([j["crossing"] for j in result], [None, None, "binary", "avoidable"])
        self.assertEqual([j["w2"] for j in result], [0.5, 0.5, 0.9, 0.9])
        self.assertEqual([j.get("k") for j in result], [None, None, 2, 2])


if __name__ == "__main__":
    unittest.main()
