import unittest

from tools.morning_study import POLICIES, summarize


class MorningStudyTests(unittest.TestCase):
  def setUp(self):
    self.rows = [
      dict(seed=seed, policy=policy, train_id=ident, train_type=kind,
           input_s=seed * 10, arrival_s=delay)
      for seed in (11, 12)
      for ident, kind, delays in (("K", "KTX", (80, 60, 10)), ("G", "GYEONGUI", (0, 0, 10)))
      for policy, delay in zip(POLICIES, delays)
    ]

  def test_delay_changes_are_per_train_and_paired(self):
    results = {(r["seed"], r["train_type"]): r for r in summarize(self.rows)}
    self.assertEqual(results[11, "KTX"]["ws_change_s"], -50)
    self.assertEqual(results[12, "GYEONGUI"]["ws_change_s"], 10)
    self.assertEqual(results["all", "all"]["count"], 4)
    self.assertEqual(results["all", "all"]["overall_change_s"], -30)
    self.assertEqual(results["all", "all"]["input_s"], 115)

  def test_reject_unmatched_inputs(self):
    with self.assertRaises(ValueError):
      summarize(self.rows[:-1])
    with self.assertRaises(ValueError):
      summarize(self.rows + [self.rows[0]])
    self.rows[0]["input_s"] += 1
    with self.assertRaises(ValueError):
      summarize(self.rows)
