"""Regressions for answering a different data scope or an unrelated duration."""
import os
import unittest
from unittest.mock import patch

from .agent import answer


class ScopeTests(unittest.TestCase):
    def test_reject_without_querying_a_different_measurement(self):
        scope = {"source": "demo", "exp_tag": "baseline_sim", "run_id": None, "mode": "sim"}
        questions = [
            "real에서 기록한 실패 코드를 알려줘.",
            "dev_test와 baseline_sim을 비교해줘.",
            "run_id: robot_3의 불량은 몇 건?",
            "조명의 스위치가 가장 오래 켜졌던 시간은?",
        ]
        with patch.dict(os.environ, {}, clear=True):
            for question in questions:
                with self.subTest(question=question):
                    result = answer(question, scope=scope, version="1", load_facts=lambda: self.fail("queried"))
                    self.assertEqual(result["metrics"], ["unsupported"])
                    self.assertFalse(result["evidence"])

    def test_explicit_process_question_with_no_observations(self):
        facts = {"record_count": 0, "event_count": 0}
        with patch.dict(os.environ, {}, clear=True):
            result = answer("어느 공정이 오래 걸렸어?", scope={"mode": "sim"},
                            version="1", load_facts=lambda: facts)
        self.assertEqual(result["metrics"], ["bottleneck"])
        self.assertFalse(result["evidence"])


if __name__ == "__main__":
    unittest.main()
