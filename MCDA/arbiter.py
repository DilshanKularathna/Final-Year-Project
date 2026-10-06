from typing import List
from models import ActionEvaluation, CandidateAction, CriteriaWeights


class MCDMArbiterNode:
    """Ranks candidate actions using a Multi-Criteria Weighted Sum model."""

    def __init__(self, weights: CriteriaWeights):
        self.weights = weights
        self.weights.validate()

    def compute_composite_scores(
        self,
        actions: List[CandidateAction],
        evaluations: List[ActionEvaluation],
    ) -> ActionEvaluation:
        """Calculates weighted composite score and identifies the winning action."""
        winning_eval = None
        max_score = -1.0

        weight_map = {
            "safety": self.weights.safety,
            "urgency": self.weights.urgency,
            "traffic": self.weights.traffic,
        }

        for eval_item in evaluations:
            total_score = sum(
                score * weight_map.get(key, 0.0)
                for key, score in eval_item.agent_scores.items()
            )
            eval_item.composite_score = round(total_score, 4)

            if eval_item.composite_score > max_score:
                max_score = eval_item.composite_score
                winning_eval = eval_item

        return winning_eval