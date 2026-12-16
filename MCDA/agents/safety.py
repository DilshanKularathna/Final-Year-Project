from agents.base import BaseEvaluatorAgent
from models import CandidateAction, EnvironmentContext


class SafetyAgent(BaseEvaluatorAgent):
    """Evaluates human collision risk and worker awareness."""

    def __init__(self):
        super().__init__(name="Safety Agent", criterion_key="safety")

    def evaluate(
        self, action: CandidateAction, context: EnvironmentContext
    ) -> float:
        if action.speed_m_s == 0.0:
            return 1.0  # Full stop is always safest

        safety_margin = min(1.0, context.human_distance_m / 5.0)
        reference_speed = max(context.robot_max_speed_m_s, 1e-6)
        speed_factor = max(0.0, 1.0 - (action.speed_m_s / reference_speed))

        score = (safety_margin * 0.6) + (speed_factor * 0.4)

        if not context.is_human_facing_robot:
            score *= 0.8  # Penalty if worker has back turned

        # MoD risk is a normalized [0, 1] estimate derived from observed human
        # presence and recency. Preserve the distance/awareness score while
        # reducing it in historically risky cells. A stop remains maximally safe.
        score *= 1.0 - max(0.0, min(1.0, action.route_risk))
        return max(0.0, min(1.0, score))
