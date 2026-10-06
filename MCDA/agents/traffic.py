from agents.base import BaseEvaluatorAgent
from models import CandidateAction, EnvironmentContext


class TrafficAgent(BaseEvaluatorAgent):
    """Evaluates aisle congestion and bottleneck avoidance."""

    def __init__(self):
        super().__init__(name="Traffic Agent", criterion_key="traffic")

    def evaluate(
        self, action: CandidateAction, context: EnvironmentContext
    ) -> float:
        if action.speed_m_s == 0.0:
            return 0.2  # Stopping in an active aisle blocks behind-traffic

        if "DETOUR" in action.action_id and context.alt_aisle_blocked:
            return 0.0  # Rerouting to a blocked aisle is invalid

        return 0.9 if action.speed_m_s > 0.5 else 0.5