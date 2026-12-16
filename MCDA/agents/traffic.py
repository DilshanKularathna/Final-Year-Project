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

        # Score flow relative to this robot's configured top speed. This lets
        # nominal cruise outrank slow motion when safety and route risk permit.
        speed_ratio = max(
            0.0,
            min(1.0, action.speed_m_s / max(context.robot_max_speed_m_s, 1e-6)),
        )
        return 0.35 + 0.55 * speed_ratio
