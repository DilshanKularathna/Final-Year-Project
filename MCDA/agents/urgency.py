from agents.base import BaseEvaluatorAgent
from models import CandidateAction, EnvironmentContext


class UrgencyAgent(BaseEvaluatorAgent):
    """Evaluates schedule pressure and order SLA deadlines."""

    def __init__(self):
        super().__init__(name="Urgency Agent", criterion_key="urgency")

    def evaluate(
        self, action: CandidateAction, context: EnvironmentContext
    ) -> float:
        total_delay = action.detour_time_sec + action.estimated_travel_time_sec
        if action.speed_m_s == 0.0:
            total_delay += 15.0  # Delay penalty for standing still

        time_margin = context.order_deadline_sec - total_delay
        if time_margin <= 0:
            return 0.0

        return max(0.0, min(1.0, time_margin / context.order_deadline_sec))
