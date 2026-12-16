from typing import Dict, List
from agents.base import BaseEvaluatorAgent
from arbiter import MCDMArbiterNode
from models import (
    ActionEvaluation,
    CandidateAction,
    CriteriaWeights,
    EnvironmentContext,
)


class WarehouseDecisionGraph:
    """Orchestrates agent evaluations and executes decision graph workflows."""

    def __init__(self, weights: CriteriaWeights = None):
        self.weights = weights or CriteriaWeights()
        self.arbiter = MCDMArbiterNode(self.weights)
        self.agents: List[BaseEvaluatorAgent] = []
        self.last_evaluations: List[ActionEvaluation] = []
        self.last_context: EnvironmentContext = None

    def register_agent(self, agent: BaseEvaluatorAgent) -> None:
        """Registers a new evaluation node into the graph dynamically."""
        self.agents.append(agent)

    def execute(
        self, context: EnvironmentContext, actions: List[CandidateAction],
        log: bool = True,
    ) -> ActionEvaluation:
        """Runs the complete decision graph pipeline."""
        if log:
            self._log_header(context)

        # Step 1: Execute all registered evaluator agents
        evaluations: List[ActionEvaluation] = []
        if log:
            print("--- [NODE 2: PARALLEL AGENT EVALUATIONS] ---")

        for action in actions:
            agent_scores = {}
            for agent in self.agents:
                score = agent.evaluate(action, context)
                agent_scores[agent.criterion_key] = score

            eval_item = ActionEvaluation(
                action=action, agent_scores=agent_scores
            )
            evaluations.append(eval_item)
            if log:
                self._log_action_eval(action, agent_scores)

        # Step 2: Pass scores to MCDM Arbiter Node
        winning_eval = self.arbiter.compute_composite_scores(
            actions, evaluations
        )
        self.last_evaluations = evaluations
        self.last_context = context

        # Step 3: Log decision output
        if log:
            self._log_decision(evaluations, winning_eval)
        return winning_eval

    def _log_header(self, context: EnvironmentContext) -> None:
        print("=" * 65)
        print(" [GRAPH TRIGGER]: Event Detected -> Human in Aisle")
        print("=" * 65)
        print(
            f" Context: Human Distance = {context.human_distance_m}m | Facing Robot = {context.is_human_facing_robot}"
        )
        print(f" Context: Order Deadline = {context.order_deadline_sec}s\n")

    def _log_action_eval(
        self, action: CandidateAction, scores: Dict[str, float]
    ) -> None:
        print(f"Action '{action.name}':")
        for agent in self.agents:
            val = scores[agent.criterion_key]
            print(f"  - {agent.name:<15} Score: {val:.2f}")

    def _log_decision(
        self, evaluations: List[ActionEvaluation], winner: ActionEvaluation
    ) -> None:
        print("\n--- [NODE 3: MCDM ARBITER SCORING] ---")
        for item in evaluations:
            print(
                f" Option '{item.action.action_id}': Composite Score = {item.composite_score}"
            )

        print("\n--- [NODE 4: ACTION DISPATCH EXECUTION] ---")
        print(f" WINNING ACTION SELECTED: {winner.action.name}")
        print(
            f" Executing Speed: {winner.action.speed_m_s} m/s | Detour Delay: {winner.action.detour_time_sec}s"
        )
        print("=" * 65)
