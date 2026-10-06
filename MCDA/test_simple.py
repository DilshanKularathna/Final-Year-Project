from agents import SafetyAgent, TrafficAgent, UrgencyAgent
from arbiter import MCDMArbiterNode
from graph import WarehouseDecisionGraph
from models import CandidateAction, CriteriaWeights, EnvironmentContext


def test_safety_agent():
    agent = SafetyAgent()
    context = EnvironmentContext(
        human_distance_m=0.5,
        is_human_facing_robot=True,
        order_deadline_sec=30.0,
        alt_aisle_blocked=False,
    )
    stop_action = CandidateAction(
        action_id="OPT_STOP",
        name="Emergency Stop",
        speed_m_s=0.0,
        detour_time_sec=0.0,
    )

    score = agent.evaluate(stop_action, context)
    assert score == 1.0, f"Expected 1.0 for emergency stop, got {score}"
    print(" [PASS] SafetyAgent: Full stop returns maximum safety score (1.0)")


def test_weight_validation():
    try:
        # Invalid weights that sum to 1.5 instead of 1.0
        invalid_weights = CriteriaWeights(safety=0.8, urgency=0.5, traffic=0.2)
        MCDMArbiterNode(invalid_weights)
        assert False, "Should have raised a ValueError for invalid weights"
    except ValueError:
        print(" [PASS] MCDMArbiterNode: Correctly rejects invalid weights")


def test_safety_agent_accounts_for_route_risk():
    agent = SafetyAgent()
    context = EnvironmentContext(
        human_distance_m=4.0,
        is_human_facing_robot=True,
        order_deadline_sec=45.0,
        alt_aisle_blocked=False,
    )
    clear = CandidateAction("CLEAR", "Clear route", 0.4, 0.0, route_risk=0.0)
    risky = CandidateAction("RISKY", "Risky route", 0.4, 0.0, route_risk=0.8)
    assert agent.evaluate(risky, context) < agent.evaluate(clear, context)
    print(" [PASS] SafetyAgent: Higher MoD route risk lowers moving-action safety")


def test_decision_graph_unaware_human_selects_stop():
    """When a worker's back is turned, high safety weighting favors stopping."""
    context = EnvironmentContext(
        human_distance_m=2.2,
        is_human_facing_robot=False,  # Unaware worker
        order_deadline_sec=45.0,
        alt_aisle_blocked=False,
    )
    actions = [
        CandidateAction(
            "OPT_STOP", "Emergency Stop", speed_m_s=0.0, detour_time_sec=0.0
        ),
        CandidateAction(
            "OPT_SLOW", "Slow Creep", speed_m_s=0.4, detour_time_sec=2.0
        ),
    ]

    graph = WarehouseDecisionGraph()
    graph.register_agent(SafetyAgent())
    graph.register_agent(UrgencyAgent())
    graph.register_agent(TrafficAgent())

    winner = graph.execute(context, actions)
    assert (
        winner.action.action_id == "OPT_STOP"
    ), f"Expected OPT_STOP due to unaware human penalty, got {winner.action.action_id}"
    print(
        " [PASS] DecisionGraph: Correctly selects OPT_STOP when worker is unaware"
    )


def test_decision_graph_aware_human_selects_slow():
    """When the worker is aware and facing the robot, slow creep becomes optimal."""
    context = EnvironmentContext(
        human_distance_m=3.5,
        is_human_facing_robot=True,  # Aware worker
        order_deadline_sec=20.0,  # Tight deadline
        alt_aisle_blocked=False,
    )
    actions = [
        CandidateAction(
            "OPT_STOP", "Emergency Stop", speed_m_s=0.0, detour_time_sec=0.0
        ),
        CandidateAction(
            "OPT_SLOW", "Slow Creep", speed_m_s=0.4, detour_time_sec=2.0
        ),
    ]

    graph = WarehouseDecisionGraph()
    graph.register_agent(SafetyAgent())
    graph.register_agent(UrgencyAgent())
    graph.register_agent(TrafficAgent())

    winner = graph.execute(context, actions)
    assert (
        winner.action.action_id == "OPT_SLOW"
    ), f"Expected OPT_SLOW when human is facing robot, got {winner.action.action_id}"
    print(
        " [PASS] DecisionGraph: Correctly selects OPT_SLOW when worker is aware & deadline is tight"
    )


if __name__ == "__main__":
    print("\n--- RUNNING SIMPLE TESTS ---")
    test_safety_agent()
    test_weight_validation()
    test_safety_agent_accounts_for_route_risk()
    test_decision_graph_unaware_human_selects_stop()
    test_decision_graph_aware_human_selects_slow()
    print("\nAll simple tests passed successfully!\n")
