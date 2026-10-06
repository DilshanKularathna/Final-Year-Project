from agents import SafetyAgent, TrafficAgent, UrgencyAgent
from graph import WarehouseDecisionGraph
from models import CandidateAction, EnvironmentContext


def main():
    # Environmental setup
    context = EnvironmentContext(
        human_distance_m=2.2,
        is_human_facing_robot=False,
        order_deadline_sec=45.0,
        alt_aisle_blocked=False,
    )

    # Candidate actions from motion/path planner
    actions = [
        CandidateAction(
            action_id="OPT_STOP",
            name="Emergency Stop & Wait",
            speed_m_s=0.0,
            detour_time_sec=0.0,
        ),
        CandidateAction(
            action_id="OPT_SLOW",
            name="Slow Creep (0.4m/s) + Audible Warning",
            speed_m_s=0.4,
            detour_time_sec=2.0,
        ),
        CandidateAction(
            action_id="OPT_DETOUR",
            name="Reroute via Alternate Aisle 4",
            speed_m_s=1.2,
            detour_time_sec=18.0,
        ),
    ]

    # Instantiate decision graph and register evaluators
    graph = WarehouseDecisionGraph()
    graph.register_agent(SafetyAgent())
    graph.register_agent(UrgencyAgent())
    graph.register_agent(TrafficAgent())

    # Execute decision pipeline
    graph.execute(context, actions)


if __name__ == "__main__":
    main()