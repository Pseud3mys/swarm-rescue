from swarm_rescue.solutions.agent_slam.drone import SlamDrone


class MyDroneEval(SlamDrone):
    """
    Evaluation drone class: agent_slam (see agent_slam/README.md), since 2026-12-24.

    The previous agent, `SwarmDrone` (drone.py and the swarm/ package), MUST BE KEPT in the repository: it is the
    fallback and the reference to compare with. To submit it again, inherit from
    `swarm_rescue.solutions.drone.SwarmDrone` here.
    """

    # The bench ignores real time (games run in parallel); in a real evaluation the drones must be home before the
    # map's real time limit.
    USE_WALLTIME = True
