from typing import Tuple
from algorithms import utils
from algorithms.problems import SystemRepairProblem


def nullHeuristic(state, problem=None):
    """
    A heuristic function estimates the cost from the current state to the nearest
    goal in the provided SearchProblem.  This heuristic is trivial.
    """
    return 0


def manhattanHeuristic(state, problem):
    """
    The Manhattan distance heuristic.

    Baseline rule for this workshop: estimate the direct distance to the next
    mandatory target:
    - K if the robot does not have the kit yet.
    - the nearest pending T if the robot has the kit and systems remain.
    - C if all systems have been repaired.
    """
    position, hasKit, pendingSystems = state
    target = None
    bestDistance = float("inf")
    if not hasKit:
        target = problem.kitPosition
    elif pendingSystems:
        for system in pendingSystems:
            distance = abs(position[0] - system[0]) + abs(position[1] - system[1])
            if distance < bestDistance:
                bestDistance = distance
                target = system
    else:
        target = problem.controlCenterPosition
    return abs(position[0] - target[0]) + abs(position[1] - target[1])


def euclideanHeuristic(state, problem):
    """
    The Euclidean distance heuristic.

    Baseline rule for this workshop: estimate the direct distance to the next
    mandatory target:
    - K if the robot does not have the kit yet.
    - the nearest pending T if the robot has the kit and systems remain.
    - C if all systems have been repaired.
    """
    position, hasKit, pendingSystems = state
    target = None
    bestDistance = float("inf")
    if not hasKit:
        target = problem.kitPosition
    elif pendingSystems:
        for system in pendingSystems:
            distance = ((position[0] - system[0]) ** 2 + (position[1] - system[1]) ** 2) ** 0.5
            if distance < bestDistance:
                bestDistance = distance
                target = system
    else:
        target = problem.controlCenterPosition
    return ((position[0] - target[0]) ** 2 + (position[1] - target[1]) ** 2) ** 0.5


def systemRepairHeuristic(
    state: Tuple[Tuple, bool, Tuple], problem: SystemRepairProblem
):
    """
    Your heuristic for the SystemRepairProblem.

    state: (position, hasKit, pendingSystems)
    problem: SystemRepairProblem instance

    This must be admissible and preferably consistent.

    Hints:
    - Use problem.heuristicInfo to cache expensive computations
    - Go with some simple heuristics first, then build up to more complex ones
    - Consider the kit, pending systems, and the final return to control center
    - Balance heuristic strength vs. computation time (do experiments!)
    """
    position, hasKit, pendingSystems = state
    if not hasKit:
        # Tramo obligatorio: ir primero por el kit
        distToKit = abs(position[0] - problem.kitPosition[0]) + abs(position[1] - problem.kitPosition[1])

        # Desde el kit, calcular el tramo restante: sistema pendiente mas lejano + regreso a C
        farthestDist = 0
        farthestSystem = None
        for system in pendingSystems:
            dist = abs(problem.kitPosition[0] - system[0]) + abs(problem.kitPosition[1] - system[1])
            if dist > farthestDist:
                farthestDist = dist
                farthestSystem = system

        if farthestSystem is None:
            # No hay sistemas pendientes: desde el kit solo falta ir a C
            return distToKit + abs(problem.kitPosition[0] - problem.controlPosition[0]) + abs(problem.kitPosition[1] - problem.controlPosition[1])

        distToControl = abs(farthestSystem[0] - problem.controlPosition[0]) + abs(farthestSystem[1] - problem.controlPosition[1])
        return distToKit + farthestDist + distToControl

    elif len(pendingSystems) > 0:
        # Ya tiene el kit: sistema pendiente mas lejano + regreso a C
        farthestDist = 0
        farthestSystem = None
        for system in pendingSystems:
            dist = abs(position[0] - system[0]) + abs(position[1] - system[1])
            if dist > farthestDist:
                farthestDist = dist
                farthestSystem = system

        distToControl = abs(farthestSystem[0] - problem.controlPosition[0]) + abs(farthestSystem[1] - problem.controlPosition[1])
        return farthestDist + distToControl

    else:
        # No quedan pendientes: solo falta llegar a C
        return abs(position[0] - problem.controlPosition[0]) + abs(position[1] - problem.controlPosition[1])
    
