from typing import Tuple

from algorithms import utils
from algorithms.problems import SystemRepairProblem


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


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
        target = problem.controlPosition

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
        target = problem.controlPosition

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
        distToKit = manhattan(position, problem.kitPosition)

        if not pendingSystems:
            # No hay sistemas pendientes: desde el kit solo falta ir a C
            return distToKit + manhattan(problem.kitPosition, problem.controlPosition)
        
        bestTotal = 0
        for system in pendingSystems:
            total = manhattan(problem.kitPosition, system) + manhattan(
                system, problem.controlPosition
            )
            if total > bestTotal:
                bestTotal = total

        return distToKit + bestTotal

    elif pendingSystems:
        
        bestTotal = 0
        for system in pendingSystems:
            total = manhattan(position, system) + manhattan(
                system, problem.controlPosition
            )
            if total > bestTotal:
                bestTotal = total

        return bestTotal

    else:
        # No quedan pendientes: solo falta llegar a C
        return abs(position[0] - problem.controlPosition[0]) + abs(position[1] - problem.controlPosition[1])