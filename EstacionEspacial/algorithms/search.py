from algorithms.problems import SearchProblem
import algorithms.utils as utils
from world.game import Directions
from algorithms.heuristics import nullHeuristic


def tinyDiagnosticSearch(problem: SearchProblem):
    """
    Returns a hard-coded sequence of moves for the tinyDiagnostic layout.
    For any other station layout, the sequence of moves will be incorrect.
    """
    s = Directions.SOUTH
    e = Directions.EAST
    return [s, e, s, e, e, e, e, s, e, e, s, s, e, s, s, e, s, e, e, e, e, e, e, e]


def depthFirstSearch(problem: SearchProblem):
    """
    Search the deepest nodes in the search tree first.

    Your search algorithm needs to return a list of actions that reaches the
    goal. Make sure to implement a graph search algorithm.

    To get started, you might want to try some of these simple commands to
    understand the search problem that is being passed in:

    print("Start:", problem.getStartState())
    print("Is the start a goal?", problem.isGoalState(problem.getStartState()))
    print("Start's successors:", problem.getSuccessors(problem.getStartState()))
    """
    # TODO: Add your code here
    
    frontera = utils.Stack()
    EstadoInicial = problem.getStartState()
    frontera.push((EstadoInicial, []))
    visitado = set()
    while not frontera.isEmpty():
        estado, acciones = frontera.pop()
        if problem.isGoalState(estado):
            return acciones
        if estado not in visitado:
            visitado.add(estado)
            for EstadoSiguiente, accion, AccionCosto in problem.getSuccessors(estado):
                if EstadoSiguiente not in visitado:
                    frontera.push((EstadoSiguiente, acciones + [accion]))
    return []


def breadthFirstSearch(problem: SearchProblem):
    """
    Search the shallowest nodes in the search tree first.
    """
    # TODO: Add your code here
    frontera = utils.Queue()
    EstadoInicial = problem.getStartState()
    frontera.push((EstadoInicial, []))
    visitado = set()
    visitado.add (EstadoInicial)
    
    while not frontera.isEmpty():
        estado, acciones = frontera.pop()
        if problem.isGoalState(estado):
            return acciones
        for EstadoSiguiente, accion, AccionCosto in problem.getSuccessors(estado):
            if EstadoSiguiente not in visitado:
                visitado.add(EstadoSiguiente)
                frontera.push((EstadoSiguiente, acciones + [accion]))
    return []
    

def uniformCostSearch(problem: SearchProblem):
    """
    Search the node of least total cost first.
    """
    pq = utils.PriorityQueue()
    pq.push(problem.getStartState(), 0)
    path_found = False
    counter = utils.Counter()
    explored = set()
    actions = {}
    while not pq.isEmpty() and not path_found:
        node = pq.pop()
        if node in explored: continue
        explored.add(node)
        
        if problem.isGoalState(node):
            path_found = True
        
        succesors = problem.getSuccessors(node)
        for state, action, cost in succesors:
            if state in explored:
                continue
            newCost = counter[node] + cost
            if state not in counter or newCost < counter[state]:
                counter[state] = newCost
                pq.push(state, counter[state])
                actions[state] = action, node
            
        path_found = problem.isGoalState(node)
    
    if not path_found:
        return None
    
    path = []
    while node != problem.getStartState():
        action, node_p = actions[node]
        path.insert(0, action)
        node = node_p
    return path
            

def aStarSearch(problem: SearchProblem, heuristic=nullHeuristic):
    """
    Search the node that has the lowest combined cost and heuristic first.
    """
    pq = utils.PriorityQueue()
    pq.push(problem.getStartState(), 0 + heuristic(problem.getStartState(), problem))
    path_found = False
    counter = utils.Counter()
    explored = set()
    actions = {}
    while not pq.isEmpty() and not path_found:
        node = pq.pop()
        explored.add(node)
        
        if problem.isGoalState(node):
            path_found = True
        
        succesors = problem.getSuccessors(node)
        for state, action, cost in succesors:
            if state in explored:
                continue
            newCost = counter[node] + cost
            if state not in counter or newCost < counter[state]:
                counter[state] = newCost
                pq.push(state, counter[state] + heuristic(state, problem))
                actions[state] = action, node
        path_found = problem.isGoalState(node)
    
    if not path_found:
        return None
    
    path = []
    while node != problem.getStartState():
        action, node_p = actions[node]
        path.insert(0, action)
        node = node_p
    return path


# Abbreviations (you can use them for the -f option in main.py)
bfs = breadthFirstSearch
dfs = depthFirstSearch
astar = aStarSearch
ucs = uniformCostSearch
