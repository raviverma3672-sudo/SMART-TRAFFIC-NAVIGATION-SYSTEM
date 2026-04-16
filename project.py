import heapq
import time
import matplotlib.pyplot as plt
# Graph
graph = {
    'A': {'B': 4, 'C': 2},
    'B': {'A': 4, 'D': 5, 'E': 10},
    'C': {'A': 2, 'D': 3},
    'D': {'B': 5, 'C': 3, 'E': 4},
    'E': {'B': 10, 'D': 4}
}

heuristic = {
    'A': 7,
    'B': 6,
    'C': 2,
    'D': 1,
    'E': 0
}

# -------- BFS --------
def bfs(start, goal):
    visited = set()
    queue = [(start, [start])]

    while queue:
        node, path = queue.pop(0)

        if node == goal:
            return path

        if node not in visited:
            visited.add(node)
            for neighbor in graph[node]:
                queue.append((neighbor, path + [neighbor]))

    return None


# -------- Dijkstra --------
def dijkstra(start, goal):
    pq = [(0, start, [start])]
    visited = set()

    while pq:
        cost, node, path = heapq.heappop(pq)

        if node == goal:
            return path, cost

        if node not in visited:
            visited.add(node)
            for neighbor, weight in graph[node].items():
                heapq.heappush(pq, (cost + weight, neighbor, path + [neighbor]))

    return None, float('inf')


# -------- A* --------
def astar(start, goal):
    pq = [(heuristic[start], 0, start, [start])]
    visited = set()

    while pq:
        f, g, node, path = heapq.heappop(pq)

        if node == goal:
            return path, g

        if node not in visited:
            visited.add(node)
            for neighbor, weight in graph[node].items():
                new_g = g + weight
                new_f = new_g + heuristic[neighbor]
                heapq.heappush(pq, (new_f, new_g, neighbor, path + [neighbor]))

    return None, float('inf')


def format_path(path):
    return " → ".join(path) if path else "No Path"


# -------- MAIN --------
def main():
    print("🚦 SMART TRAFFIC NAVIGATION SYSTEM 🚦\n")

    nodes = list(graph.keys())
    print("Available Locations:", nodes)

    start = input("Enter start location: ").upper()
    goal = input("Enter destination: ").upper()

    if start not in nodes or goal not in nodes:
        print("Invalid input!")
        return

    # -------- Timing --------
    start_time = time.time()
    bfs_path = bfs(start, goal)
    bfs_time = time.time() - start_time

    start_time = time.time()
    dijkstra_path, dijkstra_cost = dijkstra(start, goal)
    dijkstra_time = time.time() - start_time

    start_time = time.time()
    astar_path, astar_cost = astar(start, goal)
    astar_time = time.time() - start_time

    # -------- OUTPUT --------
    print("\n📊 RESULTS\n")

    print("BFS Path:", format_path(bfs_path))
    print("Time:", bfs_time)

    print("\nDijkstra Path:", format_path(dijkstra_path))
    print("Cost:", dijkstra_cost)
    print("Time:", dijkstra_time)

    print("\nA* Path:", format_path(astar_path))
    print("Cost:", astar_cost)
    print("Time:", astar_time)

    # -------- GRAPH --------
    algorithms = ['BFS', 'Dijkstra', 'A*']
    times = [bfs_time, dijkstra_time, astar_time]

    plt.figure()
    plt.bar(algorithms, times)
    plt.xlabel("Algorithms")
    plt.ylabel("Execution Time (seconds)")
    plt.title("Algorithm Performance Comparison")
    plt.show()


if __name__ == "__main__":
    main()