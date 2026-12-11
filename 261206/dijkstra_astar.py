import heapq
import time


# 0: 빈 공간, 1: 벽/장애물
GRID_MAP = [
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [0, 1, 1, 1, 1, 1, 1, 1, 0, 0],
    [0, 0, 0, 0, 0, 0, 0, 1, 0, 0],
    [0, 0, 1, 1, 1, 1, 0, 1, 0, 0],
    [0, 0, 1, 0, 0, 1, 0, 1, 0, 0],
    [0, 0, 1, 0, 0, 1, 0, 0, 0, 0],
    [0, 0, 1, 1, 0, 1, 1, 1, 1, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
]  

# 시작 노드 Index
START = (0, 0)

# 목표 노드 Index
GOAL = (5, 4)


# 최종 결과 프린트
def draw_path(map_data, start, goal, path):
    for r in range(len(map_data)):
        row_str = ""
        for c in range(len(map_data[0])):
            if (r, c) == start: row_str += " S "        # 시작 노드
            elif (r, c) == goal: row_str += " G "       # 목표 노드
            elif (r, c) in path: row_str += " * "       # 경로
            elif map_data[r][c] == 1: row_str += " # "  # 벽
            else: row_str += " . "                      # 빈 공간
        print(row_str)


# 소요 시간 계산
def measure_time(algorithm, map_data, start, goal):
    start_time = time.perf_counter()
    _, _ = algorithm(map_data, start, goal)
    end_time = time.perf_counter()
    elapsed_time = end_time - start_time

    return elapsed_time

# Dijkstra: f(n) = g(n)


def dijkstra(map_data, start, goal):
    neighbors = [(0, 1), (0, -1), (1, 0), (-1, 0)]
    g_score = {start: 0}
    came_from = {}      # 각 노드의 확정된 부모 노드 (최종 경로 역추적 용도)
    closed_set = set()  # Closed Set (탐색이 완료된 노드 집합)
    oheap = []          # Open Set (Heap 구조로 관리)

    # 시작 노드 추가
    heapq.heappush(oheap, (g_score[start], start))

    while oheap:
        # 현재까지 이동 비용이 가장 작은 노드 선택
        current = heapq.heappop(oheap)[1]

        # 목표에 도달한 경우 경로 역추적
        if current == goal:
            data = []

            while current in came_from:
                data.append(current)
                current = came_from[current]

            data.append(start)
            return data[::-1], len(closed_set)

        # 탐색 완료(예정)인 현재 노드를 Closed Set에 추가
        closed_set.add(current)

        # 현재 노드의 주변 노드 탐색
        for i, j in neighbors:
            neighbor = current[0] + i, current[1] + j
            g_score_tmp = g_score[current] + 1

            # 맵 범위를 벗어나거나 벽인 경우 스킵
            if 0 <= neighbor[0] < len(map_data):
                if 0 <= neighbor[1] < len(map_data[0]):
                    if map_data[neighbor[0]][neighbor[1]] == 1:
                        continue
                else: continue
            else: continue

            # 이미 탐색한 노드인 경우 스킵
            if neighbor in closed_set:
                continue

            # 현재 노드의 주변 노드를 Heap에 추가
            if g_score_tmp < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = g_score_tmp
                heapq.heappush(oheap, (g_score_tmp, neighbor))

    return False, len(closed_set)


path_D, explored_node_count_D = dijkstra(GRID_MAP, START, GOAL)

# A*: f(n) = g(n) + h(n)


def heuristic(a, b):
    # Manhattan 거리
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def astar(map_data, start, goal):
    neighbors = [(0, 1), (0, -1), (1, 0), (-1, 0)]
    g_score = {start: 0}
    f_score = {start: heuristic(start, goal)}
    came_from = {}      # 각 노드의 확정된 부모 노드 (최종 경로 역추적 용도)
    closed_set = set()  # Closed Set (탐색이 완료된 노드 집합)
    oheap = []          # Open Set (Heap 구조로 관리)

    # 시작 노드 추가
    heapq.heappush(oheap, (f_score[start], start))
    
    while oheap:
        # 현재까지 f(n) 비용이 가장 작은 노드 선택
        current = heapq.heappop(oheap)[1]

        # 목표에 도달한 경우 경로 역추적
        if current == goal:
            data = []

            while current in came_from:
                data.append(current)
                current = came_from[current]

            data.append(start)
            return data[::-1], len(closed_set)
        
        # 탐색 완료(예정)인 현재 노드를 Closed Set에 추가
        closed_set.add(current)

        # 현재 노드의 주변 노드 탐색
        for i, j in neighbors:
            neighbor = current[0] + i, current[1] + j
            g_score_tmp = g_score[current] + 1
            
            # 맵 범위를 벗어나거나 벽인 경우 스킵
            if 0 <= neighbor[0] < len(map_data):
                if 0 <= neighbor[1] < len(map_data[0]):
                    if map_data[neighbor[0]][neighbor[1]] == 1:
                        continue
                else: continue
            else: continue

            # 이미 탐색한 노드인 경우 스킵
            if neighbor in closed_set:
                continue

            # 현재 노드의 주변 노드를 Heap에 추가
            if g_score_tmp < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = g_score_tmp
                f_score[neighbor] = g_score_tmp + heuristic(neighbor, goal)
                heapq.heappush(oheap, (f_score[neighbor], neighbor))
                
    return False, len(closed_set)


path_A, explored_node_count_A = astar(GRID_MAP, START, GOAL)

print("Dijkstra Path:", path_D, "\n")
draw_path(GRID_MAP, START, GOAL, path_D)

print("A* Path:", path_A, "\n")
draw_path(GRID_MAP, START, GOAL, path_A)

print("===== Dijkstra =====")
print(f"실행 시간: {measure_time(dijkstra, GRID_MAP, START, GOAL):.8f}초")
print(f"탐색한 노드 수: {explored_node_count_D}개")

print()

print("======== A* ========")
print(f"실행 시간: {measure_time(astar, GRID_MAP, START, GOAL):.8f}초")
print(f"탐색한 노드 수: {explored_node_count_A}개")

