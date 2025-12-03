#include "Pathfinder.h"
#include <algorithm>
#include <iostream>
#include <unordered_map>
#include <chrono>
#include <iomanip>

Node::Node() 
: x(0)
, y(0)
, f(0)
, g(0)
, h(0) 
{
}

Node::Node(int _x, int _y) 
: x(_x)
, y(_y)
, f(0)
, g(0)
, h(0) 
{
}

bool Node::operator>(const Node& other) const 
{
    return f > other.f;
}

bool Node::operator==(const Node& other) const 
{
    return x == other.x && y == other.y;
}

// Heuristic functions
int ManhattanDistance(int x1, int y1, int x2, int y2) {
    return abs(x1 - x2) + abs(y1 - y2);
}

int EuclideanDistance(int x1, int y1, int x2, int y2) {
    return static_cast<int>(sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2)));
}

int ChebyshevDistance(int x1, int y1, int x2, int y2) {
    return std::max(abs(x1 - x2), abs(y1 - y2));
}

// Get heuristic value based on type
int GetHeuristic(HeuristicType type, int x1, int y1, int x2, int y2) {
    switch (type) {
        case HeuristicType::MANHATTAN:
            return ManhattanDistance(x1, y1, x2, y2);
        case HeuristicType::EUCLIDEAN:
            return EuclideanDistance(x1, y1, x2, y2);
        case HeuristicType::CHEBYSHEV:
            return ChebyshevDistance(x1, y1, x2, y2);
        default:
            return ManhattanDistance(x1, y1, x2, y2);
    }
}

// Default cost function
int DefaultCost(int fromX, int fromY, int toX, int toY) {
    // Check if it's a diagonal move
    if (fromX != toX && fromY != toY) {
        return 14; // Diagonal cost (√2 ≈ 1.414, scaled by 10)
    }
    return 10; // Straight move cost
}

std::vector<Node> FindPath(
    const std::vector<std::vector<int>>& graph, 
    const Node& start, 
    const Node& goal,
    HeuristicType heuristic,
    bool allowDiagonal,
    const CostFunction& costFunc) 
{
    // Define possible movements
    std::vector<std::pair<int, int>> directions;
    if (allowDiagonal) {
        // 8-directional movement
        directions = {{-1, -1}, {-1, 0}, {-1, 1}, {0, -1}, {0, 1}, {1, -1}, {1, 0}, {1, 1}};
    } else {
        // 4-directional movement
        directions = {{-1, 0}, {0, 1}, {1, 0}, {0, -1}};
    }

    // Initialize the open and closed lists
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> openList;
    std::vector<std::vector<bool>> closedList(graph.size(), std::vector<bool>(graph[0].size(), false));
    
    // Track parent nodes for path reconstruction
    std::unordered_map<int, Node> parentMap;
    
    // Helper function to create a unique key for coordinates
    auto makeKey = [](int x, int y) { return x * 1000 + y; };

    // Use provided cost function or default
    CostFunction cost = costFunc ? costFunc : DefaultCost;

    // Start node
    Node startNode = start;
    startNode.g = 0;
    startNode.h = GetHeuristic(heuristic, start.x, start.y, goal.x, goal.y);
    startNode.f = startNode.g + startNode.h;
    openList.push(startNode);

    // Main loop
    while (!openList.empty()) 
    {
        // Get the cell with the lowest f value from the open list
        Node current = openList.top();
        openList.pop();

        // Check if the current cell is the goal
        if (current == goal) 
        {
            // Reconstruct the path
            std::vector<Node> path;
            Node pathNode = current;
            
            while (!(pathNode == start)) 
            {
                path.push_back(pathNode);
                int key = makeKey(pathNode.x, pathNode.y);
                if (parentMap.find(key) != parentMap.end()) {
                    pathNode = parentMap[key];
                } else {
                    break; // Safety check
                }
            }
            path.push_back(start);
            std::reverse(path.begin(), path.end());
            return path;
        }

        // Mark the current cell as closed
        closedList[current.x][current.y] = true;

        // Explore neighbors
        for (const auto& dir : directions) 
        {
            int newX = current.x + dir.first;
            int newY = current.y + dir.second;

            // Check if the neighbor is within the grid boundaries
            if (newX >= 0 && newX < graph.size() && newY >= 0 && newY < graph[0].size()) 
            {
                // Check if the neighbor is walkable and not in the closed list
                if (graph[newX][newY] == 0 && !closedList[newX][newY]) 
                {
                    Node neighbor(newX, newY);
                    int moveCost = cost(current.x, current.y, newX, newY);
                    int newG = current.g + moveCost;

                    // Check if the neighbor is not in the open list or has a lower g value
                    if (newG < neighbor.g || neighbor.g == 0) 
                    {
                        neighbor.g = newG;
                        neighbor.h = GetHeuristic(heuristic, newX, newY, goal.x, goal.y);
                        neighbor.f = neighbor.g + neighbor.h;
                        
                        // Store parent for path reconstruction
                        int key = makeKey(newX, newY);
                        parentMap[key] = current;
                        
                        openList.push(neighbor);
                    }
                }
            }
        }
    }

    // No path found
    return std::vector<Node>();
}

void PrintPath(const std::vector<Node>& path) 
{
    if (path.empty()) {
        std::cout << "No path found!" << std::endl;
        return;
    }
    
    std::cout << "Path found with " << path.size() << " steps:" << std::endl;
    for (size_t i = 0; i < path.size(); ++i) 
    {
        std::cout << "Step " << i << ": (" << path[i].x << ", " << path[i].y << ")";
        if (i < path.size() - 1) {
            std::cout << " -> ";
        }
    }
    std::cout << std::endl;
}

void CompareHeuristics(
    const std::vector<std::vector<int>>& graph,
    const Node& start,
    const Node& goal,
    bool allowDiagonal) 
{
    std::cout << "\n=== Heuristic Performance Comparison ===" << std::endl;
    std::cout << "Testing with " << (allowDiagonal ? "8-directional" : "4-directional") << " movement" << std::endl;
    std::cout << std::endl;
    
    std::vector<std::pair<HeuristicType, std::string>> heuristics = {
        {HeuristicType::MANHATTAN, "Manhattan"},
        {HeuristicType::EUCLIDEAN, "Euclidean"},
        {HeuristicType::CHEBYSHEV, "Chebyshev"}
    };
    
    std::cout << std::setw(12) << "Heuristic" << std::setw(10) << "Steps" 
              << std::setw(12) << "Time (ms)" << std::setw(15) << "Total Cost" << std::endl;
    std::cout << std::string(50, '-') << std::endl;
    
    for (const auto& heuristic_pair : heuristics) {
        HeuristicType type = heuristic_pair.first;
        const std::string& name = heuristic_pair.second;
        auto startTime = std::chrono::high_resolution_clock::now();
        
        std::vector<Node> path = FindPath(graph, start, goal, type, allowDiagonal);
        
        auto endTime = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(endTime - startTime);
        
        if (!path.empty()) {
            // Calculate total cost
            int totalCost = 0;
            for (size_t i = 1; i < path.size(); ++i) {
                if (allowDiagonal && path[i].x != path[i-1].x && path[i].y != path[i-1].y) {
                    totalCost += 14; // Diagonal
                } else {
                    totalCost += 10; // Straight
                }
            }
            
            std::cout << std::setw(12) << name 
                      << std::setw(10) << path.size()
                      << std::setw(12) << duration.count() / 1000.0
                      << std::setw(15) << totalCost << std::endl;
        } else {
            std::cout << std::setw(12) << name 
                      << std::setw(10) << "N/A"
                      << std::setw(12) << duration.count() / 1000.0
                      << std::setw(15) << "N/A" << std::endl;
        }
    }
    std::cout << std::endl;
}
