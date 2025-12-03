#pragma once

#include <vector>
#include <queue>
#include <cmath>
#include <functional>

// Define a structure to represent a node in the graph
struct Node
{
    int x, y; // Coordinates of the node in the graph
    int f, g, h; // Values used by the A* algorithm

    Node(); // Default constructor
    Node(int r, int c);

    // Overload comparison operators for priority queue
    bool operator>(const Node& other) const;
    bool operator==(const Node& other) const;
};

// Heuristic function types
enum class HeuristicType {
    MANHATTAN,
    EUCLIDEAN,
    CHEBYSHEV
};

// Cost function type
using CostFunction = std::function<int(int, int, int, int)>;

// A* pathfinding algorithm with configurable options
std::vector<Node> FindPath(
    const std::vector<std::vector<int>>& graph, 
    const Node& start, 
    const Node& goal,
    HeuristicType heuristic = HeuristicType::MANHATTAN,
    bool allowDiagonal = false,
    const CostFunction& costFunc = nullptr
);

// Function to print the path
void PrintPath(const std::vector<Node>& path);

// Performance comparison function
void CompareHeuristics(
    const std::vector<std::vector<int>>& graph,
    const Node& start,
    const Node& goal,
    bool allowDiagonal = false
);
