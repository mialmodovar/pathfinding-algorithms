#include "Pathfinder.h"
#include <iostream>

int main() {
    std::cout << "=== Enhanced A* Pathfinding Algorithm Demo ===" << std::endl;
    std::cout << "Features: Pluggable heuristics, 4/8-direction moves, cost functions" << std::endl;
    std::cout << std::endl;
    
    // Create a test grid (8x8)
    std::vector<std::vector<int>> grid = {
        {0, 0, 0, 0, 0, 0, 0, 0},
        {0, 1, 1, 0, 0, 1, 1, 0},
        {0, 0, 0, 0, 0, 0, 0, 0},
        {0, 1, 1, 1, 1, 1, 1, 0},
        {0, 0, 0, 0, 0, 0, 0, 0},
        {0, 1, 0, 1, 0, 1, 0, 0},
        {0, 0, 0, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 0, 0, 0}
    };
    
    // Print the grid
    std::cout << "Grid Layout (8x8):" << std::endl;
    std::cout << "0 = walkable, 1 = obstacle" << std::endl;
    for (size_t i = 0; i < grid.size(); ++i) {
        for (size_t j = 0; j < grid[i].size(); ++j) {
            if (grid[i][j] == 0) {
                std::cout << ". ";
            } else {
                std::cout << "# ";
            }
        }
        std::cout << std::endl;
    }
    std::cout << std::endl;
    
    // Define start and goal positions
    Node start(0, 0);  // Top-left corner
    Node goal(7, 7);   // Bottom-right corner
    
    std::cout << "Start: (" << start.x << ", " << start.y << ")" << std::endl;
    std::cout << "Goal: (" << goal.x << ", " << goal.y << ")" << std::endl;
    std::cout << std::endl;
    
    // Test 1: 4-directional movement with Manhattan heuristic
    std::cout << "=== Test 1: 4-directional movement (Manhattan heuristic) ===" << std::endl;
    std::vector<Node> path1 = FindPath(grid, start, goal, HeuristicType::MANHATTAN, false);
    PrintPath(path1);
    
    // Test 2: 8-directional movement with Manhattan heuristic
    std::cout << "\n=== Test 2: 8-directional movement (Manhattan heuristic) ===" << std::endl;
    std::vector<Node> path2 = FindPath(grid, start, goal, HeuristicType::MANHATTAN, true);
    PrintPath(path2);
    
    // Test 3: 8-directional movement with Euclidean heuristic
    std::cout << "\n=== Test 3: 8-directional movement (Euclidean heuristic) ===" << std::endl;
    std::vector<Node> path3 = FindPath(grid, start, goal, HeuristicType::EUCLIDEAN, true);
    PrintPath(path3);
    
    // Test 4: 8-directional movement with Chebyshev heuristic
    std::cout << "\n=== Test 4: 8-directional movement (Chebyshev heuristic) ===" << std::endl;
    std::vector<Node> path4 = FindPath(grid, start, goal, HeuristicType::CHEBYSHEV, true);
    PrintPath(path4);
    
    // Performance comparison
    CompareHeuristics(grid, start, goal, false);  // 4-directional
    CompareHeuristics(grid, start, goal, true);   // 8-directional
    
    // Custom cost function example
    std::cout << "=== Custom Cost Function Example ===" << std::endl;
    std::cout << "Using terrain-based costs (grass=10, water=20, mountain=30)" << std::endl;
    
    // Create a terrain-based cost function
    auto terrainCost = [](int fromX, int fromY, int toX, int toY) -> int {
        // Simulate different terrain types
        if (toX == 3 && toY == 2) return 20;  // Water
        if (toX == 4 && toY == 4) return 30;  // Mountain
        if (toX == 2 && toY == 5) return 20;  // Water
        return 10; // Default grass
    };
    
    std::vector<Node> pathCustom = FindPath(grid, start, goal, HeuristicType::MANHATTAN, true, terrainCost);
    PrintPath(pathCustom);
    
    // Visualize the best path (8-directional Manhattan)
    if (!path2.empty()) {
        std::cout << "\n=== Path Visualization (8-directional Manhattan) ===" << std::endl;
        for (size_t i = 0; i < grid.size(); ++i) {
            for (size_t j = 0; j < grid[i].size(); ++j) {
                bool isPath = false;
                for (const Node& node : path2) {
                    if (node.x == i && node.y == j) {
                        isPath = true;
                        break;
                    }
                }
                
                if (isPath) {
                    if (i == start.x && j == start.y) {
                        std::cout << "S ";  // Start
                    } else if (i == goal.x && j == goal.y) {
                        std::cout << "G ";  // Goal
                    } else {
                        std::cout << "* ";  // Path
                    }
                } else if (grid[i][j] == 0) {
                    std::cout << ". ";
                } else {
                    std::cout << "# ";
                }
            }
            std::cout << std::endl;
        }
    }
    
    return 0;
}
