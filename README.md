# A* Pathfinding Library

A C++ implementation of the A* pathfinding algorithm with pluggable heuristics, configurable movement patterns, and customizable cost functions.

## Features

- **Pluggable Heuristics**: Manhattan, Euclidean, and Chebyshev distance
- **Flexible Movement**: 4-directional (up/down/left/right) or 8-directional (includes diagonals)
- **Custom Cost Functions**: Define terrain-based or custom movement costs
- **Performance Comparison**: Built-in benchmarking across different heuristics
- **Grid-Based Navigation**: Works with 2D grids containing obstacles

## Quick Start

### Compilation

```bash
g++ -std=c++11 -o pathfinder main.cpp Pathfinder.cpp
```

### Running

```bash
./pathfinder
```

## Usage

### Basic Example

```cpp
#include "Pathfinder.h"

// Create a grid (0 = walkable, 1 = obstacle)
std::vector<std::vector<int>> grid = {
    {0, 0, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 0, 0}
};

Node start(0, 0);
Node goal(2, 3);

// Find path with Manhattan heuristic, 4-directional movement
std::vector<Node> path = FindPath(grid, start, goal, 
                                   HeuristicType::MANHATTAN, false);
```

### Available Heuristics

- **Manhattan**: Best for 4-directional movement, fastest computation
- **Euclidean**: Most accurate for continuous/diagonal movement
- **Chebyshev**: Optimal for 8-directional movement with equal diagonal cost

### Custom Cost Functions

```cpp
auto terrainCost = [](int fromX, int fromY, int toX, int toY) -> int {
    // Define custom terrain costs
    if (isWater(toX, toY)) return 20;
    if (isMountain(toX, toY)) return 30;
    return 10; // Default terrain
};

std::vector<Node> path = FindPath(grid, start, goal, 
                                   HeuristicType::MANHATTAN, true, terrainCost);
```

## Algorithm Overview

A* finds the shortest path by combining:
- **g(n)**: Actual cost from start to current node
- **h(n)**: Estimated cost from current node to goal (heuristic)
- **f(n) = g(n) + h(n)**: Total estimated cost

The algorithm uses a priority queue to explore nodes with the lowest f-value first, guaranteeing an optimal path when using an admissible heuristic.

