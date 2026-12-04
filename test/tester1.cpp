#define CATCH_CONFIG_MAIN // Telling Catch2 to provide a main() function
#include <catch2/catch_all.hpp>
#include <cstdlib>
#include <string>
#include <vector>

// Preventing the main() inside part1.cpp from running during tests
#define main disabled_main
#include "../src/part1.cpp"
#undef main

using namespace std;

// Checking if a returned path starts at 'S', ends at 'E', stays on open nodes, and only moves 4 ways
bool isValidFourDirectionalPath(const vector<string>& mazeGrid, const vector<Node>& nodePath, Node startNode, Node endNode)
{
    // Returning false if the path is empty
    if (nodePath.empty())
    {
        return false;
    }

    // Returning false if the path does not begin at the start node
    if (nodePath[0] != startNode)
    {
        return false;
    }

    // Returning false if the path does not finish at the end node
    int lastIndex = nodePath.size() - 1;
    if (nodePath[lastIndex] != endNode)
    {
        return false;
    }

    // Looping through every node in the path to check walls and step distance
    int nodeCount = nodePath.size();
    for (int nodeIndex = 0; nodeIndex < nodeCount; nodeIndex += 1)
    {
        Node currentNode = nodePath[nodeIndex];

        // Returning false if any node in the path is a wall or outside the maze
        if (!isValidOpenNode(mazeGrid, currentNode))
        {
            return false;
        }

        // Checking that each step moves exactly 1 node Up, Down, Left, or Right (no diagonals)
        if (nodeIndex > 0)
        {
            Node previousNode = nodePath[nodeIndex - 1];
            int rowDiff = abs(currentNode.row - previousNode.row);
            int colDiff = abs(currentNode.col - previousNode.col);
            int stepDistance = rowDiff + colDiff;

            if (stepDistance != 1)
            {
                return false;
            }
        }
    }

    // Returning true since every node and step in the path is valid
    return true;
}

// Testing that BFS and DFS both solve a normal small maze with valid 4-directional paths
TEST_CASE("Normal small maze solving produces valid 4-directional paths", "[normal]")
{
    // Creating a small maze with one direct path from 'S' to 'E'
    vector<string> mazeGrid = {
        "#####",
        "#S..#",
        "###.#",
        "#..E#",
        "#####"
    };

    // Finding the start node ('S') and end node ('E') in the maze
    Node startNode = {-1, -1};
    Node endNode = {-1, -1};
    bool endpointsFound = findStartAndEndNodes(mazeGrid, startNode, endNode);
    REQUIRE(endpointsFound == true);

    // Running both BFS and DFS on the small maze
    SearchResult bfsResult = solveBfs(mazeGrid, startNode, endNode);
    SearchResult dfsResult = solveDfs(mazeGrid, startNode, endNode);

    // Checking that both algorithms found the 4-step path
    CHECK(bfsResult.found == true);
    CHECK(dfsResult.found == true);
    CHECK(bfsResult.pathSteps == 4);
    CHECK(dfsResult.pathSteps == 4);

    // Checking that both paths stay on open nodes and only move 4 ways
    CHECK(isValidFourDirectionalPath(mazeGrid, bfsResult.nodePath, startNode, endNode) == true);
    CHECK(isValidFourDirectionalPath(mazeGrid, dfsResult.nodePath, startNode, endNode) == true);
}

// Testing that BFS finds the shortest path while DFS takes a longer detour
TEST_CASE("BFS finds the shortest path while DFS takes a longer detour", "[shortest]")
{
    // Creating a loop maze with a 4-step top path and a 10-step bottom detour
    // Because DFS prioritizes Down before Right, it takes the bottom loop first
    vector<string> mazeGrid = {
        "#######",
        "#S...E#",
        "#.###.#",
        "#.###.#",
        "#.....#",
        "#######"
    };

    // Finding the start node ('S') and end node ('E') in the maze
    Node startNode = {-1, -1};
    Node endNode = {-1, -1};
    bool endpointsFound = findStartAndEndNodes(mazeGrid, startNode, endNode);
    REQUIRE(endpointsFound == true);

    // Running both BFS and DFS on the loop maze
    SearchResult bfsResult = solveBfs(mazeGrid, startNode, endNode);
    SearchResult dfsResult = solveDfs(mazeGrid, startNode, endNode);

    // Checking that BFS finds the 4-step shortest path and DFS takes the 10-step detour
    CHECK(bfsResult.found == true);
    CHECK(dfsResult.found == true);
    CHECK(bfsResult.pathSteps == 4);
    CHECK(dfsResult.pathSteps == 10);
    CHECK(bfsResult.pathSteps < dfsResult.pathSteps);

    // Checking that both returned paths are still valid 4-directional paths
    CHECK(isValidFourDirectionalPath(mazeGrid, bfsResult.nodePath, startNode, endNode) == true);
    CHECK(isValidFourDirectionalPath(mazeGrid, dfsResult.nodePath, startNode, endNode) == true);
}

// Testing that BFS and DFS both return not found when a solid wall blocks the end node
TEST_CASE("Unsolvable maze returns not found for both BFS and DFS", "[unsolvable]")
{
    // Creating a maze with a solid wall column separating 'S' and 'E'
    vector<string> mazeGrid = {
        "#######",
        "#S.#.E#",
        "#..#..#",
        "#..#..#",
        "#######"
    };

    // Finding the start node ('S') and end node ('E') in the maze
    Node startNode = {-1, -1};
    Node endNode = {-1, -1};
    bool endpointsFound = findStartAndEndNodes(mazeGrid, startNode, endNode);
    REQUIRE(endpointsFound == true);

    // Running both BFS and DFS on the unsolvable maze
    SearchResult bfsResult = solveBfs(mazeGrid, startNode, endNode);
    SearchResult dfsResult = solveDfs(mazeGrid, startNode, endNode);

    // Checking that neither algorithm found a path and both returned empty paths
    CHECK(bfsResult.found == false);
    CHECK(dfsResult.found == false);
    CHECK(bfsResult.pathSteps == 0);
    CHECK(dfsResult.pathSteps == 0);
    CHECK(bfsResult.nodePath.empty() == true);
    CHECK(dfsResult.nodePath.empty() == true);
}

// Testing the edge case where the start node and end node are the exact same position
TEST_CASE("Start node equal to end node finishes immediately in 0 steps", "[edge]")
{
    // Creating a tiny maze with one open node inside the walls
    vector<string> mazeGrid = {
        "###",
        "#S#",
        "###"
    };

    // Setting both startNode and endNode to the same open position
    Node startNode = {1, 1};
    Node endNode = {1, 1};

    // Running both BFS and DFS when start and end are identical
    SearchResult bfsResult = solveBfs(mazeGrid, startNode, endNode);
    SearchResult dfsResult = solveDfs(mazeGrid, startNode, endNode);

    // Checking that both finish immediately in 0 steps after visiting 1 node
    CHECK(bfsResult.found == true);
    CHECK(dfsResult.found == true);
    CHECK(bfsResult.pathSteps == 0);
    CHECK(dfsResult.pathSteps == 0);
    CHECK(bfsResult.nodesVisited == 1);
    CHECK(dfsResult.nodesVisited == 1);

    // Checking that both paths contain only the single start node
    CHECK(bfsResult.nodePath.size() == 1);
    CHECK(dfsResult.nodePath.size() == 1);
    CHECK(bfsResult.nodePath[0] == startNode);
    CHECK(dfsResult.nodePath[0] == startNode);
}

// Testing the edge case where the maze grid is completely empty
TEST_CASE("Empty grid returns not found safely for both BFS and DFS", "[edge]")
{
    // Creating an empty maze grid with no rows
    vector<string> emptyGrid;
    Node startNode = {0, 0};
    Node endNode = {0, 0};

    // Running both BFS and DFS on the empty grid
    SearchResult bfsResult = solveBfs(emptyGrid, startNode, endNode);
    SearchResult dfsResult = solveDfs(emptyGrid, startNode, endNode);

    // Checking that both return not found safely with zeroed stats and empty paths
    CHECK(bfsResult.found == false);
    CHECK(dfsResult.found == false);
    CHECK(bfsResult.pathSteps == 0);
    CHECK(dfsResult.pathSteps == 0);
    CHECK(bfsResult.nodesVisited == 0);
    CHECK(dfsResult.nodesVisited == 0);
    CHECK(bfsResult.maxQueueOrStackSize == 0);
    CHECK(dfsResult.maxQueueOrStackSize == 0);
    CHECK(bfsResult.nodePath.empty() == true);
    CHECK(dfsResult.nodePath.empty() == true);
}