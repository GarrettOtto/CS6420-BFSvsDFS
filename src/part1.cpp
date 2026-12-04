#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <queue>
#include <stack>
#include <string>
#include <vector>

#include "alg_stopwatch.h"

using namespace std;

// Storing the row and column position of a node in the maze
struct Node
{
    int row;
    int col;

    // Checking if two nodes are at the same row and column
    bool operator == (const Node& otherNode) const
    {
        return row == otherNode.row && col == otherNode.col;
    }
};

// Pairing a node with the parent node it came from for DFS
struct DfsStackEntry
{
    Node currentNode;
    Node parentNode;
};

// Saving the results and stats from a single BFS or DFS run
struct SearchResult
{
    bool found = false;
    int pathSteps = 0;
    int nodesVisited = 0;
    int maxQueueOrStackSize = 0;
    vector<Node> nodePath;
};

// Checking if a node is inside the maze and open to walk on
bool isValidOpenNode(const vector<string>& mazeGrid, Node targetNode)
{
    // Returning false if the maze is empty
    if (mazeGrid.empty())
    {
        return false;
    }

    // Getting the number of rows and columns in the maze
    int numRows = mazeGrid.size();
    int numCols = mazeGrid[0].size();

    // Returning false if the node is outside the maze edges
    if (targetNode.row < 0 || targetNode.row >= numRows ||
        targetNode.col < 0 || targetNode.col >= numCols)
    {
        return false;
    }

    // Returning false if the node is a wall
    if (mazeGrid[targetNode.row][targetNode.col] == '#')
    {
        return false;
    }

    // Returning true since the node is inside the maze and not a wall
    return true;
}

// Finding the start node ('S') and end node ('E') positions in the maze
bool findStartAndEndNodes(const vector<string>& mazeGrid, Node& startNode, Node& endNode)
{
    bool foundStart = false;
    bool foundEnd = false;
    int numRows = mazeGrid.size();

    // Looping through every row in the maze
    for (int rowIndex = 0; rowIndex < numRows; rowIndex += 1)
    {
        int numCols = mazeGrid[rowIndex].size();

        // Looping through every column in the current row
        for (int colIndex = 0; colIndex < numCols; colIndex += 1)
        {
            // Saving the start node position when 'S' is found
            if (mazeGrid[rowIndex][colIndex] == 'S')
            {
                startNode.row = rowIndex;
                startNode.col = colIndex;
                foundStart = true;
            }

            // Saving the end node position when 'E' is found
            if (mazeGrid[rowIndex][colIndex] == 'E')
            {
                endNode.row = rowIndex;
                endNode.col = colIndex;
                foundEnd = true;
            }
        }
    }

    // Returning true only if both 'S' and 'E' were found in the maze
    return foundStart && foundEnd;
}

// Building the final path from start node to end node by following parent links backward
vector<Node> reconstructNodePath(const vector<vector<Node>>& parentNodes, Node startNode, Node endNode)
{
    vector<Node> nodePath;
    Node traceNode = endNode;

    // Stepping backward from the end node until reaching the start node
    while (traceNode != startNode)
    {
        nodePath.push_back(traceNode);
        traceNode = parentNodes[traceNode.row][traceNode.col];
    }

    // Adding the start node to the traced list
    nodePath.push_back(startNode);

    // Reversing the list so the path goes from start node to end node
    reverse(nodePath.begin(), nodePath.end());
    return nodePath;
}

// Solving the maze with Breadth-First Search using a queue
SearchResult solveBfs(const vector<string>& mazeGrid, Node startNode, Node endNode)
{
    SearchResult result;

    // Returning an empty result if the mazeGrid is empty
    if (mazeGrid.empty())
    {
        return result;
    }

    // Getting the maze dimensions and setting a placeholder for unvisited parent nodes
    int numRows = mazeGrid.size();
    int numCols = mazeGrid[0].size();
    Node invalidNode = {-1, -1};

    // Setting the 4 movement directions in order: Down, Up, Left, Right
    // {1, 0} is Down
    // {-1, 0} is Up
    // {0, -1} is Left
    // {0, 1} is Right
    const vector<Node> moveDirections = {
        {1, 0},
        {-1, 0},
        {0, -1},
        {0, 1}
    };

    // Creating grids to track visited nodes and each node's parent
    vector<vector<bool>> visitedNodes(numRows, vector<bool>(numCols, false));
    vector<vector<Node>> parentNodes(numRows, vector<Node>(numCols, invalidNode));

    // Adding the start node to the queue and marking it as visited
    queue<Node> nodeQueue;
    nodeQueue.push(startNode);
    visitedNodes[startNode.row][startNode.col] = true;

    int maxSizeQueue = nodeQueue.size();

    // Exploring nodes level by level until the queue is empty
    while (!nodeQueue.empty())
    {
        // Taking the next node from the front of the queue
        Node currentNode = nodeQueue.front();
        nodeQueue.pop();
        result.nodesVisited += 1;

        // Stop right away, node is reached
        if (currentNode == endNode)
        {
            // Marking that a valid path to the end node was found
            result.found = true;

            // Tracing the parent links back to build the full node path from start to end
            result.nodePath = reconstructNodePath(parentNodes, startNode, endNode);

            // Counting total movement steps (number of nodes in the path minus 1)
            result.pathSteps = result.nodePath.size() - 1;

            // Saving the largest size the queue reached during the search
            result.maxQueueOrStackSize = maxSizeQueue;

            // Returning search results
            return result;
        }

        // Checking all 4 neighbor nodes in Down, Up, Left, Right order
        int numDirections = moveDirections.size();
        for (int dirIndex = 0; dirIndex < numDirections; dirIndex += 1)
        {
            int nextRow = currentNode.row + moveDirections[dirIndex].row;
            int nextCol = currentNode.col + moveDirections[dirIndex].col;
            Node nextNode = {nextRow, nextCol};

            // Skipping the neighbor if it is outside the maze or a wall
            if (!isValidOpenNode(mazeGrid, nextNode))
            {
                continue;
            }

            // Skipping the neighbor if it has already been visited
            if (visitedNodes[nextNode.row][nextNode.col])
            {
                continue;
            }

            // Marking the neighbor as visited, saving its parent, and adding it to the queue
            visitedNodes[nextNode.row][nextNode.col] = true;
            parentNodes[nextNode.row][nextNode.col] = currentNode;
            nodeQueue.push(nextNode);

            // Updating the max queue size if the queue grew larger
            int updatedQueueSize = nodeQueue.size();
            if (updatedQueueSize > maxSizeQueue)
            {
                maxSizeQueue = updatedQueueSize;
            }
        }
    }

    // Saving the max queue size and returning the result if no path was found
    result.maxQueueOrStackSize = maxSizeQueue;
    return result;
}

// Solving the maze with Depth-First Search using a stack
SearchResult solveDfs(const vector<string>& mazeGrid, Node startNode, Node endNode)
{
    SearchResult result;

    // Returning an empty result if the mazeGrid is empty
    if (mazeGrid.empty())
    {
        return result;
    }

    // Getting the maze dimensions and setting a placeholder for unvisited parent nodes
    int numRows = mazeGrid.size();
    int numCols = mazeGrid[0].size();
    Node invalidNode = {-1, -1};

    // Setting the 4 directions in reverse order because a stack pops the last item pushed first
    // Pushing Right, Left, Up, Down makes DFS explore in Down, Up, Left, Right order
    // {0, 1} is Right
    // {0, -1} is Left
    // {-1, 0} is Up
    // {1, 0} is Down
    const vector<Node> dfsPushDirections = {
        {0, 1},
        {0, -1},
        {-1, 0},
        {1, 0}
    };

    // Creating grids to track visited nodes and each node's parent
    vector<vector<bool>> visitedNodes(numRows, vector<bool>(numCols, false));
    vector<vector<Node>> parentNodes(numRows, vector<Node>(numCols, invalidNode));

    // Adding the start node to the stack with no parent node
    stack<DfsStackEntry> nodeStack;
    DfsStackEntry startEntry = {startNode, invalidNode};
    nodeStack.push(startEntry);

    int maxSizeStack = nodeStack.size();

    // Exploring nodes as deep as possible until the stack is empty
    while (!nodeStack.empty())
    {
        // Taking the next entry from the top of the stack
        DfsStackEntry currentEntry = nodeStack.top();
        nodeStack.pop();

        // Skip if node was already visited from an earlier branch
        Node currentNode = currentEntry.currentNode;
        if (visitedNodes[currentNode.row][currentNode.col])
        {
            continue;
        }

        // Marking the node as visited, saving the parent it came from, and counting the visit
        visitedNodes[currentNode.row][currentNode.col] = true;
        parentNodes[currentNode.row][currentNode.col] = currentEntry.parentNode;
        result.nodesVisited += 1;

        // Stop right away, node is reached
        if (currentNode == endNode)
        {
            // Marking that a valid path to the end node was found
            result.found = true;

            // Tracing the parent links back to build the full node path from start to end
            result.nodePath = reconstructNodePath(parentNodes, startNode, endNode);

            // Counting total movement steps (number of nodes in the path minus 1)
            result.pathSteps = result.nodePath.size() - 1;

            // Saving the largest size the stack reached during the search
            result.maxQueueOrStackSize = maxSizeStack;

            // Returning search results
            return result;
        }

        // Checking all 4 neighbor nodes in reverse order so Down is popped first
        int numDirections = dfsPushDirections.size();
        for (int dirIndex = 0; dirIndex < numDirections; dirIndex += 1)
        {
            int nextRow = currentNode.row + dfsPushDirections[dirIndex].row;
            int nextCol = currentNode.col + dfsPushDirections[dirIndex].col;
            Node nextNode = {nextRow, nextCol};

            // Skipping the neighbor if it is outside the maze or a wall
            if (!isValidOpenNode(mazeGrid, nextNode))
            {
                continue;
            }

            // Skipping the neighbor if it has already been visited
            if (visitedNodes[nextNode.row][nextNode.col])
            {
                continue;
            }

            // Pairing the neighbor with the current node as its parent and pushing it onto the stack
            DfsStackEntry nextEntry = {nextNode, currentNode};
            nodeStack.push(nextEntry);

            // Updating the max stack size if the stack grew larger
            int updatedStackSize = nodeStack.size();
            if (updatedStackSize > maxSizeStack)
            {
                maxSizeStack = updatedStackSize;
            }
        }
    }

    // Saving the max stack size and returning the result if no path was found
    result.maxQueueOrStackSize = maxSizeStack;
    return result;
}

// Storing the stats and timing for one row in the benchmark table
struct BenchmarkRow
{
    string mazeLabel;
    string algoName;
    bool found = false;
    int pathSteps = 0;
    int nodesVisited = 0;
    int maxQueueOrStackSize = 0;
    double totalSeconds = 0.0;
    double avgSeconds = 0.0;
};

// Reading a maze from a .txt file line by line into a vector of strings
vector<string> loadMazeFromFile(const string& filePath)
{
    vector<string> mazeGrid;
    ifstream inputFile(filePath);

    // Adding each non-empty line from the file as a row in the maze
    string currentLine;
    while (getline(inputFile, currentLine))
    {
        if (!currentLine.empty())
        {
            mazeGrid.push_back(currentLine);
        }
    }

    return mazeGrid;
}

// Drawing '*' along the found path and printing the maze in the console
void printMazePath(
    const string& algoName,
    const vector<string>& mazeGrid,
    const SearchResult& searchResult,
    Node startNode,
    Node endNode)
{
    const char pathChar = '*';
    vector<string> markedGrid = mazeGrid;

    // Printing the step count and marking the path if a route was found
    if (searchResult.found)
    {
        cout << algoName << " Path (" << searchResult.pathSteps << " steps)" << endl;

        // Looping through every node in the path and marking it with '*'
        int pathNodeCount = searchResult.nodePath.size();
        for (int nodeIndex = 0; nodeIndex < pathNodeCount; nodeIndex += 1)
        {
            Node pathNode = searchResult.nodePath[nodeIndex];

            // Keeping 'S' and 'E' visible instead of overwriting them with '*'
            if (pathNode != startNode && pathNode != endNode)
            {
                markedGrid[pathNode.row][pathNode.col] = pathChar;
            }
        }
    }
    else
    {
        cout << algoName << " Path (No path)" << endl;
    }

    // Printing every row of the marked maze grid
    int numRows = markedGrid.size();
    for (int rowIndex = 0; rowIndex < numRows; rowIndex += 1)
    {
        cout << markedGrid[rowIndex] << endl;
    }

    cout << endl;
}

// Printing all benchmark rows in a table
void printBenchmarkTable(const vector<BenchmarkRow>& benchmarkRows, int numIterations)
{
    cout << "=== Benchmark Results (" << numIterations << " iterations per algorithm per maze) ===" << endl;

    // Printing column headers with fixed widths
    cout << left << setw(10) << "Maze"
         << left << setw(8) << "Algo"
         << left << setw(8) << "Found"
         << right << setw(12) << "Path Steps"
         << right << setw(15) << "Nodes Visited"
         << right << setw(17) << "Max Queue/Stack"
         << right << setw(13) << "Total (s)"
         << right << setw(15) << "Avg Run (s)" << endl;

    // Printing a divider line under the column headers
    cout << "--------------------------------------------------------------------------------------------------" << endl;

    // Looping through each saved benchmark row and printing its values
    int rowCount = benchmarkRows.size();
    for (int rowIndex = 0; rowIndex < rowCount; rowIndex += 1)
    {
        const BenchmarkRow& currentRow = benchmarkRows[rowIndex];

        // Converting the found boolean into "Yes" or "No" for the table
        string foundLabel = "No";
        if (currentRow.found)
        {
            foundLabel = "Yes";
        }

        // Printing the row with fixed decimal places for total and average seconds
        cout << left << setw(10) << currentRow.mazeLabel
             << left << setw(8) << currentRow.algoName
             << left << setw(8) << foundLabel
             << right << setw(12) << currentRow.pathSteps
             << right << setw(15) << currentRow.nodesVisited
             << right << setw(17) << currentRow.maxQueueOrStackSize
             << right << setw(13) << fixed << setprecision(6) << currentRow.totalSeconds
             << right << setw(15) << fixed << setprecision(8) << currentRow.avgSeconds
             << endl;
    }

    cout << endl;
}

// Running BFS and DFS on Maze 1 through Maze 4 and timing 1,000 runs of each
int main()
{
    const int numMazes = 4;
    const int numIterations = 1000;

    vector<BenchmarkRow> benchmarkRows;
    long long totalRunCheck = 0;

    // Looping through Maze 1 to Maze 4
    for (int mazeNum = 1; mazeNum <= numMazes; mazeNum += 1)
    {
        // Building the maze label and file path from the current maze number
        string mazeLabel = "Maze " + to_string(mazeNum);
        string filePath = "resources/maze" + to_string(mazeNum) + ".txt";
        vector<string> mazeGrid = loadMazeFromFile(filePath);

        // Finding the start node ('S') and end node ('E') in the loaded maze
        Node startNode = {-1, -1};
        Node endNode = {-1, -1};
        findStartAndEndNodes(mazeGrid, startNode, endNode);

        // Running BFS and DFS once to get their paths and node stats
        SearchResult bfsResult = solveBfs(mazeGrid, startNode, endNode);
        SearchResult dfsResult = solveDfs(mazeGrid, startNode, endNode);

        // Printing the maze header and showing the BFS path above the DFS path
        int numRows = mazeGrid.size();
        int numCols = mazeGrid[0].size();
        cout << "=== " << mazeLabel << " (" << numRows << "x" << numCols << ") ===" << endl;
        printMazePath("BFS", mazeGrid, bfsResult, startNode, endNode);
        printMazePath("DFS", mazeGrid, dfsResult, startNode, endNode);

        // Timing BFS across 1,000 runs in seconds
        StopWatch bfsTimer;
        for (int iterIndex = 0; iterIndex < numIterations; iterIndex += 1)
        {
            SearchResult timedBfsResult = solveBfs(mazeGrid, startNode, endNode);
            totalRunCheck = totalRunCheck + timedBfsResult.pathSteps;
            totalRunCheck = totalRunCheck + timedBfsResult.nodesVisited;
        }
        double bfsTotalTime = bfsTimer.elapsed_time() / 1000000000.0;
        double bfsAvgTime = bfsTotalTime / numIterations;

        // Saving the BFS benchmark row for the final table
        benchmarkRows.push_back({
            mazeLabel,
            "BFS",
            bfsResult.found,
            bfsResult.pathSteps,
            bfsResult.nodesVisited,
            bfsResult.maxQueueOrStackSize,
            bfsTotalTime,
            bfsAvgTime
        });

        // Timing DFS across 1,000 runs in seconds
        StopWatch dfsTimer;
        for (int iterIndex = 0; iterIndex < numIterations; iterIndex += 1)
        {
            SearchResult timedDfsResult = solveDfs(mazeGrid, startNode, endNode);
            totalRunCheck = totalRunCheck + timedDfsResult.pathSteps;
            totalRunCheck = totalRunCheck + timedDfsResult.nodesVisited;
        }
        double dfsTotalTime = dfsTimer.elapsed_time() / 1000000000.0;
        double dfsAvgTime = dfsTotalTime / numIterations;

        // Saving the DFS benchmark row for the final table
        benchmarkRows.push_back({
            mazeLabel,
            "DFS",
            dfsResult.found,
            dfsResult.pathSteps,
            dfsResult.nodesVisited,
            dfsResult.maxQueueOrStackSize,
            dfsTotalTime,
            dfsAvgTime
        });
    }

    // Printing the final comparison table for all mazes
    printBenchmarkTable(benchmarkRows, numIterations);

    // Printing the running total so the compiler does not skip the 1,000-run loops
    cout << "Total run check: " << totalRunCheck << endl;

    return 0;
}