#include <iostream>
#include <cstdio>
#include <string>
#include <cstring>
#include <cmath>
#include <math.h>
#include "jsoncpp/json.h"
using namespace std;

/* Global variables*/
// Initial 9×9 Go board (does NOT include the opponent’s last move yet)
int board[9][9] = { {0} };

// Helper array for liberty-search DFS
bool dfs_air_visit[9][9];

// Helper array for eye-breaking detection
bool visitBoard[9][9];

// Direction vectors: up, left, down, right
const int cx[] = { -1, 0, 1, 0 };
const int cy[] = { 0, -1, 0, 1 };

// Offsets for the 3×3 neighborhood
const int px[8] = { -1, 0, 1, -1, 1, -1, 0, 1 };
const int py[8] = { -1, -1, -1, 0, 0, 1, 1, 1 };

// Monte-Carlo Tree node
typedef struct treeNode {
    treeNode* parent;          // Parent node
    treeNode* children[81];    // Child nodes
    int nodeBoard[9][9];       // Board position at this node
    int childrenAction[81][2]; // Candidate moves for children
    int sizeOfChildrenAction;  // Total candidate moves
    int pointOfChildrenAction; // Number of expanded child nodes
    double value;              // Accumulated value
    int n;                     // Visit count
    double UCB;                // Upper Confidence Bound
} treeNode;

// Total number of simulations
int N;

// Root of the search tree
treeNode* root;

/* Utility: inside-board check*/
bool inBorder(int x, int y) { return x >= 0 && y >= 0 && x < 9 && y < 9; }

/* Liberty (air) detection*/
// DFS on the initial board
bool dfs_airByBoard(int fx, int fy) {
    dfs_air_visit[fx][fy] = true;
    bool flag = false;
    for (int dir = 0; dir < 4; dir++) {
        int dx = fx + cx[dir], dy = fy + cy[dir];
        if (inBorder(dx, dy)) {
            if (board[dx][dy] == 0)
                flag = true;
            if (board[dx][dy] == board[fx][fy] && !dfs_air_visit[dx][dy])
                if (dfs_airByBoard(dx, dy))
                    flag = true;
        }
    }
    return flag;
}

// DFS on a node’s board
bool dfs_air(treeNode* node, int fx, int fy) {
    dfs_air_visit[fx][fy] = true;
    bool flag = false;
    for (int dir = 0; dir < 4; dir++) {
        int dx = fx + cx[dir], dy = fy + cy[dir];
        if (inBorder(dx, dy)) {
            if (node->nodeBoard[dx][dy] == 0)
                flag = true;
            if (node->nodeBoard[dx][dy] == node->nodeBoard[fx][fy] && !dfs_air_visit[dx][dy])
                if (dfs_air(node, dx, dy))
                    flag = true;
        }
    }
    return flag;
}

// DFS on an arbitrary board snapshot
bool dfs_airByNowBoard(int nowBoard[9][9], int fx, int fy) {
    dfs_air_visit[fx][fy] = true;
    bool flag = false;
    for (int dir = 0; dir < 4; dir++) {
        int dx = fx + cx[dir], dy = fy + cy[dir];
        if (inBorder(dx, dy)) {
            if (nowBoard[dx][dy] == 0)
                flag = true;
            if (nowBoard[dx][dy] == nowBoard[fx][fy] && !dfs_air_visit[dx][dy])
                if (dfs_airByNowBoard(nowBoard, dx, dy))
                    flag = true;
        }
    }
    return flag;
}

/* Move legality testers
   (color: 1 = black, -1 = white)*/
// On the initial board
bool judgeAvailableByBoard(int fx, int fy, int col) {
    if (board[fx][fy]) return false;             // Occupied
    board[fx][fy] = col;
    memset(dfs_air_visit, 0, sizeof(dfs_air_visit));
    if (!dfs_airByBoard(fx, fy)) {               // Suicide?
        board[fx][fy] = 0;
        return false;
    }
    for (int dir = 0; dir < 4; dir++) {
        int dx = fx + cx[dir], dy = fy + cy[dir];
        if (inBorder(dx, dy)) {
            if (board[dx][dy] && !dfs_air_visit[dx][dy])
                if (!dfs_airByBoard(dx, dy)) {   // Capture friendly group?
                    board[fx][fy] = 0;
                    return false;
                }
        }
    }
    board[fx][fy] = 0;
    return true;
}

// On a given node
bool judgeAvailable(treeNode* node, int fx, int fy, int col) {
    if (node->nodeBoard[fx][fy]) return false;
    node->nodeBoard[fx][fy] = col;
    memset(dfs_air_visit, 0, sizeof(dfs_air_visit));
    if (!dfs_air(node, fx, fy)) {
        node->nodeBoard[fx][fy] = 0;
        return false;
    }
    for (int dir = 0; dir < 4; dir++) {
        int dx = fx + cx[dir], dy = fy + cy[dir];
        if (inBorder(dx, dy)) {
            if (node->nodeBoard[dx][dy] && !dfs_air_visit[dx][dy])
                if (!dfs_air(node, dx, dy)) {
                    node->nodeBoard[fx][fy] = 0;
                    return false;
                }
        }
    }
    node->nodeBoard[fx][fy] = 0;
    return true;
}

// On an arbitrary board array
bool judgeAvailableByNowBoard(int nowBoard[9][9], int fx, int fy, int col) {
    if (nowBoard[fx][fy]) return false;
    nowBoard[fx][fy] = col;
    memset(dfs_air_visit, 0, sizeof(dfs_air_visit));
    if (!dfs_airByNowBoard(nowBoard, fx, fy)) {
        nowBoard[fx][fy] = 0;
        return false;
    }
    for (int dir = 0; dir < 4; dir++) {
        int dx = fx + cx[dir], dy = fy + cy[dir];
        if (inBorder(dx, dy)) {
            if (nowBoard[dx][dy] && !dfs_air_visit[dx][dy])
                if (!dfs_airByNowBoard(nowBoard, dx, dy)) {
                    nowBoard[fx][fy] = 0;
                    return false;
                }
        }
    }
    nowBoard[fx][fy] = 0;
    return true;
}

/* Eye-breaking detection*/
// Helper DFS
bool judgeDestroyPoint(int nowBoard[9][9], int x, int y, int* second_x, int* second_y) {
    visitBoard[x][y] = true;
    for (int dir = 0; dir < 4; dir++) {
        int dx = x + cx[dir], dy = y + cy[dir];
        if (!inBorder(dx, dy) || visitBoard[dx][dy]) continue;
        if (nowBoard[dx][dy] == 1) {
            if (judgeDestroyPoint(nowBoard, dx, dy, second_x, second_y)) return true;
        } else if (nowBoard[dx][dy] == 0) {
            if (!judgeAvailableByNowBoard(nowBoard, dx, dy, -1)) { // False eye?
                *second_x = dx;
                *second_y = dy;
                return true;
            }
        }
    }
    return false;
}

// Main eye-breaking tester
bool destroyPoint(int nowBoard[9][9], int x, int y, int* second_x, int* second_y) {
    if (!inBorder(x, y)) return false;
    memset(visitBoard, 0, sizeof(visitBoard));
    nowBoard[x][y] = 1;
    bool isDestroyPoint = judgeDestroyPoint(nowBoard, x, y, second_x, second_y);
    nowBoard[x][y] = 0;
    return isDestroyPoint;
}

/* Generate all legal moves into position[][]*/
// Using the initial board
int judgeAvailablePositionsByBoard(int position[9][9]) {
    memset(position, 0, 324);
    int sum = 0;
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (judgeAvailableByBoard(i, j, 1)) {
                sum++;
                position[i][j] = 1;
            }
        }
    }
    return sum;
}

// Using a specific node
int judgeAvailablePositions(treeNode* node, int position[9][9]) {
    memset(position, 0, 324);
    int sum = 0;
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (judgeAvailable(node, i, j, 1)) {
                sum++;
                position[i][j] = 1;
            }
        }
    }
    return sum;
}

/* Child action generation*/
// For a given node
void getChildPosition(treeNode* node) {
    int position[9][9];
    node->sizeOfChildrenAction = judgeAvailablePositions(node, position);
    int k = 0;
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (position[i][j]) {
                node->childrenAction[k][0] = i;
                node->childrenAction[k][1] = j;
                k++;
            }
        }
    }
}

// Opening heuristics for the root (first few moves)
void getChildPositionPre() {
    int position[9][9];
    judgeAvailablePositions(root, position);
    int size = 0, ix = 0, jy = 0;
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (position[i][j]) {
                // Prefer corners
                if ((i == 0 && j == 0) || (i == 0 && j == 8) ||
                    (i == 8 && j == 0) || (i == 8 && j == 8)) {
                    root->childrenAction[size][0] = i;
                    root->childrenAction[size][1] = j;
                    size++;
                    continue;
                }
                // Otherwise prefer moves adjacent to opponent stones
                for (int k = 0; k < 8; k++) {
                    ix = i + px[k];
                    jy = j + py[k];
                    if (inBorder(ix, jy) && root->nodeBoard[ix][jy] == -1) {
                        root->childrenAction[size][0] = i;
                        root->childrenAction[size][1] = j;
                        size++;
                        break;
                    }
                }
            }
        }
    }
    root->sizeOfChildrenAction = size;
}

// Mid-game heuristic for root
void getChildPositionMid(int x, int y) {
    int candidateAction[9][9];
    bool isPoint[9][9];
    int size = 0;
    bool isP = false;
    memset(isPoint, 0, sizeof(isPoint));
    root->sizeOfChildrenAction = judgeAvailablePositions(root, candidateAction);
    board[x][y] = 1;

    int point_x = 0, point_y = 0;
    int k = 0;
    // 1) Moves that break opponent eyes
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (judgeAvailableByBoard(i, j, 1)) {
                isP = destroyPoint(board, i, j, &point_x, &point_y);
                if (isP && !isPoint[point_x][point_y] && candidateAction[point_x][point_y]) {
                    size++;
                    isPoint[point_x][point_y] = true;
                }
            }
        }
    }
    // 2) Supporting moves & mirrored points
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (candidateAction[i][j]) {
                isP = destroyPoint(board, i, j, &point_x, &point_y);
                if (isP) {
                    if (!isPoint[i][j]) {
                        size++;
                        isPoint[i][j] = true;
                    }
                    if (candidateAction[point_x][point_y] && !isPoint[point_x][point_y]) {
                        size++;
                        isPoint[point_x][point_y] = true;
                    }
                }
            }
        }
    }
    // Populate child list
    if (size > 0) {
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 9; j++) {
                if (isPoint[i][j]) {
                    root->childrenAction[k][0] = i;
                    root->childrenAction[k][1] = j;
                    k++;
                }
            }
        }
        root->sizeOfChildrenAction = size;
    } else { // Fallback: all legal moves
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 9; j++) {
                if (candidateAction[i][j]) {
                    root->childrenAction[k][0] = i;
                    root->childrenAction[k][1] = j;
                    k++;
                }
            }
        }
    }
}

/* Node creation*/
treeNode* iniNode(treeNode* parent, int x, int y) {
    treeNode* node = new treeNode;
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            node->nodeBoard[i][j] = -(parent->nodeBoard[i][j]);
        }
    }
    node->nodeBoard[x][y] = -1;  // Play at (x,y)
    node->parent = parent;
    node->value = 0;
    node->n = 0;
    node->pointOfChildrenAction = 0;
    getChildPosition(node);
    return node;
}

/* Selection & expansion*/
treeNode* expandNode(treeNode* root) {
    // 1) If no moves: terminal
    if (root->sizeOfChildrenAction == 0) return root;

    // 2) Expand an unvisited child
    if (root->sizeOfChildrenAction > root->pointOfChildrenAction) {
        treeNode* node = iniNode(root,
                                 root->childrenAction[root->pointOfChildrenAction][0],
                                 root->childrenAction[root->pointOfChildrenAction][1]);
        root->children[root->pointOfChildrenAction] = node;
        root->pointOfChildrenAction++;
        return node;
    }

    // 3) Otherwise select child with max UCB
    for (int i = 0; i < root->pointOfChildrenAction; i++) {
        root->children[i]->UCB =
            (root->children[i]->value) / double(root->children[i]->n) +
            0.2 * sqrt(log(double(N)) / double(root->children[i]->n));
    }
    int maxNode = 0;
    double maxUCB = 0;
    for (int i = 0; i < root->pointOfChildrenAction; i++) {
        if (maxUCB < root->children[i]->UCB) {
            maxNode = i;
            maxUCB = root->children[i]->UCB;
        }
    }
    return expandNode(root->children[maxNode]);
}

/* Rollout evaluation (very simple heuristic)*/
int expandAction(treeNode* node) {
    int sum_a = 0;  // Legal black moves
    int sum_b = 0;  // Legal white moves
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            if (judgeAvailable(node, i, j, 1)) sum_a++;
            if (judgeAvailable(node, i, j, -1)) sum_b++;
        }
    }
    return sum_a - sum_b;
}

/* Back-propagation*/
void recallNode(treeNode* node, double val) {
    treeNode* path = node;
    int col = 0; // 0 = our turn, 1 = opponent
    while (path != NULL) {
        if (col == 1) {
            path->value += val;
            col--;
        } else {
            path->value -= val;
            col++;
        }
        path->n++;
        path = path->parent;
    }
    return;
}

/* Main program: reads JSON, runs MCTS, outputs decision*/
int main() {
    srand(clock());
    string str;

    /* Read input JSON */
    getline(cin, str);
    int start = clock();
    int timeout = int(0.98 * double(CLOCKS_PER_SEC));

    Json::Reader reader;
    Json::Value input;
    reader.parse(str, input);

    /* Restore board state from history */
    int turnID = input["responses"].size();  // responses length
    int x, y, k = 0;
    for (int i = 0; i < turnID; i++) {
        // Opponent moves
        x = input["requests"][i]["x"].asInt();
        y = input["requests"][i]["y"].asInt();
        if (x != -1) board[x][y] = 1;

        // Our moves
        x = input["responses"][i]["x"].asInt();
        y = input["responses"][i]["y"].asInt();
        if (x != -1) board[x][y] = -1;
        k++;
    }
    x = input["requests"][turnID]["x"].asInt();
    y = input["requests"][turnID]["y"].asInt();  // Opponent’s last move

    int start_x = x, start_y = y;
    /* board[][] now holds the full current position.
       start_x/start_y = opponent’s latest move.
       Our stones are -1. */

    /* Initialize root node */
    N = 0;
    root = new treeNode;
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 9; j++) {
            root->nodeBoard[i][j] = -(board[i][j]);
        }
    }
    if (inBorder(start_x, start_y)) root->nodeBoard[start_x][start_y] = -1;
    root->parent = NULL;
    root->value = 0;
    root->n = 0;
    root->pointOfChildrenAction = 0;

    if (k <= 8)          getChildPositionPre();                // Opening
    else if (k <= 38)    getChildPositionMid(start_x, start_y);// Mid-game
    else                 getChildPosition(root);               // Default

    /* Monte-Carlo simulation */
    while (clock() - start < timeout) {
        N++;
        treeNode* node = expandNode(root);
        recallNode(node, double(expandAction(node)));
    }

    /* Select best child */
    int maxNode[81] = {0};
    int sizeOfMaxNode = 0;
    int maxVal = INT_MIN;
    for (int i = 0; i < root->pointOfChildrenAction; i++) {
        if (maxVal < root->children[i]->value) {
            memset(maxNode, 0, sizeof(maxNode));
            sizeOfMaxNode = 0;
            maxNode[sizeOfMaxNode++] = i;
            maxVal = root->children[i]->value;
        } else if (maxVal == root->children[i]->value) {
            maxNode[sizeOfMaxNode++] = i;
        }
    }

    /* Decision */
    int random = rand() % sizeOfMaxNode;
    int new_y = root->childrenAction[maxNode[random]][1];
    int new_x = root->childrenAction[maxNode[random]][0];

    /*********** Decision result: play at (new_x, new_y) ***********/

    /* Output JSON */
    Json::Value ret;
    Json::Value action;
    action["x"] = new_x;
    action["y"] = new_y;
    ret["response"] = action;
    ret["debug"] = turnID;

    Json::FastWriter writer;
    cout << writer.write(ret) << endl;
    return 0;
}
