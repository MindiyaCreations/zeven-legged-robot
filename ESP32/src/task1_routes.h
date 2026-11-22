#pragma once
// =============================================================================
//  task1_routes.h – Task 1 grid model and routes (pure data, no hardware)
//
//  3 x 3 nodes, 25 cm apart, numbered as on the arena sheet:
//
//        8 ---- 7 ---- 6            N
//        |      |      |          W + E
//        3 ---- 4 ---- 5            S
//        |      |      |
//        2 ---- 1 ---- 0    START (south-east of node 0)
//
//  The robot starts facing North (goes up to the bottom line, turns left) or
//  West (goes across to the right-hand line, turns right). When the ball holder
//  is seen ahead, the robot grabs the ball, backs off, U-turns and returns to
//  the node it came from; that node + heading is one of the 10 recovery states.
// =============================================================================

#include <stdint.h>

enum Heading : uint8_t { HEAD_N = 0, HEAD_E = 1, HEAD_S = 2, HEAD_W = 3 };
static const char *const HEADING_NAME[4] = {"N", "E", "S", "W"};

// turn: -1 = left, +1 = right, 2 = about-turn
inline Heading turnedHeading(Heading h, int8_t turn) {
  return (Heading)((h + 4 + turn) % 4);
}

// Turn needed to change heading from `from` to `to`: 0 straight, -1 left, +1 right, 2 about-turn
inline int8_t turnBetween(Heading from, Heading to) {
  const int d = ((int)to - (int)from + 4) % 4;
  return d == 3 ? -1 : (int8_t)d;
}

// Grid position of each node: column (west -> east) and row (south -> north)
constexpr uint8_t TASK1_NODES = 9;
constexpr uint8_t NODE_COL[TASK1_NODES] = {2, 1, 0, 0, 1, 2, 2, 1, 0};
constexpr uint8_t NODE_ROW[TASK1_NODES] = {0, 0, 0, 1, 1, 1, 2, 2, 2};

// Heading from node a to an adjacent node b; false if they are not neighbours
inline bool headingBetween(uint8_t a, uint8_t b, Heading &out) {
  if (a >= TASK1_NODES || b >= TASK1_NODES) return false;
  const int dc = (int)NODE_COL[b] - (int)NODE_COL[a];
  const int dr = (int)NODE_ROW[b] - (int)NODE_ROW[a];
  if (dc == 0 && dr == 1) out = HEAD_N;
  else if (dc == 1 && dr == 0) out = HEAD_E;
  else if (dc == 0 && dr == -1) out = HEAD_S;
  else if (dc == -1 && dr == 0) out = HEAD_W;
  else return false;
  return true;
}

constexpr uint8_t TASK1_MAX_ROUTE = 9;
struct Task1Route {
  uint8_t len;
  uint8_t nodes[TASK1_MAX_ROUTE];
};

// Search routes, driven after turning onto the first line (first node is 0)
constexpr Task1Route ROUTE_START_NORTH = {9, {0, 1, 2, 3, 4, 5, 6, 7, 8}};
constexpr Task1Route ROUTE_START_WEST  = {9, {0, 5, 6, 7, 4, 1, 2, 3, 8}};

// After the ball: back at `node` facing `heading`, the route to node 8 that
// never enters the ball holder's node
struct Task1Recovery {
  uint8_t node;
  Heading heading;
  Task1Route route;
};
constexpr uint8_t TASK1_RECOVERY_COUNT = 10;
constexpr Task1Recovery TASK1_RECOVERY[TASK1_RECOVERY_COUNT] = {
    {0, HEAD_E, {5, {0, 5, 4, 3, 8}}},
    {0, HEAD_S, {5, {0, 1, 2, 3, 8}}},
    {1, HEAD_E, {4, {1, 4, 3, 8}}},
    {2, HEAD_S, {5, {2, 1, 4, 7, 8}}},
    {3, HEAD_W, {2, {3, 8}}},
    {4, HEAD_W, {3, {4, 3, 8}}},
    {4, HEAD_N, {3, {4, 3, 8}}},
    {5, HEAD_S, {4, {5, 4, 3, 8}}},
    {6, HEAD_E, {5, {6, 5, 4, 3, 8}}},
    {7, HEAD_N, {2, {7, 8}}},
};

inline const Task1Route *findRecoveryRoute(uint8_t node, Heading heading) {
  for (const Task1Recovery &r : TASK1_RECOVERY) {
    if (r.node == node && r.heading == heading) return &r.route;
  }
  return nullptr;
}
