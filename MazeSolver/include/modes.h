#pragma once

// Line-following module
void line_following_setup();
void line_following_step();

// Wall-following module
void wall_following_setup();
void wall_following_step();

// Small maze module
void small_maze_setup();
void small_maze_step();

// Cross-mode handoff flags
extern volatile bool g_requestLineMode;  // request switch to LINE mode
extern volatile bool g_requestWallMode;  // request switch to WALL mode
extern volatile bool g_requestSmallMazeMode;  // request switch to SMALL_MAZE mode