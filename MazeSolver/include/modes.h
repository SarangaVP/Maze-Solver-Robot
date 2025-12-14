#pragma once

// Line-following module
void line_following_setup();
void line_following_step();

// Wall-following module
void small_wall_following_setup();
void small_wall_following_step();

void wall_following_setup();
void wall_following_step();

// Cross-mode handoff flags
extern volatile bool g_requestLineMode;  // request switch to LINE mode
extern volatile bool g_requestWallMode;  // request switch to WALL mode