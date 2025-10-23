#pragma once

// Line-following module
void line_following_setup();
void line_following_step();

// Wall-following module
void wall_following_setup();
void wall_following_step();


enum RobotMode {
    MODE_WALL_FOLLOW,
    MODE_MAZE_SOLVE
};

extern RobotMode currentMode;
