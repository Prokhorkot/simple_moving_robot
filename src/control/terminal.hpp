#pragma once

#include <ncurses.h>

namespace moving_robot::control {

class Terminal {
    public:
        Terminal() {
            initscr();
            cbreak();
            noecho();
            keypad(stdscr, TRUE);
        }
        ~Terminal() { endwin(); }
};

}  // namespace moving_robot::control
