#include "wake_pipe.hpp"

#include <cerrno>
#include <stdexcept>
#include <system_error>

#include <fcntl.h>
#include <unistd.h>

namespace moving_robot::control {

WakePipe::WakePipe() {
    if (pipe2(descriptors_, O_NONBLOCK | O_CLOEXEC) == -1) {
        throw std::system_error(errno, std::generic_category(), "create terminal wake pipe");
    }
}

WakePipe::~WakePipe() {
    close(descriptors_[0]);
    close(descriptors_[1]);
}

int WakePipe::read_fd() const {
    return descriptors_[0];
}

void WakePipe::notify() const {
    const char notification = 0;
    ssize_t written;
    do {
        written = write(descriptors_[1], &notification, sizeof(notification));
    } while (written == -1 && errno == EINTR);

    if (written == -1 && errno != EAGAIN) {
        throw std::system_error(errno, std::generic_category(), "signal terminal wake pipe");
    }
}

void WakePipe::consume_notification() const {
    char notification;
    ssize_t count;
    do {
        count = read(read_fd(), &notification, sizeof(notification));
    } while (count == -1 && errno == EINTR);

    if (count == 0) {
        throw std::runtime_error("terminal wake pipe closed");
    }
    if (count == -1 && errno != EAGAIN) {
        throw std::system_error(errno, std::generic_category(), "read terminal wake pipe");
    }
}

}  // namespace moving_robot::control
