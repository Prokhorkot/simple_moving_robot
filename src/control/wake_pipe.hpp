#pragma once

namespace moving_robot::control {

class WakePipe {
    public:
        WakePipe();
        ~WakePipe();

        WakePipe(const WakePipe&) = delete;
        WakePipe& operator=(const WakePipe&) = delete;

        int read_fd() const;
        void notify() const;
        void consume_notification() const;

    private:
        int descriptors_[2];
};

}  // namespace moving_robot::control
