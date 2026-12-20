// SPDX-License-Identifier: MIT
// The event loop of one stream or control connection, on libuv.
//
// A libuv loop belongs to one thread at a time. Here it belongs to the caller during start and
// stop (request and reply, with pump()), and to the I/O thread of the stream between
// start_thread() and stop_thread(). wake() is the only call other threads may make meanwhile.
// The header does without uv.h: on Windows that would bring windows.h to every user.
#pragma once

#include <chrono>
#include <functional>
#include <memory>

struct uv_loop_s;
struct uv_handle_s;

namespace iqnet
{

typedef std::chrono::steady_clock clk;

// time left until the deadline: rounded up to 1 ms, 0 when it has passed
int ms_until(const clk::time_point &deadline);

class IoLoop
{
public:
    IoLoop();  // throws Error
    ~IoLoop();
    IoLoop(const IoLoop &) = delete;
    IoLoop &operator=(const IoLoop &) = delete;

    /** Run the loop in this thread until done() or the deadline. @return done() */
    bool pump(const clk::time_point &deadline, const std::function<bool()> &done);
    void poll_once();  // handle what is ready, never blocks

    void start_thread();  // throws std::system_error
    void stop_thread();   // no effect if it does not run
    void wake();          // any thread: on_wake runs soon; several calls may give one

    void set_timer(const int ms);  // on_timer once after this time, 0 = not any more
    void spin(const bool on);      // look at the sockets again and again instead of sleeping

    // Called by the thread that owns the loop. Set them before start_thread().
    std::function<void()> on_wake;
    std::function<void()> on_timer;
    std::function<void()> on_iteration;  // after the events of every round

    uv_loop_s *uv();
    void close(uv_handle_s *handle);  // returns when libuv does not use it any more

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

/**
 * Windows wakes sleeping threads every 15.6 ms unless a program asks for more, too late for the
 * FIFO of the board. No effect on other systems.
 */
class FineTimer
{
public:
    FineTimer();
    ~FineTimer();
    FineTimer(const FineTimer &) = delete;
    FineTimer &operator=(const FineTimer &) = delete;
};

}  // namespace iqnet
