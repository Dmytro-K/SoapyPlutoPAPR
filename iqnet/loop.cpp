// SPDX-License-Identifier: MIT
#include "loop.hpp"

#include "common.hpp"

#include <algorithm>
#include <atomic>
#include <climits>
#include <mutex>
#include <thread>
#include <uv.h>
#ifdef _WIN32
#include <mmsystem.h>
#else
#include <signal.h>
#endif

#if UV_VERSION_HEX < 0x011b00
#error "libuv 1.27 or later is needed"
#endif

namespace iqnet
{

int ms_until(const clk::time_point &deadline)
{
    const long long us =
        std::chrono::duration_cast<std::chrono::microseconds>(deadline - clk::now()).count();
    return us <= 0 ? 0 : int(std::min<long long>((us + 999) / 1000, INT_MAX));
}

namespace
{

// libuv leaves a callback for power events, and with a console a thread, behind in the process.
// They must not point into a library that has been unloaded.
void stay_loaded()
{
#ifdef _WIN32
    static std::once_flag once;
    std::call_once(once, [] {
        HMODULE self = nullptr;
        GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_PIN | GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS,
                           reinterpret_cast<LPCWSTR>(&stay_loaded), &self);
    });
#endif
}

// A thread started meanwhile gets no signals: they are for the threads of the application,
// where they interrupt what it waits for.
class SignalsBlocked
{
public:
#ifndef _WIN32
    SignalsBlocked()
    {
        sigset_t all;
        sigfillset(&all);
        pthread_sigmask(SIG_SETMASK, &all, &before);
    }
    ~SignalsBlocked()
    {
        pthread_sigmask(SIG_SETMASK, &before, nullptr);
    }

private:
    sigset_t before;
#else
    SignalsBlocked()
    {
    }
#endif
};

}  // namespace

struct IoLoop::Impl
{
    explicit Impl(IoLoop &o) : owner(o)
    {
    }

    IoLoop &owner;
    uv_loop_t loop;
    uv_timer_t deadline;  // of pump()
    uv_timer_t timer;
    uv_async_t async;
    uv_prepare_t prepare;
    uv_idle_t idle;
    std::thread thread;
    std::atomic<bool> quit{false};
    bool expired = false;
    int closing = 0;

    template <typename T> static uv_handle_t *handle(T &h)
    {
        return reinterpret_cast<uv_handle_t *>(&h);
    }
    static Impl &of(const uv_loop_t *l)
    {
        return *static_cast<Impl *>(l->data);
    }

    static void call(const std::function<void()> &f)
    {
        if (f)
            f();
    }
};

IoLoop::IoLoop() : impl(new Impl(*this))
{
    stay_loaded();
    Impl &m = *impl;
    int r = uv_loop_init(&m.loop);
    if (r != 0)
        throw Error(IQNET_ERR_INTERNAL, std::string("iqnet: event loop: ") + uv_strerror(r));
    m.loop.data = &m;
    r = uv_async_init(&m.loop, &m.async, [](uv_async_t *h) {
        Impl &i = Impl::of(h->loop);
        if (i.quit)
            uv_stop(h->loop);
        else
            Impl::call(i.owner.on_wake);
    });
    if (r != 0)
    {
        uv_loop_close(&m.loop);
        throw Error(IQNET_ERR_INTERNAL, std::string("iqnet: event loop: ") + uv_strerror(r));
    }
    uv_timer_init(&m.loop, &m.deadline);
    uv_timer_init(&m.loop, &m.timer);
    uv_idle_init(&m.loop, &m.idle);
    uv_prepare_init(&m.loop, &m.prepare);
    // before the next sleep, not after this one: libuv for Windows before 1.45 handles what has
    // arrived only at the beginning of the next round
    uv_prepare_start(&m.prepare,
                     [](uv_prepare_t *h) { Impl::call(Impl::of(h->loop).owner.on_iteration); });
}

// every socket on the loop must be closed
IoLoop::~IoLoop()
{
    stop_thread();
    Impl &m = *impl;
    for (uv_handle_t *h : {Impl::handle(m.async), Impl::handle(m.deadline), Impl::handle(m.timer),
                           Impl::handle(m.idle), Impl::handle(m.prepare)})
        uv_close(h, nullptr);
    uv_run(&m.loop, UV_RUN_DEFAULT);  // until the last handle is gone
    const int r = uv_loop_close(&m.loop);
    if (r != 0)
        logmsg(IQNET_LOG_ERROR, "iqnet: closing the event loop: %s", uv_strerror(r));
}

bool IoLoop::pump(const clk::time_point &deadline, const std::function<bool()> &done)
{
    Impl &m = *impl;
    m.expired = false;
    uv_update_time(&m.loop);  // the cached time may be from the previous call
    uv_timer_start(
        &m.deadline, [](uv_timer_t *h) { Impl::of(h->loop).expired = true; },
        uint64_t(ms_until(deadline)), 0);
    while (!done() && !m.expired)
        uv_run(&m.loop, UV_RUN_ONCE);
    uv_timer_stop(&m.deadline);
    return done();
}

void IoLoop::poll_once()
{
    uv_run(&impl->loop, UV_RUN_NOWAIT);
}

void IoLoop::start_thread()
{
    Impl &m = *impl;
    m.quit = false;
    const SignalsBlocked blocked;
    m.thread = std::thread([&m] {
        while (!m.quit)
            uv_run(&m.loop, UV_RUN_DEFAULT);
    });
}

void IoLoop::stop_thread()
{
    Impl &m = *impl;
    if (!m.thread.joinable())
        return;
    m.quit = true;
    uv_async_send(&m.async);
    m.thread.join();
    m.quit = false;
}

void IoLoop::wake()
{
    uv_async_send(&impl->async);
}

void IoLoop::set_timer(const int ms)
{
    Impl &m = *impl;
    if (ms == 0)
    {
        uv_timer_stop(&m.timer);
        return;
    }
    uv_update_time(&m.loop);
    uv_timer_start(
        &m.timer, [](uv_timer_t *h) { Impl::call(Impl::of(h->loop).owner.on_timer); },
        uint64_t(ms), 0);
}

void IoLoop::spin(const bool on)
{
    // an active idle handle keeps libuv from sleeping
    if (on)
        uv_idle_start(&impl->idle, [](uv_idle_t *) {});
    else
        uv_idle_stop(&impl->idle);
}

uv_loop_s *IoLoop::uv()
{
    return &impl->loop;
}

void IoLoop::close(uv_handle_s *handle)
{
    Impl &m = *impl;
    m.closing++;
    uv_close(handle, [](uv_handle_t *h) { Impl::of(h->loop).closing--; });
    while (m.closing != 0)
        uv_run(&m.loop, UV_RUN_ONCE);
}

FineTimer::FineTimer()
{
#ifdef _WIN32
    timeBeginPeriod(1);
#endif
}

FineTimer::~FineTimer()
{
#ifdef _WIN32
    timeEndPeriod(1);
#endif
}

}  // namespace iqnet
