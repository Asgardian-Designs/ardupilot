#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include "Semaphores.h"
#include "Scheduler.h"
#include "LockstepThreads.h"
#include <atomic>
#include <errno.h>
#include <stdio.h>
#include <time.h>

extern const AP_HAL::HAL& hal;

using namespace HALSITL;

// for the main thread under lock-step waiting inside a frame for a
// semaphore to be released (Semaphore::take)
static pthread_mutex_t released_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t released_cond = PTHREAD_COND_INITIALIZER;
static std::atomic<uint32_t> released_waiters;

// construct a semaphore
Semaphore::Semaphore()
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&_lock, &attr);
    _generation = 0;
}


bool Semaphore::give()
{
    take_count--;
    const bool released = take_count == 0;
    if (released) {
        _generation++;
        owner = (pthread_t)-1;
    }
    if (pthread_mutex_unlock(&_lock) != 0) {
        AP_HAL::panic("Bad semaphore usage");
    }
    // wake a main thread waiting inside a frame (see take()). It tries
    // the semaphore with released_mtx held, and this reads the count
    // after unlocking, so no release is missed
    if (released && released_waiters.load() != 0) {
        pthread_mutex_lock(&released_mtx);
        pthread_cond_broadcast(&released_cond);
        pthread_mutex_unlock(&released_mtx);
    }
    return true;
}

void Semaphore::check_owner() const
{
    // should probably make sure we're holding the semaphore here....
    if (owner != pthread_self()) {
        AP_HAL::panic("Wrong owner");
    }
}

bool Semaphore::take(uint32_t timeout_ms)
{
    if (LockstepThreads::active()) {
        // a thread under lock-step: if another holds it, wait for it to
        // be released (or the timeout, in sim time) at a frame end
        const uint64_t deadline_us = timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER ?
            UINT64_MAX : AP_HAL::micros64() + uint64_t(timeout_ms) * 1000U;
        while (true) {
            const uint32_t generation = _generation;
            if (take_nonblocking()) {
                return true;
            }
            if (AP_HAL::micros64() >= deadline_us) {
                return false;
            }
            LockstepThreads::wait_for_change(&_generation, generation, deadline_us);
        }
    }
    if (timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER &&
        LockstepThreads::enabled() &&
        hal.scheduler->in_main_thread() &&
        !LockstepThreads::in_run_due()) {
        // the main thread under lock-step: a thread holding it runs only
        // at frame ends, so let sim time pass, as a timed take does
        while (!take_nonblocking()) {
            Scheduler::from(hal.scheduler)->set_in_semaphore_take_wait(true);
            hal.scheduler->delay_microseconds(200);
            Scheduler::from(hal.scheduler)->set_in_semaphore_take_wait(false);
        }
        return true;
    }
    if (timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER && LockstepThreads::enabled()) {
        // the main thread inside a frame (its I/O procs, the frame end)
        // cannot let sim time pass; if a waiting thread holds this it
        // never gets its turn, so say so rather than hang silently. A
        // condition variable, not pthread_mutex_timedlock, so it works
        // the same on Linux and macOS
        pthread_mutex_lock(&released_mtx);
        released_waiters++;
        uint32_t waited_s = 0;
        while (!take_nonblocking()) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_sec += 10;
            if (pthread_cond_timedwait(&released_cond, &released_mtx, &ts) == ETIMEDOUT) {
                waited_s += 10;
                ::fprintf(stderr, "HOST: LockstepThreads: main thread waiting %u s for a semaphore inside a frame\n",
                          (unsigned)waited_s);
            }
        }
        released_waiters--;
        pthread_mutex_unlock(&released_mtx);
        return true;
    }
    if (timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER) {
        if (pthread_mutex_lock(&_lock) == 0) {
            owner = pthread_self();
            take_count++;
            return true;
        }
        return false;
    }
    if (take_nonblocking()) {
        owner = pthread_self();
        return true;
    }
    uint64_t start = AP_HAL::micros64();
    do {
        Scheduler::from(hal.scheduler)->set_in_semaphore_take_wait(true);
        hal.scheduler->delay_microseconds(200);
        Scheduler::from(hal.scheduler)->set_in_semaphore_take_wait(false);
        if (take_nonblocking()) {
            owner = pthread_self();
            return true;
        }
    } while ((AP_HAL::micros64() - start) < timeout_ms * 1000);
    return false;
}

bool Semaphore::take_nonblocking()
{
    if (pthread_mutex_trylock(&_lock) == 0) {
        owner = pthread_self();
        take_count++;
        return true;
    }
    return false;
}


/*
  binary semaphore using pthread condition variables
 */

BinarySemaphore::BinarySemaphore(bool initial_state) :
    AP_HAL::BinarySemaphore(initial_state)
{
    pthread_cond_init(&cond, NULL);
    pending = initial_state;
    _generation = 0;
}

bool BinarySemaphore::wait(uint32_t timeout_us)
{
    if (LockstepThreads::active()) {
        // a thread under lock-step: wait for the signal, or the timeout
        // in sim time, at a frame end
        const uint64_t deadline_us = AP_HAL::micros64() + timeout_us;
        while (true) {
            uint32_t generation;
            {
                WITH_SEMAPHORE(mtx);
                if (pending) {
                    pending = false;
                    return true;
                }
                generation = _generation;
            }
            if (AP_HAL::micros64() >= deadline_us) {
                return false;
            }
            LockstepThreads::wait_for_change(&_generation, generation, deadline_us);
        }
    }
    WITH_SEMAPHORE(mtx);
    if (!pending) {
        if (hal.scheduler->in_main_thread() ||
            Scheduler::from(hal.scheduler)->semaphore_wait_hack_required()) {
            /*
              when in the main thread we need to do a busy wait to ensure
              the clock advances
            */
            uint64_t end_us = AP_HAL::micros64() + timeout_us;
            struct timespec ts {};
            do {
                if (pending ||
                    pthread_cond_timedwait(&cond, &mtx._lock, &ts) == 0) {
                    // pending: signalled while this thread stepped the
                    // sim below, when no one was waiting on cond
                    pending = false;
                    return true;
                }
                hal.scheduler->delay_microseconds(10);
            } while (AP_HAL::micros64() < end_us);
            return false;
        }

        struct timespec ts;
        if (clock_gettime(CLOCK_REALTIME, &ts) != 0) {
            return false;
        }
        ts.tv_sec += timeout_us/1000000UL;
        ts.tv_nsec += (timeout_us % 1000000U) * 1000UL;
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_sec++;
            ts.tv_nsec -= 1000000000L;
        }
        if (pthread_cond_timedwait(&cond, &mtx._lock, &ts) != 0) {
            return false;
        }
    }
    pending = false;
    return true;
}

bool BinarySemaphore::wait_blocking(void)
{
    if (LockstepThreads::active()) {
        while (true) {
            uint32_t generation;
            {
                WITH_SEMAPHORE(mtx);
                if (pending) {
                    pending = false;
                    return true;
                }
                generation = _generation;
            }
            LockstepThreads::wait_for_change(&_generation, generation, UINT64_MAX);
        }
    }
    WITH_SEMAPHORE(mtx);
    if (!pending) {
        if (pthread_cond_wait(&cond, &mtx._lock) != 0) {
            return false;
        }
    }
    pending = false;
    return true;
}

void BinarySemaphore::signal(void)
{
    WITH_SEMAPHORE(mtx);
    if (!pending) {
        pending = true;
        _generation++;
        pthread_cond_signal(&cond);
    }
}

#endif  // CONFIG_HAL_BOARD
