/*
  Cooperative scheduling of SITL's threads under autotest lock-step;
  see LockstepThreads.h.
 */
#include "LockstepThreads.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <AP_HAL/AP_HAL.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <errno.h>

using namespace HALSITL;

namespace {

enum class State : uint8_t {
    RUNNING,    // has the token
    WAIT_TIME,  // until sim time reaches wake_us
    WAIT_CHANGE,// until *generation changes, or sim time reaches wake_us
    EXITED,
};

struct Thread {
    uint8_t id;         // 1 and up, in creation order; the main thread is 0
    const char *name;
    State state;
    uint64_t wake_us;
    const volatile uint32_t *generation;
    uint32_t seen_generation;
    pthread_cond_t cond;
};

constexpr uint8_t MAX_THREADS = 64;

pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
pthread_cond_t main_cond = PTHREAD_COND_INITIALIZER;
Thread *threads[MAX_THREADS];
uint8_t num_threads;
uint8_t token;          // who may run: 0 the main thread, else a Thread's id
bool running_due;
thread_local Thread *self;

uint64_t wall_ms()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000U + ts.tv_nsec / 1000000U;
}

// with mtx held: hand the token back to the main thread and wait for
// this thread's next turn
void yield_and_wait(Thread *t)
{
    token = 0;
    pthread_cond_signal(&main_cond);
    while (token != t->id) {
        pthread_cond_wait(&t->cond, &mtx);
    }
    t->state = State::RUNNING;
}

}  // namespace

bool LockstepThreads::enabled()
{
#if defined(HAL_BUILD_AP_PERIPH)
    // AP_Periph has no lock-step tick and never calls run_due(), so a
    // thread it scheduled would wait for its first turn for ever; its
    // threads run free, as without lock-step
    return false;
#else
    static const bool v = getenv("SIM_LOCKSTEP") != nullptr &&
        getenv("SIM_LOCKSTEP_REBOOTED") == nullptr;
    return v;
#endif
}

bool LockstepThreads::active()
{
    return self != nullptr;
}

bool LockstepThreads::in_run_due()
{
    return running_due;
}

void *LockstepThreads::register_thread(const char *name)
{
    if (!enabled()) {
        return nullptr;
    }
    pthread_mutex_lock(&mtx);
    if (num_threads >= MAX_THREADS) {
        pthread_mutex_unlock(&mtx);
        ::fprintf(stderr, "HOST: LockstepThreads: more than %u threads; %s runs on wall time\n",
                  (unsigned)MAX_THREADS, name);
        return nullptr;
    }
    Thread *t = new Thread {};
    pthread_cond_init(&t->cond, nullptr);
    t->id = num_threads + 1;
    t->name = name;
    // due at the next frame end
    t->state = State::WAIT_TIME;
    t->wake_us = 0;
    threads[num_threads++] = t;
    pthread_mutex_unlock(&mtx);
    return t;
}

void LockstepThreads::abandon(void *handle)
{
    if (handle == nullptr) {
        return;
    }
    pthread_mutex_lock(&mtx);
    ((Thread *)handle)->state = State::EXITED;
    pthread_mutex_unlock(&mtx);
}

void LockstepThreads::thread_start(void *handle)
{
    if (handle == nullptr) {
        return;
    }
    Thread *t = (Thread *)handle;
    self = t;
    pthread_mutex_lock(&mtx);
    while (token != t->id) {
        pthread_cond_wait(&t->cond, &mtx);
    }
    t->state = State::RUNNING;
    pthread_mutex_unlock(&mtx);
}

void LockstepThreads::thread_exit()
{
    Thread *t = self;
    if (t == nullptr) {
        return;
    }
    pthread_mutex_lock(&mtx);
    t->state = State::EXITED;
    token = 0;
    pthread_cond_signal(&main_cond);
    pthread_mutex_unlock(&mtx);
    self = nullptr;
}

void LockstepThreads::wait_until(uint64_t wake_us)
{
    Thread *t = self;
    pthread_mutex_lock(&mtx);
    t->state = State::WAIT_TIME;
    t->wake_us = wake_us;
    yield_and_wait(t);
    pthread_mutex_unlock(&mtx);
}

void LockstepThreads::wait_for_change(const volatile uint32_t *generation,
                                      uint32_t seen_generation,
                                      uint64_t deadline_us)
{
    Thread *t = self;
    pthread_mutex_lock(&mtx);
    t->state = State::WAIT_CHANGE;
    t->generation = generation;
    t->seen_generation = seen_generation;
    t->wake_us = deadline_us;
    yield_and_wait(t);
    pthread_mutex_unlock(&mtx);
}

void LockstepThreads::run_due(uint64_t now_us)
{
    pthread_mutex_lock(&mtx);
    running_due = true;
    // a thread that is due again straight away (a zero wait) runs again;
    // cap the passes so one cannot hold the frame forever
    constexpr uint16_t MAX_PASSES = 1000;
    uint16_t pass;
    for (pass = 0; pass < MAX_PASSES; pass++) {
        bool ran = false;
        for (uint8_t i = 0; i < num_threads; i++) {
            Thread *t = threads[i];
            bool due = false;
            switch (t->state) {
            case State::WAIT_TIME:
                due = t->wake_us <= now_us;
                break;
            case State::WAIT_CHANGE:
                due = *t->generation != t->seen_generation || t->wake_us <= now_us;
                break;
            default:
                break;
            }
            if (!due) {
                continue;
            }
            token = t->id;
            pthread_cond_signal(&t->cond);
            // wait for it to wait again. Its work takes no sim time
            // however long it takes on the host; say so if that is long
            const uint64_t start_ms = wall_ms();
            uint64_t warned_ms = start_ms;
            while (token != 0) {
                struct timespec ts;
                clock_gettime(CLOCK_REALTIME, &ts);
                ts.tv_sec += 1;
                pthread_cond_timedwait(&main_cond, &mtx, &ts);
                const uint64_t now_ms = wall_ms();
                if (token != 0 && now_ms - warned_ms >= 10000) {
                    warned_ms = now_ms;
                    ::fprintf(stderr, "HOST: LockstepThreads: thread %s has run %u s of wall time without waiting\n",
                              t->name, unsigned((now_ms - start_ms) / 1000));
                }
            }
            ran = true;
        }
        if (!ran) {
            break;
        }
    }
    if (pass == MAX_PASSES) {
        static bool warned;
        if (!warned) {
            warned = true;
            ::fprintf(stderr, "LockstepThreads: a thread was due %u times in one frame\n",
                      (unsigned)MAX_PASSES);
        }
    }
    running_due = false;
    pthread_mutex_unlock(&mtx);
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL
