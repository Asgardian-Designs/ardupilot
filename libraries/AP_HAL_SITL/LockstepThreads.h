/*
  Cooperative scheduling of SITL's threads under autotest lock-step.

  Without lock-step a SITL thread that waits for sim time sleeps in
  wall-clock steps (wait_clock's usleep) and runs alongside the main
  thread, so what it does, and when in sim time, depends on the host.
  Under lock-step every thread made by Scheduler::thread_create instead
  runs only when handed the token, and exactly one of the main thread
  and those threads runs at any moment:

  - a thread that would wait (delay, a semaphore it cannot take, a
    binary semaphore not yet signalled) records what it waits for and
    hands the token back to the main thread;
  - at the end of each frame, before the frame's ack, the main thread
    hands the token in turn, in the order the threads were created, to
    each thread whose wait is over at the current sim time, and waits
    for it to wait again; it repeats until no thread is due.

  So each thread's work happens at a fixed sim time, in a fixed order,
  and never at the same time as the main thread's. The work itself
  takes no sim time.

  A program that simulates no vehicle, Replay, has no driver: its main
  thread moves the clock, Replay to the time of each frame of the log it
  reads, and the threads due take their turns each time it does.
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <stdint.h>

namespace HALSITL {

class LockstepThreads {
public:
    // true for the whole process when it was started under lock-step
    // from frame 0 (SIM_LOCKSTEP set, not an execv reboot); never in
    // AP_Periph, which has no lock-step tick
    static bool enabled();

    // true when the calling thread is one this schedules
    static bool active();

    // in Scheduler::thread_create, before the thread exists: register
    // it, so it is due at the next frame end whatever the host does.
    // nullptr when not scheduling threads (the thread runs free)
    static void *register_thread(const char *name);
    // if the thread could not be created after all
    static void abandon(void *handle);
    // in the new thread, before its function: wait for its first turn
    static void thread_start(void *handle);
    // in the thread, once its function has returned
    static void thread_exit();

    // in a scheduled thread: wait until sim time reaches wake_us
    static void wait_until(uint64_t wake_us);

    // in a scheduled thread: wait until *generation differs from
    // seen_generation, or sim time reaches deadline_us (UINT64_MAX:
    // no deadline). The waker changes *generation, and only ever while
    // it holds the token, so no change can be missed.
    static void wait_for_change(const volatile uint32_t *generation,
                                uint32_t seen_generation,
                                uint64_t deadline_us);

    // in the main thread at the end of each frame, or, in a program
    // that simulates no vehicle (Replay), each time it moves the clock: run
    // every thread that is due at now_us
    static void run_due(uint64_t now_us);

    // true while the main thread is in run_due()
    static bool in_run_due();
};

}  // namespace HALSITL

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL
