/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 * Author(s): Jan Klötzke <jan.kloetzke@kernkonzept.com>
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#include <l4/re/env>
#include <l4/re/error_helper>
#include <l4/sys/debugger.h>
#include <l4/sys/thread.h>

#include "lock.h"
#include "globals.h"

namespace {

/** Give the processor a hint while retaining a pure polling fallback. */
inline void spin_pause() noexcept
{
#if defined(__i386__) || defined(__x86_64__)
  __asm__ __volatile__("pause");
#elif defined(__arm__) || defined(__aarch64__)
  __asm__ __volatile__("yield");
#else
  __asm__ __volatile__("" ::: "memory");
#endif
}

}

bool Structural_lock::try_lock() noexcept
{
  unsigned expected = 0;
  return __atomic_compare_exchange_n(&_status, &expected, 1, false,
                                     __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

void Structural_lock::lock() noexcept
{
  if (try_lock())
    return;

  unsigned spins = 0;
  for (;;)
    {
      // Poll before attempting another exchange so that waiters do not
      // continuously request exclusive ownership of the lock's cache line.
      if (__atomic_load_n(&_status, __ATOMIC_RELAXED) == 0 && try_lock())
        return;

      if (++spins < Spin_limit)
        spin_pause();
      else
        {
          // Yielding does not block this waiter. A fixed-priority scheduler may
          // therefore select it again ahead of a lower-priority lock owner.
          l4_thread_yield();
          spins = 0;
        }
    }
}

void Structural_lock::unlock() noexcept
{
  __atomic_store_n(&_status, 0, __ATOMIC_RELEASE);
}

Rw_lock::Rw_lock()
{
  _rd_sem = L4Re::make_unique_cap<L4::Semaphore>(Global::cap_alloc);
  L4Re::chkcap(_rd_sem.get(), "Rw_lock: alloc _rd_sem");
  L4Re::chksys(L4Re::Env::env()->factory()->create(_rd_sem.get()),
               "Rw_lock: create _rd_sem");
  l4_debugger_set_object_name(_rd_sem.cap(), "rd lock sem");

  _wr_sem = L4Re::make_unique_cap<L4::Semaphore>(Global::cap_alloc);
  L4Re::chkcap(_wr_sem.get(), "Rw_lock: alloc _wr_sem");
  L4Re::chksys(L4Re::Env::env()->factory()->create(_wr_sem.get()),
               "Rw_lock: create _wr_sem");
  l4_debugger_set_object_name(_wr_sem.cap(), "wr lock sem");
}

void Rw_lock::lock_read() noexcept
{
  bool sleep;

  do
    {
      unsigned status = __atomic_load_n(&_status, __ATOMIC_RELAXED);
      unsigned new_status;
      do
        {
          new_status = status;
          if (L4_UNLIKELY(status & Writers_mask))
            {
              // There is at least one writer. We'll queue us in the _rd_sem
              // from where the (last) writer will wake us upon leaving.
              new_status += Blocked_readers_inc;
              sleep = true;
            }
          else
            {
              // No writer. Add myself as active reader.
              new_status += Active_readers_inc;
              sleep = false;
            }
        }
      while (!__atomic_compare_exchange_n(&_status, &status, new_status, true,
                                          __ATOMIC_ACQUIRE, __ATOMIC_RELAXED));

      if (L4_UNLIKELY(sleep))
        _rd_sem->down();
    }
  while (sleep);
}

void Rw_lock::unlock_read() noexcept
{
  unsigned status = __atomic_sub_fetch(&_status, Active_readers_inc, __ATOMIC_RELEASE);

  // Release one waiting writer if we were the last active reader.
  if (L4_UNLIKELY((status & Active_readers_mask) == 0 && (status & Writers_mask) != 0))
    _wr_sem->up();
}

void Rw_lock::lock_write() noexcept
{
  unsigned status = __atomic_fetch_add(&_status, Writers_inc, __ATOMIC_ACQUIRE);

  // Sleep if there were any readers or writers
  if (status != 0)
    _wr_sem->down();
}

void Rw_lock::unlock_write() noexcept
{
  unsigned status = __atomic_load_n(&_status, __ATOMIC_RELAXED);
  unsigned new_status;
  do
    {
      new_status = status - Writers_inc;
      // If we were the last writer, we are the one that releases all blocked
      // readers.
      if ((new_status & Writers_mask) == 0)
        new_status &= ~Blocked_readers_mask;
    }
  while (!__atomic_compare_exchange_n(&_status, &status, new_status, true,
                                      __ATOMIC_RELEASE, __ATOMIC_RELAXED));

  if (new_status & Writers_mask)
    // Writers are waiting. Release one...
    _wr_sem->up();
  else
    // If we were the last writer, release the readers...
    for (unsigned i = (status & Blocked_readers_mask) >> Blocked_readers_shift;
         i > 0;
         --i)
      _rd_sem->up();
}


Mutex::Mutex()
: _waitqueue(L4Re::chkcap(L4Re::make_unique_cap<L4::Semaphore>(Global::cap_alloc),
                          "Mutex alloc failed"))
{
  L4Re::chksys(L4Re::Env::env()->factory()->create(_waitqueue.get()),
               "Rw_lock: create _rd_sem");
  l4_debugger_set_object_name(_waitqueue.cap(), "Mutex");
}

void Mutex::lock() noexcept
{
  unsigned status = __atomic_fetch_add(&_status, 1, __ATOMIC_ACQUIRE);
  if (status != 0)
    _waitqueue->down();
}

void Mutex::unlock() noexcept
{
  unsigned status = __atomic_sub_fetch(&_status, 1, __ATOMIC_RELEASE);
  if (status != 0)
    _waitqueue->up();
}
