/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 * Author(s): Jan Klötzke <jan.kloetzke@kernkonzept.com>
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#include <l4/re/env>
#include <l4/re/error_helper>
#include <l4/sys/assert.h>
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

Region_content_lock::Writer_waiter::~Writer_waiter() noexcept
{
  if (_lock)
    _lock->unlock_write(*this);
}

bool Region_content_lock::lock_read() noexcept
{
  unsigned status = __atomic_load_n(&_status, __ATOMIC_RELAXED);
  for (;;)
    {
      if ((status & Writer_waiting) || (status & Reader_mask) == Reader_mask)
        return false;

      unsigned new_status = status + 1;
      if (__atomic_compare_exchange_n(&_status, &status, new_status, true,
                                      __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
        return true;
    }
}

void Region_content_lock::unlock_read() noexcept
{
  // Release the protected accesses and acquire a waiting writer's publication
  // before the final reader retrieves its waiter.
  unsigned status = __atomic_fetch_sub(&_status, 1, __ATOMIC_ACQ_REL);
  l4_assert(status & Reader_mask);

  // If this was the final reader, the resulting status contains only the
  // writer flag. The writer cannot reclaim its stack waiter until we wake it,
  // so it is safe to retrieve the semaphore after publishing the decrement.
  if (status == (Writer_waiting | 1))
    {
      Writer_waiter *writer = __atomic_load_n(&_writer, __ATOMIC_ACQUIRE);
      l4_assert(writer);

      // The writer may reclaim its stack waiter as soon as it is awakened.
      L4::Cap<L4::Semaphore> semaphore = writer->_semaphore;
      // A failed wake would otherwise leave the writer blocked indefinitely.
      L4Re::chkipc(semaphore->up(),
                   "Region_content_lock: wake writer");
    }
}

bool Region_content_lock::lock_write(Writer_waiter &waiter) noexcept
{
  l4_assert(!waiter._lock);
  if (!waiter._semaphore.is_valid())
    return false;

  // The caller has already made the node transitional under its structural
  // lock, which prevents a second writer from reaching this point. Keep the CAS
  // nevertheless so future callers cannot overwrite the stack waiter owned by
  // an already active transaction.
  Writer_waiter *expected = nullptr;
  if (!__atomic_compare_exchange_n(&_writer, &expected, &waiter, false,
                                   __ATOMIC_RELEASE, __ATOMIC_RELAXED))
    return false;

  // Publish the waiter before announcing it to the last departing reader. The
  // atomic transition also determines whether any admitted readers remain.
  unsigned status = __atomic_fetch_or(&_status, Writer_waiting,
                                      __ATOMIC_ACQ_REL);
  l4_assert(!(status & Writer_waiting));
  waiter._lock = this;

  if (status & Reader_mask)
    {
      // An up() racing ahead of down() is retained by the semaphore, avoiding a
      // lost wakeup between announcing the writer and going to sleep. Fail
      // rather than continuing without having drained the readers.
      L4Re::chksys(waiter._semaphore->down(),
                   "Region_content_lock: wait for readers");

      // Pair with the last reader's release instead of relying on the
      // semaphore operation as a C++ memory-ordering primitive.
      unsigned drained = __atomic_load_n(&_status, __ATOMIC_ACQUIRE);
      l4_assert(!(drained & Reader_mask));
    }

  return true;
}

void Region_content_lock::unlock_write(Writer_waiter &waiter) noexcept
{
  l4_assert(waiter._lock == this);

  unsigned status = __atomic_fetch_and(&_status, ~Writer_waiting,
                                       __ATOMIC_RELEASE);
  l4_assert(status & Writer_waiting);
  l4_assert(!(status & Reader_mask));

  Writer_waiter *expected = &waiter;
  bool removed = __atomic_compare_exchange_n(&_writer, &expected, nullptr,
                                              false, __ATOMIC_RELEASE,
                                              __ATOMIC_RELAXED);
  l4_assert(removed);
  waiter._lock = nullptr;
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
