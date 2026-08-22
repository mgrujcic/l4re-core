/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 * Author(s): Jan Klötzke <jan.kloetzke@kernkonzept.com>
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#pragma once

#include <l4/re/unique_cap>
#include <l4/sys/semaphore>

/**
 * Capability-free adaptive lock for short region-map structural updates.
 *
 * This lock deliberately has no kernel-backed wait queue. Contenders first
 * spin, because the protected skip-list link updates are expected to finish
 * quickly, and then yield their current time slice to avoid spinning without
 * bound. Yielding does not provide priority inheritance. Consequently, code
 * holding this lock must not invoke callbacks, RPCs, or unrelated blocking
 * operations. Ordered lock coupling may wait for the next structural lock
 * while retaining the current one.
 *
 * This is only an initial implementation. With fixed-priority scheduling, a
 * higher-priority waiter may keep running instead of the lower-priority lock
 * owner, preventing the owner from releasing the lock. This is particularly
 * problematic because an update may retain up to 20 structural locks. Replace
 * this lock with a queue-based implementation that can block waiters.
 */
class Structural_lock
{
public:
  Structural_lock() noexcept = default;

  Structural_lock(Structural_lock const &) = delete;
  Structural_lock &operator=(Structural_lock const &) = delete;

  void lock() noexcept;
  void unlock() noexcept;

private:
  static constexpr unsigned Spin_limit = 64;

  bool try_lock() noexcept;

  unsigned _status = 0;
};

class Structural_lock_guard
{
  Structural_lock &_lock;

public:
  explicit Structural_lock_guard(Structural_lock &lock) noexcept
  : _lock(lock)
  { lock.lock(); }

  ~Structural_lock_guard() noexcept
  { _lock.unlock(); }

  Structural_lock_guard(Structural_lock_guard const &) = delete;
  Structural_lock_guard(Structural_lock_guard &&) = delete;
  Structural_lock_guard &operator=(Structural_lock_guard const &) = delete;
  Structural_lock_guard &operator=(Structural_lock_guard &&) = delete;
};

/**
 * Content lock specialized for a structurally protected region node.
 *
 * This is deliberately not a general-purpose reader-writer lock. A reader is
 * admitted only while the caller holds the node's structural lock and has
 * observed the node in the live state. A writer first changes the node from
 * live to a transitional state while holding that same structural lock. It
 * releases the structural lock before claiming this lock and waiting.
 * Consequently, no new readers and no second writer can arrive while the
 * writer drains the readers admitted while the node was live.
 *
 * A writer either owns a still-private node or first makes a linked node
 * transitional under its structural lock. Its waiter borrows a semaphore
 * owned by the calling thread. The waiter may therefore live on that thread's
 * stack while the lock stores its address. The lock itself allocates no kernel
 * object. The semaphore must not be used by another simultaneous wait and must
 * remain valid through the complete write acquisition.
 */
class Region_content_lock
{
public:
  class Writer_waiter
  {
    friend class Region_content_lock;

    L4::Cap<L4::Semaphore> _semaphore;
    Region_content_lock *_lock = nullptr;

  public:
    explicit Writer_waiter(L4::Cap<L4::Semaphore> semaphore) noexcept
    : _semaphore(semaphore)
    {}

    ~Writer_waiter() noexcept;

    Writer_waiter(Writer_waiter const &) = delete;
    Writer_waiter(Writer_waiter &&) = delete;
    Writer_waiter &operator=(Writer_waiter const &) = delete;
    Writer_waiter &operator=(Writer_waiter &&) = delete;
  };

  Region_content_lock() noexcept = default;

  Region_content_lock(Region_content_lock const &) = delete;
  Region_content_lock &operator=(Region_content_lock const &) = delete;

  /**
   * Try to admit a reader.
   *
   * The current structurally protected lifecycle guarantees success after a
   * caller observes a live node. The failure result is retained for a future
   * optimistic traversal: if a writer becomes visible between observing the
   * lifecycle and incrementing the reader count, the caller can restart
   * instead of waiting behind it.
   */
  bool lock_read() noexcept;
  void unlock_read() noexcept;

  /**
   * Claim the sole writer slot and wait for existing readers to leave.
   *
   * The caller must own a still-private node or own a linked node's lifecycle
   * by changing its state under the structural lock. It must release that lock
   * before calling this potentially sleeping operation. That ownership makes a
   * second writer impossible. False defensively reports that the writer slot
   * was nevertheless occupied; it must be handled as a violated lifecycle
   * invariant. On success, `waiter` owns the write lock until destruction or an
   * explicit unlock_write().
   */
  bool lock_write(Writer_waiter &waiter) noexcept;
  void unlock_write(Writer_waiter &waiter) noexcept;

private:
  static constexpr unsigned Writer_waiting = 1U << 31;
  static constexpr unsigned Reader_mask = ~Writer_waiting;

  Writer_waiter *_writer = nullptr;
  unsigned _status = 0;
};

/**
 * A reader-writer lock.
 *
 * The implementation relies just on kernel primitives. We cannot use pthread
 * primitives in ITAS because libpthread is not available.
 *
 * \note A reader-writer lock instance can serve up to 1023 threads.
 */
class Rw_lock
{
public:
  Rw_lock();

  Rw_lock(Rw_lock const &) = delete;
  Rw_lock &operator=(Rw_lock const &) = delete;

  void lock_read() noexcept;
  void unlock_read() noexcept;
  void lock_write() noexcept;
  void unlock_write() noexcept;

private:
  static constexpr unsigned Active_readers_mask   = 0x0000'03ffU;
  static constexpr unsigned Active_readers_inc    = 0x0000'0001U;
  static constexpr unsigned Blocked_readers_mask  = 0x000f'fc00U;
  static constexpr unsigned Blocked_readers_inc   = 0x0000'0400U;
  static constexpr unsigned Blocked_readers_shift = 10;
  static constexpr unsigned Writers_mask          = 0x3ff0'0000U;
  static constexpr unsigned Writers_inc           = 0x0010'0000U;

  L4Re::Unique_cap<L4::Semaphore> _rd_sem;
  L4Re::Unique_cap<L4::Semaphore> _wr_sem;
  unsigned _status = 0;
};

class Rw_lock_read_scope
{
  Rw_lock &_lock;

public:
  Rw_lock_read_scope(Rw_lock &lock) : _lock(lock) { lock.lock_read(); }
  ~Rw_lock_read_scope() { _lock.unlock_read(); }

  Rw_lock_read_scope(const Rw_lock_read_scope &) = delete;
  Rw_lock_read_scope(Rw_lock_read_scope &&) = delete;
  Rw_lock_read_scope &operator=(const Rw_lock_read_scope &) = delete;
  Rw_lock_read_scope &operator=(Rw_lock_read_scope &&) = delete;
};

class Rw_lock_write_scope
{
  Rw_lock &_lock;

public:
  Rw_lock_write_scope(Rw_lock &lock) : _lock(lock) { lock.lock_write(); }
  ~Rw_lock_write_scope() { _lock.unlock_write(); }

  Rw_lock_write_scope(const Rw_lock_write_scope &) = delete;
  Rw_lock_write_scope(Rw_lock_write_scope &&) = delete;
  Rw_lock_write_scope &operator=(const Rw_lock_write_scope &) = delete;
  Rw_lock_write_scope &operator=(Rw_lock_write_scope &&) = delete;
};


/**
 * A simple mutex.
 *
 * \note A mutex instance can serve up to 2^32-1 threads.
 */
class Mutex
{
public:
  Mutex();

  Mutex(Mutex const &) = delete;
  Mutex &operator=(Mutex const &) = delete;

  void lock() noexcept;
  void unlock() noexcept;

private:
  L4Re::Unique_cap<L4::Semaphore> _waitqueue;
  unsigned _status = 0;
};

class Mutex_guard
{
  Mutex &_mutex;

public:
  Mutex_guard(Mutex &mutex) : _mutex(mutex) { mutex.lock(); }
  ~Mutex_guard() { _mutex.unlock(); }

  Mutex_guard(const Mutex_guard &) = delete;
  Mutex_guard(Mutex_guard &&) = delete;
  Mutex_guard &operator=(const Mutex_guard &) = delete;
  Mutex_guard &operator=(Mutex_guard &&) = delete;
};
