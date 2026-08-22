/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#pragma once

#include <l4/cxx/avl_tree>
#include <l4/re/unique_cap>
#include <l4/sys/capability>
#include <l4/sys/semaphore>
#include <l4/sys/types.h>
#include <l4/sys/utcb.h>

#include "lock.h"

/**
 * Map registered thread UTCBs to their stable writer-wait semaphores.
 *
 * The registry does not own its entries. Each entry owns its semaphore
 * capability and must be constructed before insertion, remain alive and
 * unchanged while linked, and be removed before it is destroyed. This keeps
 * entry and semaphore creation outside the registry critical section; under
 * contention, the registry lock itself may use its semaphore wait queues.
 *
 * Readers may execute in parallel, while mutations are serialized by the
 * registry's reader-writer lock. Lookup returns only a copy of the semaphore
 * capability and never exposes an AVL node or a held lock.
 */
class Thread_wait_registry
{
public:
  /** Intrusive registry node, intended to be embedded in per-thread state. */
  class Entry : public cxx::Avl_tree_node
  {
    friend class Thread_wait_registry;

  public:
    Entry(l4_utcb_t *utcb,
          L4Re::Unique_cap<L4::Semaphore> &&semaphore) noexcept
    : _utcb(utcb), _semaphore(cxx::move(semaphore))
    {}

    Entry(Entry const &) = delete;
    Entry(Entry &&) = delete;
    Entry &operator=(Entry const &) = delete;
    Entry &operator=(Entry &&) = delete;

    l4_utcb_t *utcb() const noexcept
    { return _utcb; }

    L4::Cap<L4::Semaphore> semaphore() const noexcept
    { return _semaphore.get(); }

  private:
    l4_utcb_t *const _utcb;
    L4Re::Unique_cap<L4::Semaphore> _semaphore;
  };

  Thread_wait_registry() = default;

  Thread_wait_registry(Thread_wait_registry const &) = delete;
  Thread_wait_registry &operator=(Thread_wait_registry const &) = delete;

  /**
   * Copy the semaphore registered for `utcb`.
   *
   * The read lock is released before this function returns, so callers may
   * subsequently block on the returned semaphore without retaining a registry
   * dependency. An invalid capability indicates that no entry exists.
   */
  L4::Cap<L4::Semaphore> find(l4_utcb_t *utcb) noexcept;

  /**
   * Publish an already constructed entry.
   *
   * Intrusive publication itself performs no allocation.
   *
   * \retval 0           Entry inserted.
   * \retval -L4_EEXIST  An entry for the UTCB already exists.
   * \retval -L4_EINVAL  An argument is invalid.
   */
  l4_ret_t insert(Entry &entry) noexcept;

  /**
   * Unpublish an entry and return it to its owner.
   *
   * On success, `removed` may be destroyed after this function returns. Thread
   * teardown must ensure that the thread identified by `utcb` can no longer
   * perform a lookup before removing its stable semaphore.
   *
   * \retval 0           Entry removed.
   * \retval -L4_ENOENT  No entry for the UTCB exists.
   * \retval -L4_EINVAL  An argument is invalid.
   */
  l4_ret_t remove(l4_utcb_t *utcb, Entry *&removed) noexcept;

private:
  struct Get_key
  {
    using Key_type = l4_addr_t;

    static Key_type key_of(Entry const *entry) noexcept
    { return reinterpret_cast<l4_addr_t>(entry->_utcb); }
  };

  using Tree = cxx::Avl_tree<Entry, Get_key>;

  static l4_addr_t key(l4_utcb_t const *utcb) noexcept
  { return reinterpret_cast<l4_addr_t>(utcb); }

  Rw_lock _lock;
  Tree _entries;
};
