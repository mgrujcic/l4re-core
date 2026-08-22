/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */

#include <l4/sys/err.h>

#include "thread_wait_registry.h"

L4::Cap<L4::Semaphore>
Thread_wait_registry::find(l4_utcb_t *utcb) noexcept
{
  if (!utcb)
    return L4::Cap<L4::Semaphore>::Invalid;

  Rw_lock_read_scope scope(_lock);

  Entry *entry = _entries.find_node(key(utcb));
  return entry ? entry->_semaphore.get()
               : L4::Cap<L4::Semaphore>::Invalid;
}

l4_ret_t
Thread_wait_registry::insert(Entry &entry) noexcept
{
  if (!entry._utcb || !entry._semaphore.is_valid())
    return -L4_EINVAL;

  Rw_lock_write_scope scope(_lock);

  bool inserted = _entries.insert(&entry).second;
  return inserted ? L4_EOK : -L4_EEXIST;
}

l4_ret_t
Thread_wait_registry::remove(l4_utcb_t *utcb, Entry *&removed) noexcept
{
  removed = nullptr;
  if (!utcb)
    return -L4_EINVAL;

  Rw_lock_write_scope scope(_lock);

  removed = _entries.remove(key(utcb));
  return removed ? L4_EOK : -L4_ENOENT;
}
