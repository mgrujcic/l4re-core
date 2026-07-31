/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#pragma once

#include <l4/cxx/std_alloc>
#include <l4/re/util/region_mapping_types>
#include <l4/sys/consts.h>
#include <l4/sys/err.h>
#include <l4/sys/types.h>

#include "lock.h"

/**
 * Region map backed by a skip-list region index.
 *
 * Regions are stored in a skip-list index. Areas use an independent index.
 *
 * Structural locks are always acquired before a region's content lock. Once
 * the content lock is held, structural locks may be released while accessing
 * the range and handler. Traversal may inspect a range while holding the
 * node's structural lock, so changing a range requires both structural and
 * content-write protection.
 *
 * A node's lifecycle state is protected by its structural lock. Adding and
 * deleting nodes remain structurally linked and reserve their ranges, but are
 * invisible to read operations.
 */
template<typename Hdlr, template<typename T> class Alloc>
class Skip_list_region_map
{
  static constexpr unsigned Max_height = 20;

  enum class Region_state : unsigned char
  {
    Adding,
    Live,
    Deleting,
  };

  struct Region_node;

  // TODO: Consider cache-line-rounded node classes with height-sized link
  // storage to reduce tower memory without requiring a second allocation.
  struct Forward_links
  {
    /// Protects links, and the containing node's range and lifecycle state.
    mutable Mutex lock;
    Region_node *next[Max_height] = {};
  };

  struct List_head
  {
    Forward_links links;
  };

  struct Region_node
  {
    L4Re::Util::Region range;
    unsigned char height;
    Region_state state;
    Forward_links links;

    /**
     * Protects range and handler access independently of structural traversal.
     *
     * Acquire this lock while `links.lock` is held. Future unlinking must
     * prevent new handoffs and acquire this lock for writing before reclaiming
     * the node.
     */
    mutable Rw_lock content_lock;
    Hdlr handler;

    Region_node(L4Re::Util::Region const &range, unsigned char height,
                Hdlr const &handler) noexcept
    : range(range), height(height), state(Region_state::Adding),
      handler(handler)
    {}
  };

  using Region_allocator = Alloc<Region_node>;

  List_head _region_head;
  Region_allocator _region_alloc;
  l4_addr_t _start;
  l4_addr_t _end;

  static unsigned char height_for(l4_addr_t addr) noexcept
  {
    unsigned long bits = addr >> L4_PAGESHIFT;

    // Mix page numbers so regularly spaced mappings still produce an
    // approximately geometric height distribution.
    bits ^= bits >> 16;
    bits *= 0x7feb352dUL;
    bits ^= bits >> 15;
    bits *= 0x846ca68bUL;
    bits ^= bits >> 16;

    unsigned char height = 1;
    while (height < Max_height && (bits & 1UL))
      {
        ++height;
        bits >>= 1;
      }

    return height;
  }

  Region_node *
  make_region_node(L4Re::Util::Region const &range,
                   Hdlr const &handler) noexcept
  {
    Region_node *node = _region_alloc.alloc();
    if (!node)
      return nullptr;

    return new (node, cxx::Nothrow())
      Region_node(range, height_for(range.start()), handler);
  }

  void free_region_node(Region_node *node) noexcept
  {
    if (!node)
      return;

    node->~Region_node();
    _region_alloc.free(node);
  }

  class Content_read_guard
  {
    Rw_lock *_lock = nullptr;

  public:
    Content_read_guard() noexcept = default;

    ~Content_read_guard() noexcept
    {
      if (_lock)
        _lock->unlock_read();
    }

    Content_read_guard(Content_read_guard const &) = delete;
    Content_read_guard &operator=(Content_read_guard const &) = delete;

    void lock(Rw_lock &lock) noexcept
    {
      lock.lock_read();
      _lock = &lock;
    }
  };

  /**
   * Private RAII handle for a content-read-locked region.
   */
  class Locked_region
  {
    friend class Skip_list_region_map;

    Content_read_guard _content_guard;
    Region_node const *_node = nullptr;

    void lock(Region_node const *node) noexcept
    {
      _content_guard.lock(node->content_lock);
      _node = node;
    }

  public:
    Locked_region() noexcept = default;

    L4Re::Util::Region const &range() const noexcept
    { return _node->range; }

    Hdlr const &handler() const noexcept
    { return _node->handler; }
  };

  /**
   * Lock the first mapped region overlapping `query`.
   *
   * Traversal holds the current entry's structural lock and acquires the next
   * entry's structural lock before inspecting it. If traversal advances, the
   * next entry remains locked while the previous entry is released.
   *
   * On a match, the content lock is acquired before structural protection is
   * released. `locked` then provides access to the content-locked node.
   * Transitional nodes are invisible to readers. At level zero, traversal
   * couples past them to find a later live region that also overlaps `query`.
   */
  l4_ret_t
  lock_region(L4Re::Util::Region const &query,
              Locked_region &locked) const noexcept
  {
    Forward_links const *current = &_region_head.links;
    current->lock.lock();

    for (unsigned level = Max_height; level-- > 0;)
      for (;;)
        {
          Region_node const *next = current->next[level];
          if (!next)
            break;

          next->links.lock.lock();

          if (next->range < query)
            {
              current->lock.unlock();
              current = &next->links;
              continue;
            }

          if (level == 0 && !(query < next->range))
            {
              if (next->state == Region_state::Live)
                {
                  locked.lock(next);

                  current->lock.unlock();
                  next->links.lock.unlock();
                  return L4_EOK;
                }

              current->lock.unlock();
              current = &next->links;
              continue;
            }

          next->links.lock.unlock();
          break;
        }

    current->lock.unlock();
    return -L4_ENOENT;
  }

protected:
  void set_limits(l4_addr_t start, l4_addr_t end) noexcept
  {
    _start = start;
    _end = end;
  }

public:
  using Key_type = L4Re::Util::Region;
  using Region_handler = Hdlr;
  using Page_fault_failure = L4Re::Util::Page_fault_failure;

  Skip_list_region_map(l4_addr_t start, l4_addr_t end) noexcept
  : _start(start), _end(end)
  {}

  l4_addr_t min_addr() const noexcept { return _start; }
  l4_addr_t max_addr() const noexcept { return _end; }

  /**
   * Resolve a page fault while keeping the region content read-locked.
   *
   * The lock keeps the range and handler stable through the mapping
   * operation.
   */
  l4_ret_t
  page_fault(l4_umword_t addr, typename Hdlr::Map_result &map_result,
             Page_fault_failure &failure) const noexcept
  {
    bool need_w = addr & 2;
    bool need_x = addr & 4;

    Locked_region locked;
    if (lock_region(Key_type(addr), locked) < 0)
      {
        failure = Page_fault_failure::No_region;
        return -L4_ENOMEM;
      }

    Hdlr const &handler = locked.handler();
    L4Re::Rm::Region_flags flags = handler.flags();

    if (!(flags & L4Re::Rm::F::W) && need_w)
      {
        failure = Page_fault_failure::Write_access;
        return -L4_EACCESS;
      }

    if (!(flags & L4Re::Rm::F::X) && need_x)
      {
        failure = Page_fault_failure::Execute_access;
        return -L4_EACCESS;
      }

    if (flags & (L4Re::Rm::F::Kernel | L4Re::Rm::F::Reserved))
      {
        failure = Page_fault_failure::Invalid_region;
        return -L4_ENODEV;
      }

    if (l4_ret_t err = handler.map(addr, locked.range(), need_w, &map_result))
      {
        failure = Page_fault_failure::Mapping;
        return err;
      }

    failure = Page_fault_failure::None;
    return L4_EOK;
  }

};
