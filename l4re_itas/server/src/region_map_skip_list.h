/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#pragma once

#include <l4/re/util/region>
#include <l4/sys/types.h>

#include "lock.h"

/**
 * Region map backed by a skip-list region index.
 *
 * Regions are stored in a skip-list index. Areas use an independent index.
 *
 * Structural locks are always acquired before a region's content lock. Once
 * the content lock is held, structural locks may be released while accessing
 * the region handler.
 */
template<typename Hdlr, template<typename T> class Alloc>
class Skip_list_region_map
{
  static constexpr unsigned Max_height = 20;

  struct Region_node;

  // TODO: Consider cache-line-rounded node classes with height-sized link
  // storage to reduce tower memory without requiring a second allocation.
  struct Forward_links
  {
    /// Protects links during pessimistic traversal and updates.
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
    Forward_links links;

    /**
     * Protects handler access independently of structural traversal.
     *
     * Acquire this lock while `links.lock` is held. Future unlinking must
     * prevent new handoffs and acquire this lock for writing before reclaiming
     * the node.
     */
    mutable Rw_lock content_lock;
    Hdlr handler;

    Region_node(L4Re::Util::Region const &range, unsigned char height,
                Hdlr const &handler) noexcept
    : range(range), height(height), handler(handler)
    {}
  };

  using Region_allocator = Alloc<Region_node>;

  List_head _region_head;
  Region_allocator _region_alloc;
  l4_addr_t _start;
  l4_addr_t _end;

protected:
  void set_limits(l4_addr_t start, l4_addr_t end) noexcept
  {
    _start = start;
    _end = end;
  }

public:
  Skip_list_region_map(l4_addr_t start, l4_addr_t end) noexcept
  : _start(start), _end(end)
  {}

  l4_addr_t min_addr() const noexcept { return _start; }
  l4_addr_t max_addr() const noexcept { return _end; }
};
