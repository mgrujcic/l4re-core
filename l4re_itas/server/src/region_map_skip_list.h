/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#pragma once

#include <l4/sys/types.h>

/**
 * Region map backed by a skip-list region index.
 *
 * Regions are stored in a skip-list index. Areas use an independent index.
 */
template<typename Hdlr, template<typename T> class Alloc>
class Skip_list_region_map
{
  static constexpr unsigned Max_height = 20;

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
