// -*- Mode: C++ -*-
// vim:ft=cpp
/**
 * \file
 * \brief Direct-call region mapper interface.
 */
#pragma once

#include <l4/sys/types.h>
#include <l4/sys/capability>
#include <l4/sys/err.h>
#include <l4/re/rm>
#include <l4/re/dataspace>

namespace L4Re
{

class L4_EXPORT Direct_rm
{
public:
  // Direct RM calls bypass IPC string marshalling. Region_map stores debug
  // names in a fixed-size, non-null-terminated buffer, so direct callers copy
  // only the bytes that can be retained by the RM implementation.
  static constexpr unsigned Max_name_len = 40;

  virtual ~Direct_rm() = default;

  virtual l4_ret_t direct_attach(l4_addr_t &start,
                                 unsigned long size,
                                 Rm::Flags flags,
                                 L4::Cap<L4Re::Dataspace> mem,
                                 Rm::Offset offs,
                                 unsigned char align,
                                 l4_cap_idx_t client_cap_idx,
                                 char const *name,
                                 unsigned name_len,
                                 Rm::Offset backing_offset) noexcept = 0;

  virtual l4_ret_t direct_detach(l4_addr_t addr,
                                 unsigned long size,
                                 unsigned flags,
                                 l4_addr_t &start,
                                 l4_addr_t &rsize,
                                 l4_cap_idx_t &mem_cap) noexcept = 0;

  virtual l4_ret_t direct_reserve_area(l4_addr_t &start,
                                       unsigned long size,
                                       Rm::Flags flags,
                                       unsigned char align) noexcept = 0;

  virtual l4_ret_t direct_free_area(l4_addr_t addr) noexcept = 0;

  virtual l4_ret_t direct_find(l4_addr_t &addr,
                               unsigned long &size,
                               Rm::Offset &offset,
                               Rm::Flags &flags,
                               L4::Cap<L4Re::Dataspace> &mem) noexcept = 0;

  virtual l4_ret_t direct_get_info(l4_addr_t addr,
                                   char *name,
                                   unsigned name_capacity,
                                   unsigned &name_len,
                                   Rm::Offset &backing_offset) noexcept = 0;

  static void direct_rm_touch_next_stack_page() noexcept
  {
    char anchor;
    l4_addr_t const page
      = l4_trunc_page(reinterpret_cast<l4_addr_t>(&anchor));
    volatile unsigned char *p
      = reinterpret_cast<volatile unsigned char *>(page - L4_PAGESIZE);

    unsigned char v = *p;
    *p = v;
  }
};

}
