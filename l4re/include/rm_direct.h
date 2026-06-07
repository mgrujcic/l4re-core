#pragma once

#include <l4/sys/types.h>
#include <l4/sys/capability>
#include <l4/re/rm>
#include <l4/re/dataspace>

namespace L4Re {

class L4_EXPORT Direct_rm {
public:
  virtual ~Direct_rm() = default;

  virtual l4_ret_t direct_attach(l4_addr_t *start,
                                 unsigned long size,
                                 Rm::Flags flags,
                                 L4::Cap<L4Re::Dataspace> mem,
                                 Rm::Offset offs,
                                 unsigned char align,
                                 l4_cap_idx_t client_cap_idx,
                                 char const *name,
                                 Rm::Offset backing_offset) noexcept = 0;

  virtual l4_ret_t direct_detach(l4_addr_t addr,
                                 unsigned long size,
                                 unsigned flags,
                                 l4_addr_t &start,
                                 l4_addr_t &rsize,
                                 l4_cap_idx_t &mem_cap) noexcept = 0;
};

}
