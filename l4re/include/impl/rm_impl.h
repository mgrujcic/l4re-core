/**
 * \file
 * \brief  Region map client stub implementation
 */
/*
 * (c) 2008-2009 Adam Lackorzynski <adam@os.inf.tu-dresden.de>,
 *               Alexander Warg <warg@os.inf.tu-dresden.de>
 *     economic rights: Technische Universität Dresden (Germany)
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */

#include <l4/bid_config.h>
#include <l4/re/rm>
#include <l4/re/dataspace>

#include <l4/sys/cxx/ipc_client>

#include <l4/sys/task>
#include <l4/sys/err.h>

#include <l4/re/env>
#include <l4/re/rm_direct.h>

L4_RPC_DEF(L4Re::Rm::reserve_area);
L4_RPC_DEF(L4Re::Rm::free_area);
L4_RPC_DEF(L4Re::Rm::attach);
L4_RPC_DEF(L4Re::Rm::detach);
L4_RPC_DEF(L4Re::Rm::get_regions);
L4_RPC_DEF(L4Re::Rm::get_areas);
L4_RPC_DEF(L4Re::Rm::find);
L4_RPC_DEF(L4Re::Rm::get_info);

namespace L4Re
{

static Direct_rm *
direct_rm_for(l4_cap_idx_t rm_cap) noexcept
{
  Env const *env = Env::env();
  Direct_rm *direct_rm = env->direct_rm();

  if (direct_rm && l4_capability_equal(env->rm().cap(), rm_cap))
    return direct_rm;

  return nullptr;
}

l4_ret_t
Rm::attach(l4_addr_t *start, unsigned long size, Rm::Flags flags,
           L4::Ipc::Cap<Dataspace> mem, Rm::Offset offs,
           unsigned char align, L4::Cap<L4::Task> const task,
           char const *name, Rm::Offset backing_offset) const noexcept
{
  if ((flags & F::Rights_mask) == Flags(0)
      || (flags & (F::Reserved | F::Kernel)))
    mem = L4::Ipc::Cap<L4Re::Dataspace>();

  char const n = '\0';
  l4_ret_t e;
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    {
      if (!start)
        return -L4_EINVAL;

      char direct_name[Direct_rm::Max_name_len + 1];
      unsigned direct_name_len = 0;
      char const *direct_name_ptr = nullptr;

      if (name)
        {
          // Direct calls do not get IPC copy-in. Copy the bounded debug name
          // before entering the RM operation, where the RM lock is held.
          while (direct_name_len < Direct_rm::Max_name_len
                 && name[direct_name_len])
            {
              direct_name[direct_name_len] = name[direct_name_len];
              ++direct_name_len;
            }

          direct_name[direct_name_len] = '\0';
          direct_name_ptr = direct_name;
        }

      e = direct_rm->direct_attach(*start, size, flags, mem.cap(), offs, align,
                                   mem.cap().cap(), direct_name_ptr,
                                   direct_name_len, backing_offset);
    }
  else
    e = attach_t::call(c(), start, size, flags, mem, offs, align,
                       mem.cap().cap(), name ? name : &n, backing_offset);

  if (e < 0)
    return e;

#ifdef CONFIG_MMU
  if ((flags & (F::Eager_map | F::No_eager_map)) == F::Eager_map)
#else
  if (!(flags & F::No_eager_map) && mem.is_valid())
#endif
    e = mem.cap()->map_region(offs, flags.map_flags(), *start, *start + size,
                              task);

  return e;
}

l4_ret_t
Rm::detach(l4_addr_t start, unsigned long size, L4::Cap<Dataspace> *mem,
           L4::Cap<L4::Task> task, unsigned flags) const noexcept
{
  l4_addr_t rstart = 0, rsize = 0;
  l4_cap_idx_t mem_cap = L4_INVALID_CAP;
  l4_ret_t e;
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    e = direct_rm->direct_detach(start, size, flags, rstart, rsize,
                                 mem_cap);
  else
    e = detach_t::call(c(), start, size, flags, rstart, rsize, mem_cap);

  if (L4_UNLIKELY(e < 0))
    return e;

  if (mem)
    *mem = L4::Cap<L4Re::Dataspace>(mem_cap);

  if (!task.is_valid())
    return e;

  rsize = l4_round_page(rsize);
  unsigned order = L4_LOG2_PAGESIZE;
  unsigned long sz = (1UL << order);
  for (unsigned long p = rstart; rsize; p += sz, rsize -= sz)
    {
      while (sz > rsize)
        {
          --order;
          sz >>= 1;
        }

      for (;;)
        {
          unsigned long m = sz << 1;
          if (m > rsize)
            break;

          if (p & (m - 1))
            break;

          ++order;
          sz <<= 1;
        }

      task->unmap(l4_fpage(p, order, L4_FPAGE_RWX),
                  L4_FP_ALL_SPACES);
    }

  return e;
}

l4_ret_t
Rm::reserve_area(l4_addr_t *start, unsigned long size, Rm::Flags flags,
                 unsigned char align) const noexcept
{
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    {
      if (!start)
        return -L4_EINVAL;

      return direct_rm->direct_reserve_area(*start, size, flags, align);
    }

  return reserve_area_t::call(c(), start, size, flags, align);
}

l4_ret_t
Rm::free_area(l4_addr_t addr) const noexcept
{
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    return direct_rm->direct_free_area(addr);

  return free_area_t::call(c(), addr);
}

l4_ret_t
Rm::find(l4_addr_t *addr, unsigned long *size, Rm::Offset *offset,
         L4Re::Rm::Flags *flags, L4::Cap<Dataspace> *m) noexcept
{
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    {
      if (!addr || !size || !offset || !flags || !m)
        return -L4_EINVAL;

      return direct_rm->direct_find(*addr, *size, *offset, *flags, *m);
    }

  return find_t::call(c(), addr, size, flags, offset, m);
}

l4_ret_t
Rm::get_info(l4_addr_t addr, L4::Ipc::String<char> &name,
             Rm::Offset &backing_offset) const noexcept
{
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    {
      if (!name.data || name.length == 0)
        return -L4_EINVAL;

      // Copy into a stack buffer to avoid faults while the RM lock is held.
      char direct_name[Direct_rm::Max_name_len + 1];
      unsigned direct_name_len = 0;

      l4_ret_t e = direct_rm->direct_get_info(addr, direct_name,
                                              sizeof(direct_name),
                                              direct_name_len,
                                              backing_offset);

      if (e < 0)
        return e;

      unsigned i;
      unsigned src_len = direct_name_len ? direct_name_len - 1 : 0;
      for (i = 0; i < src_len && i < name.length - 1; ++i)
        name.data[i] = direct_name[i];

      name.length = i + 1;
      name.data[i] = '\0';
      return L4_EOK;
    }

  return get_info_t::call(c(), addr, name, backing_offset);
}
}
