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

#include <l4/sys/cxx/consts>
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
L4_RPC_DEF(L4Re::Rm::add_rescue_jump);
L4_RPC_DEF(L4Re::Rm::remove_rescue_jump);

namespace L4Re
{

static Direct_rm *
direct_rm_for(l4_cap_idx_t rm_cap) noexcept
{
  Env const *env = Env::env();
  Direct_rm *direct_rm = env->direct_rm();

  // A direct implementation is published only for the environment's
  // canonical RM capability slot. Aliases in other slots use IPC.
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

      l4_addr_t direct_start = *start;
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

      e = direct_rm->direct_attach(direct_start, size, flags, mem.cap(), offs,
                                   align, mem.cap().cap(), direct_name_ptr,
                                   direct_name_len, backing_offset);
      if (e >= 0)
        *start = direct_start;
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
    page_in(*start, size, flags.region_flags() & F::RWX, task);

  return 0;
}

l4_ret_t
Rm::detach(l4_addr_t start, unsigned long size, L4::Cap<Dataspace> *mem,
           L4::Cap<L4::Task> task, unsigned flags) const noexcept
{
  l4_addr_t rstart = 0, rsize = 0;
  l4_cap_idx_t mem_cap = L4_INVALID_CAP;
  l4_ret_t e;
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    e = direct_rm->direct_detach(start, size, flags, rstart, rsize, mem_cap);
  else
    e = detach_t::call(c(), start, size, flags, rstart, rsize, mem_cap);

  if (L4_UNLIKELY(e < 0))
    return e;

  if (mem)
    *mem = L4::Cap<L4Re::Dataspace>(mem_cap);

  if (e & Unmapped_range)
    // Hide Unmapped_range bit. Some callers incorrectly treat anything except
    // zero as failure.
    return e & ~Unmapped_range;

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

      l4_addr_t direct_start = *start;
      l4_ret_t e = direct_rm->direct_reserve_area(direct_start, size, flags,
                                                  align);
      if (e >= 0)
        *start = direct_start;

      return e;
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

      l4_addr_t direct_addr = *addr;
      unsigned long direct_size = *size;
      Rm::Offset direct_offset = 0;
      Rm::Flags direct_flags(0);
      L4::Cap<Dataspace> direct_mem;

      l4_ret_t e = direct_rm->direct_find(direct_addr, direct_size,
                                          direct_offset, direct_flags,
                                          direct_mem);
      if (e < 0)
        return e;

      *addr = direct_addr;
      *size = direct_size;
      *offset = direct_offset;
      *flags = direct_flags;
      *m = direct_mem;
      return e;
    }

  return find_t::call(c(), addr, size, flags, offset, m);
}

l4_ret_t
Rm::get_info(l4_addr_t addr, L4::Ipc::String<char> &name,
             Rm::Offset &backing_offset) const noexcept
{
  if (Direct_rm *direct_rm = direct_rm_for(c().cap()))
    {
      char *name_data = name.data;
      unsigned name_capacity = name.length;
      if (!name_data || name_capacity == 0)
        return -L4_EINVAL;

      // Use local output storage so the direct server does not access
      // caller-provided memory while the RM lock is held.
      char direct_name[Direct_rm::Max_name_len + 1] = {};
      unsigned direct_name_len = 0;
      Rm::Offset direct_backing_offset = 0;

      l4_ret_t e = direct_rm->direct_get_info(addr, direct_name,
                                              sizeof(direct_name),
                                              direct_name_len,
                                              direct_backing_offset);
      if (e < 0)
        return e;

      unsigned i;
      unsigned src_len = direct_name_len ? direct_name_len - 1 : 0;
      for (i = 0; i < src_len && i < name_capacity - 1; ++i)
        name_data[i] = direct_name[i];

      name.length = i + 1;
      name_data[i] = '\0';
      backing_offset = direct_backing_offset;
      return e;
    }

  return get_info_t::call(c(), addr, name, backing_offset);
}

l4_ret_t
Rm::page_in(l4_addr_t start, unsigned long size, Rm::Region_flags rights,
            L4::Cap<L4::Task> dst) const noexcept
{
  if (rights & ~F::RWX)
    return -L4_EINVAL;

  if (size == 0 || !(rights & F::R))
    return 0;

  if (start + size - 1 < start)
    return -L4_EINVAL;

  auto rwin = L4::Ipc::Rcv_fpage::mem(0, L4_WHOLE_ADDRESS_SPACE, 0, dst);

  l4_addr_t min_addr  = L4::trunc_page(start);
  l4_addr_t max_addr  = L4::round_page(start + size) - 1;

  while (min_addr < max_addr)
    {
      L4::Ipc::Snd_fpage fp;
      page_in_fn helper = nullptr;
      if (l4_ret_t err = page_in_t::call(c(), min_addr, max_addr, rights, rwin,
                                         fp, &helper);
          err < 0)
        return err;

      // ITAS, which is in the same task, will let us jump to the hander. That
      // way, the thread itself will do the work. The helper is supposed to
      // handle the full range...
      if (helper)
        {
          // The ITAS only pages the current task. Trying to page for a foreign
          // task is not supported.
          if (dst)
            return -L4_EINVAL;

          return helper(min_addr, max_addr, rights);
        }

      min_addr += l4_addr_t{1} << fp.rcv_order();
    }

  return 0;
}

}
