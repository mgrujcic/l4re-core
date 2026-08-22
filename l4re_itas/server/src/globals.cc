/*
 * (c) 2008-2009 Adam Lackorzynski <adam@os.inf.tu-dresden.de>,
 *               Alexander Warg <warg@os.inf.tu-dresden.de>
 *     economic rights: Technische Universität Dresden (Germany)
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#include "region.h"
#include "globals.h"
#include "lock.h"
#include "thread_wait_registry.h"
#include <stdlib.h>
#include <l4/re/error_helper>
#include <l4/re/unique_cap>
#include <l4/umalloc/umalloc.h>
#include <l4/sys/kip.h>
#include <l4/sys/compiler.h>
#include <l4/crtn/initpriorities.h>
#include <l4/util/elf.h>

// internal uclibc symbol for ENV
extern char const **__environ;

namespace
{
  struct Cap_storage
  {
    Global::Cap_alloc::Storage<Global::Max_local_rm_caps> storage;
    L4Re::Util::Dbg dbg;
  };

  cxx::Static_container<Cap_storage> cap_storage;

  /*
   * libumalloc is used during early startup before capability allocation is
   * available. Install the callbacks only after this mutex has been explicitly
   * constructed; allocation before then is single-threaded.
   */
  cxx::Static_container<Mutex> heap_mutex;

  struct Itas_thread_waiter
  {
    Thread_wait_registry::Entry entry;

    Itas_thread_waiter()
    : entry(l4_utcb(), make_semaphore())
    {}

  private:
    static L4Re::Unique_cap<L4::Semaphore> make_semaphore()
    {
      auto semaphore = L4Re::chkcap(
        L4Re::make_unique_cap<L4::Semaphore>(Global::cap_alloc),
        "ITAS thread wait semaphore allocation failed");
      L4Re::chksys(L4Re::Env::env()->factory()->create(semaphore.get()),
                   "ITAS thread wait semaphore creation failed");
      return semaphore;
    }
  };

  cxx::Static_container<Itas_thread_waiter> itas_thread_waiter;

  void lock_heap() noexcept
  { heap_mutex->lock(); }

  void unlock_heap() noexcept
  { heap_mutex->unlock(); }

  umalloc_lock_ops const heap_lock_ops
  {
    lock_heap,
    unlock_heap,
  };
}

namespace Global
{
  L4::Cap<L4Re::Mem_alloc> allocator(L4::Cap_base::No_init);
  cxx::Static_container<Region_map_svr> local_rm;
  cxx::Static_container<Cap_alloc> cap_alloc;
  cxx::Static_container<Thread_wait_registry> thread_wait_registry;
  char const *const *argv;
  char const *const *envp;
  int argc;
  l4re_aux_t *l4re_aux;
  bool has_pf_tramp;

  L4::Cap<L4::Semaphore> current_thread_wait_semaphore() noexcept
  {
    L4::Cap<L4::Semaphore> semaphore
      = thread_wait_registry->find(l4_utcb());

    // Every thread that may update the local region map must be registered.
    // Continuing without a wait object could let a writer access live content.
    L4Re::chksys(semaphore.is_valid() ? L4_EOK : -L4_ENOENT,
                 "No wait semaphore registered for current thread");
    return semaphore;
  }

  void init();
  void init()
  {
    envp = __environ;
    l4_umword_t const *auxp = reinterpret_cast<l4_umword_t const *>(envp);
    while (*auxp)
      ++auxp;

    ++auxp;

    while (*auxp)
      {
        if (*auxp == AT_L4_AUX)
          l4re_aux = reinterpret_cast<l4re_aux_t *>(auxp[1]);
        auxp += 2;
      }

    cap_storage.construct();

    L4Re::Env *env = const_cast<L4Re::Env*>(L4Re::Env::env());
    cap_alloc.construct(Global::Max_local_rm_caps, &cap_storage->storage,
                        env->first_free_cap(), &cap_storage->dbg);
    env->first_free_cap(env->first_free_cap() + Global::Max_local_rm_caps);

    // Mutex construction allocates its semaphore capability from cap_alloc and
    // must therefore happen after cap_alloc is initialized.
    heap_mutex.construct();
    umalloc_set_lock_ops(&heap_lock_ops);

    // The ITAS dispatcher also executes region-map write operations, so it
    // needs a stable wait semaphore just like the application threads.
    thread_wait_registry.construct();
    itas_thread_waiter.construct();
    L4Re::chksys(thread_wait_registry->insert(itas_thread_waiter->entry),
                 "ITAS thread wait semaphore registration failed");

    L4::Cap<L4Re::Mem_alloc> obj = env->mem_alloc();

    if (!obj.is_valid())
      {
        Err(Err::Fatal).printf("could not find the base memory allocator\n");
        exit(-1);
      }

    allocator = obj;
    local_rm.construct();
    local_rm->init();

    has_pf_tramp = l4_kip_kernel_has_feature(l4re_kip(), "pf_tramp");
  }

  // Must be initialized as early as possible. Newer gcc versions require
  // malloc() to be available during the initial frame_dummy() call which calls
  // _register_frame_info(). Our malloc() implementation needs cap_alloc().
  //
  // See also INIT_PRIO_L4RE_UTIL_CAP_ALLOC.
  L4_DECLARE_CONSTRUCTOR(init, INIT_PRIO_EARLY)
};
