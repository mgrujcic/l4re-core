/*
 * Copyright (C) 2026 Kernkonzept GmbH.
 *
 * License: see LICENSE.spdx (in this directory or the directories above)
 */
#pragma once

#include <l4/cxx/avl_map>
#include <l4/cxx/std_alloc>
#include <l4/re/error_helper>
#include <l4/re/util/region_mapping_rescue>
#include <l4/re/util/region_mapping_types>
#include <l4/sys/assert.h>
#include <l4/sys/consts.h>
#include <l4/sys/err.h>
#include <l4/sys/types.h>

#include "globals.h"
#include "lock.h"

/**
 * Region map backed by a skip-list region index.
 *
 * Regions are stored in a skip-list index. Areas use an independent index.
 *
 * The area index is protected by one reader-writer lock. Operations that use
 * both indices acquire the area lock before any region structural or content
 * lock.
 *
 * Structural locks are always acquired before a region's content lock. They
 * protect the links, range, and lifecycle state that define the index. A
 * reader acquires the content lock and copies the range before releasing its
 * structural locks. The content lock then keeps the handler stable while the
 * copied range remains paired with it. Changing an indexed range therefore
 * requires the relevant structural locks, but not content-write protection.
 *
 * A node's lifecycle state is protected by its structural lock. Adding and
 * deleting nodes remain structurally linked and reserve their ranges, but are
 * invisible to read operations. A replacing node also keeps its original
 * range linked and reserved while its handler and range are being updated.
 * Readers that encounter it retry until the retained mapping is published as
 * live again, rather than incorrectly treating that mapping as absent.
 *
 * TODO: If replacing-node retries become significant, consider a lightweight
 * or reusable transaction-owned node that reserves only the detached interval
 * while the retained node is republished before the slow unmap. Region-node
 * locks no longer allocate kernel objects, but any temporary node must still
 * be unlinked and drained before its storage can be reclaimed. Add retry
 * counters before revisiting this extra structural work.
 *
 * Structural locks retained for an update are acquired from the list head
 * towards increasing region addresses. Lock coupling never releases an
 * entry's structural lock before acquiring its successor's lock. Therefore,
 * an updater that holds every incoming predecessor lock and then the target
 * node's lock excludes structural users and waiters for that node. Reclaiming
 * a live node must additionally acquire its content lock for writing.
 */
template<typename Hdlr, template<typename T> class Alloc>
class Skip_list_region_map
{
  static constexpr unsigned Max_height = 20;

  class Area_info
  {
    L4Re::Rm::Region_flags _flags = L4Re::Rm::Region_flags(0);

  public:
    Area_info() noexcept = default;

    explicit Area_info(L4Re::Rm::Region_flags flags) noexcept
    : _flags(flags)
    {}

    L4Re::Rm::Region_flags flags() const noexcept
    { return _flags; }
  };

  enum class Region_state : unsigned char
  {
    Adding,
    Live,
    Replacing,
    Deleting,
  };

  struct Region_node;
  struct List_head;
  template<unsigned Capacity> struct Region_node_storage;

  /** Structural lock and access to an inline, capacity-sized link tower. */
  struct Forward_links
  {
    /// Protects links, and the containing node's range and lifecycle state.
    mutable Structural_lock lock;

  private:
    friend struct List_head;
    template<unsigned Capacity> friend struct Region_node_storage;

    Region_node **_tower;

    void initialize(Region_node **tower) noexcept
    {
      l4_assert(!_tower);
      _tower = tower;
    }

  public:
    Forward_links() noexcept : _tower(nullptr) {}

    Region_node *&at(unsigned level) noexcept
    { return _tower[level]; }

    Region_node *at(unsigned level) const noexcept
    { return _tower[level]; }
  };

  struct List_head
  {
    Region_node *next[Max_height] = {};
    Forward_links links;

    List_head() noexcept
    { links.initialize(next); }
  };

  struct Region_node
  {
    L4Re::Util::Region range;
    unsigned char height;
    Region_state state;
    Forward_links links;
    /**
     * Protects handler access independently of structural traversal.
     *
     * Readers acquire this lock while `links.lock` is held and copy the
     * structurally protected range before releasing that lock. A transaction
     * that has made a still-linked node transitional owns its lifecycle and
     * may acquire this lock afterward without structural protection. The
     * write acquisition then waits out every reader that completed a handoff
     * while the node was live, while the transitional state prevents new
     * handoffs.
     */
    mutable Region_content_lock content_lock;
    Hdlr handler;

    Region_node(L4Re::Util::Region const &range, unsigned char height,
                Hdlr const &handler) noexcept
    : range(range), height(height), state(Region_state::Adding),
      handler(handler)
    {}
  };

  /** One-allocation node storage with a compile-time tower capacity. */
  template<unsigned Capacity>
  struct Region_node_storage : Region_node
  {
    static_assert(Capacity > 0 && Capacity <= Max_height,
                  "Invalid skip-list node capacity");

    Region_node *next[Capacity] = {};

    Region_node_storage(L4Re::Util::Region const &range,
                        unsigned char height, Hdlr const &handler) noexcept
    : Region_node(range, height, handler)
    {
      l4_assert(height <= Capacity);
      this->links.initialize(next);
    }
  };

  /** Allocation and object-lifetime operations for one tower size class. */
  template<unsigned Capacity>
  struct Region_node_size_class
  {
    using Storage = Region_node_storage<Capacity>;

    Alloc<Storage> allocator;

    Region_node *allocate(L4Re::Util::Region const &range,
                          unsigned char height,
                          Hdlr const &handler) noexcept
    {
      Storage *storage = allocator.alloc();
      if (!storage)
        return nullptr;

      return new (storage, cxx::Nothrow()) Storage(range, height, handler);
    }

    void destroy(Region_node *node) noexcept
    {
      Storage *storage = static_cast<Storage *>(node);
      storage->~Storage();
      allocator.free(storage);
    }
  };

  using Area_tree = cxx::Avl_map<L4Re::Util::Region, Area_info,
                                 cxx::Lt_functor, Alloc>;

  class Area_index
  {
    mutable Rw_lock _lock;
    Area_tree _tree;

    static bool
    lookup_lower_bound(Area_tree const &tree, l4_addr_t addr,
                       L4Re::Rm::Area &area)
    {
      auto node = tree.lower_bound_node(L4Re::Util::Region(addr));
      if (!node)
        return false;

      area.start = node->first.start();
      area.end = node->first.end();
      area.flags = node->second.flags();
      return true;
    }

  public:
    class Read_access;
    class Write_access;

    /**
     * Value-based forward position in the area index.
     *
     * A read or write access object owns the cursor and therefore bounds its
     * lifetime by the corresponding area lock. The cursor caches only a copied
     * area, never an AVL node or iterator. Moving past the cached area performs
     * another lower-bound lookup. Its internals may retain an AVL iterator in
     * the future if repeated lookups become significant.
     *
     * Use seek() to establish or reset the position. Thereafter advance_to()
     * may only move monotonically forward. A successful mutation through the
     * owning write access marks an established position stale. Reusing it
     * performs a lower-bound lookup lazily at the requested position.
     */
    class Cursor
    {
      friend class Read_access;
      friend class Write_access;

      enum class State : unsigned char
      {
        Unpositioned,
        Positioned,
        Exhausted,
        Stale,
      };

      Area_tree const &_tree;
      mutable L4Re::Rm::Area _area = {};
      mutable State _state = State::Unpositioned;
      l4_addr_t _position = 0;

      bool has_next() const noexcept
      { return _state == State::Positioned; }

      void mark_stale() noexcept
      {
        if (_state != State::Unpositioned)
          _state = State::Stale;
      }

      bool refresh() const
      {
        l4_assert(_state == State::Stale);
        _state = lookup_lower_bound(_tree, _position, _area)
                 ? State::Positioned : State::Exhausted;
        return has_next();
      }

      explicit Cursor(Area_tree const &tree) noexcept
      : _tree(tree)
      {}

    public:
      Cursor(Cursor const &) = delete;
      Cursor(Cursor &&) = delete;
      Cursor &operator=(Cursor const &) = delete;
      Cursor &operator=(Cursor &&) = delete;

      bool seek(l4_addr_t addr)
      {
        _position = addr;
        _state = lookup_lower_bound(_tree, addr, _area)
                 ? State::Positioned : State::Exhausted;
        return has_next();
      }

      bool advance_to(l4_addr_t addr)
      {
        l4_assert(_state != State::Unpositioned);
        l4_assert(addr >= _position);
        _position = addr;

        if (_state == State::Stale
            || (_state == State::Positioned && addr > _area.end))
          return seek(addr);

        return has_next();
      }

      /** Copy the area at the current position without advancing the cursor. */
      bool next(L4Re::Rm::Area &area) const noexcept
      {
        if (_state == State::Stale)
          refresh();

        if (!has_next())
          return false;

        area = _area;
        return true;
      }
    };

    class Read_access
    {
      friend class Area_index;

      Rw_lock_read_scope _guard;
      Area_tree const &_tree;
      // Declared after the guard so it is destroyed before the lock is released.
      Cursor _cursor;

      Read_access(Rw_lock &lock, Area_tree const &tree)
      : _guard(lock), _tree(tree), _cursor(tree)
      {}

    public:
      Read_access(Read_access const &) = delete;
      Read_access(Read_access &&) = delete;
      Read_access &operator=(Read_access const &) = delete;
      Read_access &operator=(Read_access &&) = delete;

      Cursor &cursor() noexcept
      { return _cursor; }

      bool find(L4Re::Util::Region const &query,
                L4Re::Util::Region &range,
                L4Re::Rm::Region_flags &flags) const
      {
        auto node = _tree.find_node(query);
        if (!node)
          return false;

        range = node->first;
        flags = node->second.flags();
        return true;
      }

      bool lower_bound(l4_addr_t addr, L4Re::Rm::Area &area) const
      { return lookup_lower_bound(_tree, addr, area); }
    };

    class Write_access
    {
      friend class Area_index;

      Rw_lock_write_scope _guard;
      Area_tree &_tree;
      // Declared after the guard so it is destroyed before the lock is released.
      Cursor _cursor;

      Write_access(Rw_lock &lock, Area_tree &tree)
      : _guard(lock), _tree(tree), _cursor(tree)
      {}

    public:
      Write_access(Write_access const &) = delete;
      Write_access(Write_access &&) = delete;
      Write_access &operator=(Write_access const &) = delete;
      Write_access &operator=(Write_access &&) = delete;

      Cursor &cursor() noexcept
      { return _cursor; }

      int insert(L4Re::Util::Region const &range,
                 L4Re::Rm::Region_flags flags)
      {
        int result = _tree.insert(range, Area_info(flags)).second;
        if (result == 0)
          _cursor.mark_stale();
        return result;
      }

      int remove(l4_addr_t addr)
      {
        int result = _tree.remove(L4Re::Util::Region(addr));
        if (result == 0)
          _cursor.mark_stale();
        return result;
      }
    };

    Read_access read() const
    { return Read_access(_lock, _tree); }

    Write_access write()
    { return Write_access(_lock, _tree); }
  };

  Area_index _areas;
  // Rescue-jump access is externally serialized and independent of both
  // region-map indices.
  L4Re::Util::Rescue_map<Alloc> _rescue_map;
  List_head _region_head;

  // Ordered region-node tower size classes. The final class covers every
  // valid skip-list height.
#define L4RE_ITAS_REGION_NODE_SIZE_CLASSES(X) \
  X(1)                                        \
  X(2)                                        \
  X(4)                                        \
  X(6)                                        \
  X(10)                                       \
  X(Max_height)

#define L4RE_ITAS_DECLARE_REGION_NODE_SIZE_CLASS(Capacity) \
  Region_node_size_class<Capacity> _region_nodes_##Capacity;

  L4RE_ITAS_REGION_NODE_SIZE_CLASSES(
    L4RE_ITAS_DECLARE_REGION_NODE_SIZE_CLASS)

#undef L4RE_ITAS_DECLARE_REGION_NODE_SIZE_CLASS

  // Soft next-fit hint for ordinary searches that start at min_addr().
  // Explicit address hints and searches inside areas do not modify it.
  l4_addr_t _search_hint;
  l4_addr_t _start;
  l4_addr_t _end;

  l4_addr_t search_hint() const noexcept
  { return __atomic_load_n(&_search_hint, __ATOMIC_RELAXED); }

  bool
  try_claim_search_hint(l4_addr_t &expected,
                        l4_addr_t desired) noexcept
  {
    return __atomic_compare_exchange_n(&_search_hint, &expected, desired,
                                       false, __ATOMIC_RELAXED,
                                       __ATOMIC_RELAXED);
  }

  static bool range_fits(l4_addr_t addr, l4_addr_t end,
                         unsigned long size) noexcept
  {
    return size > 0 && addr <= end && size - 1 <= end - addr;
  }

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

  /**
   * Retarget a caller-owned, unlinked node for another insertion attempt.
   *
   * A failed search-hint claim or structural insertion leaves the node private
   * and its forward links empty, so the search path may retarget the same
   * allocation to another candidate. Its allocation-time height remains
   * unchanged because it determines the node's storage class. A node must never
   * be retargeted after it has been published.
   */
  static void
  retarget_region_node(Region_node *node,
                       L4Re::Util::Region const &range) noexcept
  {
    l4_assert(node && node->state == Region_state::Adding);
    for (unsigned level = 0; level < node->height; ++level)
      l4_assert(!node->links.at(level));

    node->range = range;
  }

  Region_node *
  make_region_node(L4Re::Util::Region const &range,
                   Hdlr const &handler) noexcept
  {
    unsigned char height = height_for(range.start());

#define L4RE_ITAS_TRY_ALLOCATE_REGION_NODE(Capacity)                    \
  if (height <= Capacity)                                              \
    return _region_nodes_##Capacity.allocate(range, height, handler);

    L4RE_ITAS_REGION_NODE_SIZE_CLASSES(
      L4RE_ITAS_TRY_ALLOCATE_REGION_NODE)

#undef L4RE_ITAS_TRY_ALLOCATE_REGION_NODE

    l4_assert(false);
    return nullptr;
  }

  void free_region_node(Region_node *node) noexcept
  {
    if (!node)
      return;

    // Height is immutable and therefore selects the allocation's size class.
#define L4RE_ITAS_TRY_DESTROY_REGION_NODE(Capacity) \
  if (node->height <= Capacity)                    \
    {                                              \
      _region_nodes_##Capacity.destroy(node);      \
      return;                                      \
    }

    L4RE_ITAS_REGION_NODE_SIZE_CLASSES(
      L4RE_ITAS_TRY_DESTROY_REGION_NODE)

#undef L4RE_ITAS_TRY_DESTROY_REGION_NODE

    l4_assert(false);
  }

#undef L4RE_ITAS_REGION_NODE_SIZE_CLASSES

  class Content_read_guard
  {
    Region_content_lock *_lock = nullptr;

  public:
    Content_read_guard() noexcept = default;

    ~Content_read_guard() noexcept
    {
      if (_lock)
        _lock->unlock_read();
    }

    Content_read_guard(Content_read_guard const &) = delete;
    Content_read_guard &operator=(Content_read_guard const &) = delete;

    bool lock(Region_content_lock &lock) noexcept
    {
      if (!lock.lock_read())
        return false;

      _lock = &lock;
      return true;
    }
  };

  /**
   * Private RAII handle for a content-read-locked region.
   */
  class Locked_region_read
  {
    friend class Skip_list_region_map;

    Content_read_guard _content_guard;
    L4Re::Util::Region _range;
    Region_node const *_node = nullptr;

    bool lock(Region_node const *node) noexcept
    {
      if (!_content_guard.lock(node->content_lock))
        return false;

      // The caller still holds the node's structural lock, so this snapshot
      // belongs to the handler protected by _content_guard.
      _range = node->range;
      _node = node;
      return true;
    }

  public:
    Locked_region_read() noexcept = default;

    L4Re::Util::Region const &range() const noexcept
    { return _range; }

    Hdlr const &handler() const noexcept
    { return _node->handler; }
  };

  /** Private RAII handle for a content-write-locked region. */
  class Locked_region_write
  {
    friend class Skip_list_region_map;

    Region_content_lock::Writer_waiter _waiter;
    Region_node *_node = nullptr;

    void lock(Region_node *node) noexcept
    {
      if (!node->content_lock.lock_write(_waiter))
        L4Re::chksys(-L4_EBUSY,
                     "Region content write-lock invariant violated");

      _node = node;
    }

  public:
    Locked_region_write() noexcept
    : _waiter(Global::current_thread_wait_semaphore())
    {}

    Hdlr &handler() noexcept
    { return _node->handler; }
  };

  /**
   * RAII owner for a bounded set of structural locks.
   *
   * Locks are recorded in acquisition order and released in reverse order.
   * The predecessor traversal is responsible for recording each held lock
   * only once.
   */
  class Structural_lock_set
  {
    Forward_links *_locked[Max_height] = {};
    unsigned char _num_locked = 0;

  public:
    Structural_lock_set() noexcept = default;

    ~Structural_lock_set() noexcept
    {
      while (_num_locked)
        _locked[--_num_locked]->lock.unlock();
    }

    Structural_lock_set(Structural_lock_set const &) = delete;
    Structural_lock_set &operator=(Structural_lock_set const &) = delete;

    /** Record ownership of a lock that the caller already holds. */
    void add_locked(Forward_links *links) noexcept
    {
      _locked[_num_locked++] = links;
    }

    /**
     * Release every retained lock except `keep`.
     *
     * `keep` may also be a separately owned traversal lock. The return value
     * tells the caller whether this set already owns it.
     */
    bool release_all_except(Forward_links *keep) noexcept
    {
      bool kept = false;

      while (_num_locked)
        {
          Forward_links *links = _locked[--_num_locked];
          if (links == keep)
            kept = true;
          else
            links->lock.unlock();
        }

      if (kept)
        _locked[_num_locked++] = keep;

      return kept;
    }
  };

  /**
   * Structurally locked predecessors of a region position.
   *
   * TODO: Exact-node users release and immediately reacquire the level-zero
   * successor's structural lock. Consider optionally retaining that lock in
   * this position to remove the uncontended atomic unlock/lock pair. Keep
   * long-running monotonic scans on Region_scan_cursor so they do not retain
   * the predecessor tower while advancing.
   */
  struct Locked_predecessors
  {
    Structural_lock_set locks;
    Forward_links *predecessors[Max_height] = {};
  };

  /**
   * Collect and lock the predecessors for `range` up to `height`.
   *
   * Levels above `height` use ordinary two-lock coupling. At every lower
   * level, the final predecessor remains locked. The same predecessor can
   * serve several levels and is retained only once. Every next node is locked
   * before its range is inspected, and retained predecessors are encountered
   * in increasing address order.
   */
  void
  lock_predecessors(L4Re::Util::Region const &range, unsigned char height,
                    Locked_predecessors &position) noexcept
  {
    l4_assert(height > 0 && height <= Max_height);

    Forward_links *current = &_region_head.links;
    current->lock.lock();
    bool current_retained = false;

    for (unsigned level = Max_height; level-- > 0;)
      {
        for (;;)
          {
            Region_node *next = current->at(level);
            if (!next)
              break;

            next->links.lock.lock();

            if (next->range < range)
              {
                if (!current_retained)
                  current->lock.unlock();

                current = &next->links;
                current_retained = false;
                continue;
              }

            next->links.lock.unlock();
            break;
          }

        if (level < height)
          {
            position.predecessors[level] = current;
            if (!current_retained)
              {
                position.locks.add_locked(current);
                current_retained = true;
              }
          }
      }
  }

  /**
   * Lock predecessor positions for the first region overlapping `query`.
   *
   * Upper levels may first reveal a later overlapping node because earlier
   * nodes have shorter towers. When a lower level reveals an earlier node,
   * single-node mode drops predecessor locks that belonged only to the later
   * candidate. The current traversal anchor is retained: it may also be a
   * predecessor at an upper level, and its lock is still needed to descend
   * safely on the same node.
   *
   * With `all_overlaps`, every level keeps the predecessor of its first
   * overlapping node. Those positions are needed to replace a complete range
   * containing nodes of different heights. Otherwise, every populated
   * predecessor position belongs to the returned node.
   *
   * The returned node is kept structurally reachable by the locked level-zero
   * predecessor. The caller must acquire the node's structural lock before
   * inspecting its state or other protected fields.
   */
  Region_node *
  lock_first_overlap(L4Re::Util::Region const &query, bool all_overlaps,
                     Locked_predecessors &position) noexcept
  {
    Forward_links *current = &_region_head.links;
    current->lock.lock();
    bool current_retained = false;

    Region_node *candidate = nullptr;
    unsigned char candidate_height = 0;

    for (unsigned level = Max_height; level-- > 0;)
      {
        for (;;)
          {
            Region_node *next = current->at(level);
            // There is no node to inspect at this level. Keep current locked
            // as the traversal anchor and continue from it one level lower.
            if (!next)
              break;

            next->links.lock.lock();

            // The successor lies completely before the query. Couple
            // forward, releasing current unless an upper level retained it
            // as a predecessor that the operation will modify.
            if (next->range < query)
              {
                if (!current_retained)
                  current->lock.unlock();

                current = &next->links;
                current_retained = false;
                continue;
              }

            // The successor starts beyond the query. It cannot overlap at
            // this level, but a lower node hidden by this link might do so
            // below. Release next while keeping current locked for descent.
            if (query < next->range)
              {
                next->links.lock.unlock();
                break;
              }

            // current -> next is the first link at this level overlapping with
            // the query.

            // The first overlapping node at a lower level can only be the
            // candidate found above it or precede it. Therefore, pointer
            // inequality is sufficient to identify a better candidate.
            if (next != candidate)
              {
                if (candidate && !all_overlaps)
                  {
                    // Keep current locked even when it also served as a
                    // predecessor for the superseded candidate.
                    current_retained
                      = position.locks.release_all_except(current);
                  }

                candidate = next;
                candidate_height = next->height;
              }

            // next is now the earliest candidate seen: at a lower level it
            // can only be the previous candidate or one that just replaced
            // it above. Retain the link entering it at this level.
            position.predecessors[level] = current;
            if (!current_retained)
              {
                position.locks.add_locked(current);
                current_retained = true;
              }

            next->links.lock.unlock();
            break;
          }
      }

    if (!current_retained)
      current->lock.unlock();

    if (!candidate)
      return nullptr;

    if (!all_overlaps)
      {
        // Since the final candidate first appeared at the top of its tower,
        // every lower predecessor was overwritten while descending. Clear
        // only the stale upper positions left by superseded candidates.
        for (unsigned level = candidate_height; level < Max_height; ++level)
          position.predecessors[level] = nullptr;
      }

    l4_assert(position.predecessors[0]);
    l4_assert(position.predecessors[0]->at(0) == candidate);
    return candidate;
  }

  /**
   * Test whether any structurally present region overlaps `range`.
   *
   * Unlike reader lookup, this check deliberately does not skip Adding or
   * Deleting nodes: every linked node still reserves its range. The level-zero
   * predecessor identifies the first node that is not strictly below `range`,
   * which is the only node that needs to be checked for the first overlap.
   */
  bool region_overlaps(L4Re::Util::Region const &range) noexcept
  {
    Locked_predecessors position;
    lock_predecessors(range, 1, position);

    Region_node *next = position.predecessors[0]->at(0);
    if (!next)
      return false;

    Structural_lock_guard next_guard(next->links.lock);
    return !(range < next->range);
  }

  /**
   * Lock-coupled position for a monotonic level-zero region scan.
   *
   * Construction uses the upper skip-list levels to approach the initial
   * candidate. At a stable position the cursor owns exactly one structural
   * lock: the first successor not below the candidate, or the final predecessor
   * if there is no successor. The successor lock stabilizes the gap before it
   * because region publication also locks its successor. At the tail, the
   * predecessor lock instead stabilizes the null forward link.
   *
   * advance_to() only moves forward and never repeats the upper-level seek.
   * Advancing briefly couples the old and new anchors, then releases the old
   * one. Region ranges are copied out so no node reference escapes the cursor.
   */
  class Region_scan_cursor
  {
    /// Locked node that stabilizes the current position.
    Forward_links const *_anchor;
    Region_node const *_next = nullptr;
    l4_addr_t _position;

    void position_at(L4Re::Util::Region const &candidate) noexcept
    {
      l4_assert(!_next);

      for (;;)
        {
          Region_node const *next = _anchor->at(0);
          if (!next)
            return;

          next->links.lock.lock();
          if (!(next->range < candidate))
            {
              // Publication before next requires this lock, so it alone
              // stabilizes both the node and the gap preceding it.
              _anchor->lock.unlock();
              _anchor = &next->links;
              _next = next;
              return;
            }

          // Keep the successor locked while making it the new anchor.
          _anchor->lock.unlock();
          _anchor = &next->links;
        }
    }

  public:
    Region_scan_cursor(Skip_list_region_map const &map,
                       L4Re::Util::Region const &candidate) noexcept
    : _anchor(&map._region_head.links), _position(candidate.start())
    {
      _anchor->lock.lock();

      // Leave level zero to position_at(), which replaces the upper-level
      // predecessor lock with the first suitable successor lock when present.
      for (unsigned level = Max_height - 1; level > 0; --level)
        for (;;)
          {
            Region_node const *next = _anchor->at(level);
            if (!next)
              break;

            next->links.lock.lock();
            if (next->range < candidate)
              {
                _anchor->lock.unlock();
                _anchor = &next->links;
                continue;
              }

            next->links.lock.unlock();
            break;
          }

      position_at(candidate);
    }

    ~Region_scan_cursor() noexcept
    { _anchor->lock.unlock(); }

    Region_scan_cursor(Region_scan_cursor const &) = delete;
    Region_scan_cursor(Region_scan_cursor &&) = delete;
    Region_scan_cursor &operator=(Region_scan_cursor const &) = delete;
    Region_scan_cursor &operator=(Region_scan_cursor &&) = delete;

    /** Copy the next region without advancing the cursor. */
    bool next(L4Re::Util::Region &range) const noexcept
    {
      if (!_next)
        return false;

      l4_assert(_anchor == &_next->links);
      range = _next->range;
      return true;
    }

    bool next_is_replacing() const noexcept
    { return _next && _next->state == Region_state::Replacing; }

    /** Copy the current live region and its handler flags without advancing. */
    bool copy_next_if_live(L4Re::Rm::Region &region) const noexcept
    {
      if (!_next || _next->state != Region_state::Live)
        return false;

      l4_assert(_anchor == &_next->links);

      // No content lock is needed here. The structural lock keeps the node
      // Live, and every handler replacement first makes the node transitional
      // under this lock. The handler therefore remains stable until the copy
      // finishes.
      region.start = _next->range.start();
      region.end = _next->range.end();
      region.flags = _next->handler.flags();
      return true;
    }

    void advance_to(L4Re::Util::Region const &candidate) noexcept
    {
      l4_assert(candidate.start() >= _position);
      _position = candidate.start();

      if (!_next || !(_next->range < candidate))
        return;

      // The successor is already the locked anchor. It becomes the predecessor
      // for the resumed level-zero traversal.
      l4_assert(_anchor == &_next->links);
      _next = nullptr;
      position_at(candidate);
    }
  };

  /**
   * Advance synchronized region and area cursors to a combined gap.
   *
   * `candidate` must be aligned, fit in the inclusive interval ending at
   * `end`, and match both input cursor positions. The operation only moves the
   * candidate and cursors forward. Every area and every structurally linked
   * region is treated as occupied. If both indices overlap the candidate, the
   * scan advances behind the farther obstacle end.
   *
   * On success, `candidate` is free in both indices while `regions` still owns
   * its structural position. The caller therefore controls when those locks
   * are released. On failure, the cursor objects remain valid and owned by the
   * caller, but no fitting candidate exists at or after the current position.
   */
  bool
  advance_to_combined_gap(Region_scan_cursor &regions,
                          typename Area_index::Cursor &areas,
                          L4Re::Util::Region &candidate,
                          l4_addr_t end, unsigned long size,
                          unsigned char align) const noexcept
  {
    l4_assert(align < sizeof(l4_addr_t) * 8);
    l4_assert(candidate.size() == size);
    l4_assert(range_fits(candidate.start(), end, size));

    for (;;)
      {
        bool blocked = false;
        l4_addr_t blocking_end = 0;

        L4Re::Util::Region region;
        if (regions.next(region))
          {
            // The cursor has already coupled past every earlier region.
            l4_assert(!(region < candidate));
            if (!(candidate < region))
              {
                blocked = true;
                blocking_end = region.end();
              }
          }

        L4Re::Rm::Area area;
        if (areas.next(area))
          {
            // The area cursor denotes the first area containing or following
            // the candidate start.
            l4_assert(area.end >= candidate.start());
            if (candidate.end() >= area.start)
              {
                if (!blocked || area.end > blocking_end)
                  blocking_end = area.end;
                blocked = true;
              }
          }

        if (!blocked)
          return true;

        // No address after this obstacle can begin inside the search interval.
        if (blocking_end >= end)
          return false;

        l4_addr_t unaligned = blocking_end + 1;
        l4_addr_t addr = l4_round_size(unaligned, align);
        if (addr < unaligned || !range_fits(addr, end, size))
          return false;

        candidate = L4Re::Util::Region(addr, addr + size - 1);
        regions.advance_to(candidate);
        areas.advance_to(candidate.start());
      }
  }

  /**
   * Find an aligned gap free of both regions and areas.
   *
   * The caller must retain the read or write access that owns `area_cursor` so
   * the area index remains stable for the operation. Each pass seeks once with
   * the skip-list upper levels and then advances the locked region cursor and
   * area cursor monotonically. A candidate is accepted only when the merged
   * traversal finds it free in both indices.
   *
   * Without hint claiming, this is a bounded first-fit search beginning at
   * `lower`. With hint claiming, it is a circular search beginning at the
   * shared search hint. A free candidate is claimed with a CAS while the
   * region cursor still holds its structural position. This is only a soft
   * placement claim; insertion remains the authoritative range reservation.
   *
   * A failed CAS replaces `expected` with the newly observed hint. Forward
   * movement realigns the candidate and advances both traversal positions in
   * place. The cursors cannot move backward, so backward movement, wraparound,
   * or an out-of-range hint releases the region cursor before the area cursor
   * is sought again and a new region cursor is constructed. An exhausted pass
   * that started above `lower`, or skipped candidates after a hint race, is
   * repeated from `lower` before the search reports that no gap exists.
   */
  l4_addr_t
  find_gap(typename Area_index::Cursor &area_cursor,
           l4_addr_t lower, l4_addr_t end, unsigned long size,
           unsigned char align, bool claim_hint) noexcept
  {
    if (align >= sizeof(l4_addr_t) * 8 || lower > end)
      return L4_INVALID_ADDR;

    // A wrapped or otherwise out-of-range shared hint starts at the
    // beginning of the managed interval. Keep expected as the CAS operand.
    l4_addr_t expected = claim_hint ? search_hint() : lower;
    l4_addr_t pass_start = expected >= lower && expected <= end
                           ? expected : lower;

    for (;;)
      {
        l4_addr_t addr = l4_round_size(pass_start, align);
        if (addr < pass_start || !range_fits(addr, end, size))
          {
            if (claim_hint && pass_start != lower)
              {
                pass_start = lower;
                continue;
              }

            return L4_INVALID_ADDR;
          }

        L4Re::Util::Region candidate(addr, addr + size - 1);

        // Each outer iteration starts another monotonic pass. Reposition the
        // stable area cursor before constructing its region counterpart.
        area_cursor.seek(candidate.start());

        bool hint_raced = false;
        bool traversal_reset = false;

        {
          // Keep the region cursor scoped so its structural lock is released
          // before either cursor is repositioned backward.
          Region_scan_cursor region_cursor(*this, candidate);

          for (;;)
            {
              // A successful merged scan leaves the current structural
              // position locked while the candidate is inspected and claimed.
              if (!advance_to_combined_gap(region_cursor, area_cursor,
                                           candidate, end, size, align))
                break;

              if (!claim_hint)
                return candidate.start();

              l4_addr_t claim_from = expected;
              if (try_claim_search_hint(expected, candidate.end() + 1))
                return candidate.start();

              // compare_exchange updated expected with the winning hint.
              hint_raced = true;

              if (expected > claim_from
                  && expected >= lower && expected <= end)
                {
                  // The winning hint moved forward within this interval.
                  // Preserve and advance both traversal positions rather than
                  // restarting their searches.
                  l4_addr_t fresh_start = expected > candidate.start()
                                          ? expected : candidate.start();
                  addr = l4_round_size(fresh_start, align);
                  if (addr < fresh_start || !range_fits(addr, end, size))
                    break;

                  candidate = L4Re::Util::Region(addr, addr + size - 1);
                  region_cursor.advance_to(candidate);
                  area_cursor.advance_to(candidate.start());
                }
              else
                {
                  // The winning hint moved backward, wrapped, or left this
                  // interval. The traversal cursors cannot follow it backward,
                  // so leave their lock scope before repositioning them.
                  pass_start = expected >= lower && expected <= end
                               ? expected : lower;
                  traversal_reset = true;
                  break;
                }
            }
        }

        if (traversal_reset)
          continue;

        // A hint-directed pass has not searched below its starting point. A
        // race can also skip candidates while following a winning hint.
        // Search from lower before treating either exhaustion as definitive.
        if (pass_start != lower || hint_raced)
          {
            pass_start = lower;
            continue;
          }

        return L4_INVALID_ADDR;
      }
  }

  /**
   * Find the first aligned region gap in the inclusive interval [start, end].
   *
   * An upper-level traversal approaches the initial candidate. The search
   * completes the initial seek and proceeds at level zero, coupling the current
   * entry's lock to its successor before inspecting either the successor's
   * range or link. At the point where a gap is accepted, its predecessor and
   * any successor are locked. This avoids restarting a top-down traversal for
   * every blocking region.
   *
   * Every structurally linked node occupies its range, irrespective of whether
   * it is Adding, Live, or Deleting. The returned address is only a snapshot:
   * the locks are released before returning, so a subsequent insertion must
   * validate the candidate again and may have to retry.
   */
  l4_addr_t
  find_region_gap(l4_addr_t start, l4_addr_t end, unsigned long size,
                  unsigned char align) const noexcept
  {
    if (align >= sizeof(l4_addr_t) * 8)
      return L4_INVALID_ADDR;

    l4_addr_t addr = l4_round_size(start, align);
    if (addr < start || !range_fits(addr, end, size))
      return L4_INVALID_ADDR;

    L4Re::Util::Region candidate(addr, addr + size - 1);
    Region_scan_cursor regions(*this, candidate);

    // Scan successors at level zero. Alignment may jump over complete nodes,
    // so advance_to() couples past them without repeating the upper-level
    // traversal.
    for (;;)
      {
        L4Re::Util::Region next;
        if (!regions.next(next) || candidate < next)
          return addr;

        l4_addr_t unaligned = next.end() + 1;
        addr = l4_round_size(unaligned, align);
        if (addr < unaligned || !range_fits(addr, end, size))
          return L4_INVALID_ADDR;

        candidate = L4Re::Util::Region(addr, addr + size - 1);
        regions.advance_to(candidate);
      }
  }

  /** Publish `node` at a validated, structurally locked position. */
  void
  publish_region(Region_node *node, Locked_predecessors const &position,
                 Locked_region_write &locked) noexcept
  {
    for (unsigned level = 0; level < node->height; ++level)
      node->links.at(level) = position.predecessors[level]->at(level);

    // Establish the content-lock handoff before making the node reachable.
    // The lock cannot contend while the new node is still private.
    locked.lock(node);

    for (unsigned level = 0; level < node->height; ++level)
      position.predecessors[level]->at(level) = node;
  }

  /**
   * Atomically publish the two retained parts of a split region.
   *
   * The caller holds `node`'s structural lock. The original replacing node
   * still covers the complete old mapping, while `suffix` is a fully
   * initialized private node. If the suffix is taller than the original node,
   * `position` additionally holds its predecessors at the higher levels.
   *
   * At levels shared by both towers, the original node becomes the suffix's
   * predecessor. Only the suffix's additional levels use `position`. Every
   * modified set of forward links is therefore locked throughout publication.
   */
  void
  publish_region_split(Region_node *node,
                       L4Re::Util::Region const &prefix,
                       Region_node *suffix,
                       Locked_predecessors const &position) noexcept
  {
    l4_assert(node && suffix);
    l4_assert(node->state == Region_state::Replacing);
    l4_assert(suffix->state == Region_state::Adding);
    l4_assert(prefix < suffix->range);

    Structural_lock_guard suffix_guard(suffix->links.lock);

    for (unsigned level = 0; level < suffix->height; ++level)
      {
        Forward_links *predecessor;
        if (level < node->height)
          predecessor = &node->links;
        else
          {
            predecessor = position.predecessors[level];
            l4_assert(predecessor);
          }

        suffix->links.at(level) = predecessor->at(level);
      }

    node->range = prefix;
    suffix->state = Region_state::Live;

    for (unsigned level = 0; level < suffix->height; ++level)
      {
        Forward_links *predecessor = level < node->height
                                     ? &node->links
                                     : position.predecessors[level];
        predecessor->at(level) = suffix;
      }

    node->state = Region_state::Live;
  }

  /**
   * Publish a fully constructed, unlinked node in the adding state.
   *
   * The caller allocates the node before this operation takes any list locks.
   * Forward links in the new node are initialized before any predecessor is
   * changed. Because every distinct predecessor remains locked, traversal
   * cannot observe a partially published tower.
   *
   * On success, the list owns `node`, which remains invisible to readers but
   * reserves its range. `locked` keeps its content write-locked after the
   * structural locks are released, allowing the caller to attach the handler.
   * The transition to the live state is deliberately left to a later
   * operation. On failure, `locked` remains unchanged and `node` remains
   * unlinked and owned by the caller.
   */
  l4_ret_t
  insert_region(Region_node *node, Locked_region_write &locked) noexcept
  {
    Locked_predecessors position;
    lock_predecessors(node->range, node->height, position);

    // The node is not reachable yet. Locking it after its predecessors places
    // it at its future position in the structural lock order.
    Structural_lock_guard node_guard(node->links.lock);

    Region_node *successor = position.predecessors[0]->at(0);
    if (!successor)
      {
        publish_region(node, position, locked);
        return L4_EOK;
      }

    Structural_lock_guard successor_guard(successor->links.lock);
    if (!(node->range < successor->range))
      return -L4_EEXIST;

    publish_region(node, position, locked);
    return L4_EOK;
  }

  /**
   * Unlink and reclaim an adding node after its attach transaction fails.
   *
   * Only the attach transaction that inserted `node` may roll it back. Handler
   * cleanup must be complete and the content-write handle returned by
   * `insert_region()` must have gone out of scope before this operation starts.
   * The node remains linked in the adding state, and therefore continues to
   * reserve its range, until all cleanup is finished.
   *
   * Holding every incoming predecessor lock followed by the node's lock rules
   * out structural users or waiters that could still retain its address. The
   * node is unlinked while those locks are held, but is not reclaimed until the
   * guards have released them.
   */
  void rollback_region(Region_node *node) noexcept
  {
    l4_assert(node);

    {
      Locked_predecessors position;
      lock_predecessors(node->range, node->height, position);

      Structural_lock_guard node_guard(node->links.lock);

      l4_assert(node->state == Region_state::Adding);
      for (unsigned level = 0; level < node->height; ++level)
        l4_assert(position.predecessors[level]->at(level) == node);

      for (unsigned level = 0; level < node->height; ++level)
        position.predecessors[level]->at(level)
          = node->links.at(level);
    }

    free_region_node(node);
  }

  /**
   * Make a successfully initialized adding region visible to readers.
   *
   * The write-locked handle returned by `insert_region()` must have gone out
   * of scope before this operation is called. The adding-region ownership rule
   * keeps `node` valid without either lock: only the creating attach
   * transaction may activate or remove it. Changing the state to live is the
   * attach transaction's linearization point.
   */
  void activate_region(Region_node *node) noexcept
  {
    l4_assert(node);

    Structural_lock_guard guard(node->links.lock);
    l4_assert(node->state == Region_state::Adding);
    node->state = Region_state::Live;
  }

  /** Complete an attach transaction after its content lock was released. */
  bool finish_region_attach(Region_node *node, bool attached) noexcept
  {
    if (attached)
      {
        activate_region(node);
        return true;
      }

    rollback_region(node);
    return false;
  }

public:
  /**
   * Add a region as one creator-owned attach transaction.
   *
   * Allocate before taking structural locks. After insertion, the adding node
   * reserves its range while its handler is attached under the content-write
   * lock. No structural lock is held during that potentially long-running
   * operation.
   *
   * The content-write handle leaves scope before either lifecycle transition.
   * A successfully attached node becomes live; a failed attachment is rolled
   * back while its range is still reserved.
   */
  bool add_region(L4Re::Util::Region const &range,
                  Hdlr const &handler) noexcept
  {
    Region_node *node = make_region_node(range, handler);
    if (!node)
      return false;

    bool attached;
    {
      Locked_region_write locked;
      if (insert_region(node, locked) < 0)
        {
          free_region_node(node);
          return false;
        }

      attached = locked.handler().attached(range.start(), range.end());
    }

    return finish_region_attach(node, attached);
  }

private:
  /**
   * Search for and add a region within the inclusive interval [lower, end].
   *
   * The caller owns the area read access across this complete operation.
   * Searches inside an area ignore the area index because the caller has
   * already selected a stable, non-reserved containing area. Ordinary searches
   * treat every area as occupied.
   *
   * A full-map ordinary search uses the shared search hint. Explicit higher
   * address hints and bounded area searches retain first-fit behavior without
   * modifying it.
   *
   * Construct the private node once and retarget it after every successful
   * search. The search-hint claim is only advisory: structural insertion
   * validates the candidate against fixed-address attachments and may restart
   * the loop. Once insertion publishes the node, the handler is attached
   * exactly once.
   */
  l4_addr_t
  search_and_add_region(typename Area_index::Read_access &areas,
                        l4_addr_t lower, l4_addr_t end, bool in_area,
                        unsigned long size,
                        unsigned char align, Hdlr const &handler,
                        char const *name, unsigned name_len,
                        L4Re::Rm::Offset backing_offset) noexcept
  {
    if (lower < min_addr() || end > max_addr()
        || align >= sizeof(l4_addr_t) * 8
        || !range_fits(lower, end, size))
      return L4_INVALID_ADDR;

    // Construct all node resources before observing the cursor or searching.
    // The provisional range reserves nothing while the node remains private;
    // every candidate retargets it before a hint claim or publication.
    L4Re::Util::Region provisional(lower, lower + size - 1,
                                   name, name_len, backing_offset);
    Region_node *node = make_region_node(provisional, handler);
    if (!node)
      return L4_INVALID_ADDR;

    bool claim_hint = !in_area
                      && lower == min_addr() && end == max_addr();

    for (;;)
      {
        l4_addr_t addr = in_area
                         ? find_region_gap(lower, end, size, align)
                         : find_gap(areas.cursor(), lower, end, size, align,
                                    claim_hint);

        if (addr == L4_INVALID_ADDR)
          {
            free_region_node(node);
            return L4_INVALID_ADDR;
          }

        L4Re::Util::Region candidate(addr, addr + size - 1,
                                     name, name_len, backing_offset);
        retarget_region_node(node, candidate);

        l4_ret_t insert_err;
        bool attached = false;
        {
          Locked_region_write locked;
          insert_err = insert_region(node, locked);
          if (insert_err >= 0)
            attached = locked.handler().attached(candidate.start(),
                                                  candidate.end());
        }

        if (insert_err == -L4_EEXIST)
          continue;

        if (insert_err < 0)
          {
            free_region_node(node);
            return L4_INVALID_ADDR;
          }

        if (!finish_region_attach(node, attached))
          return L4_INVALID_ADDR;

        return addr;
      }
  }

  /**
   * Lock the first mapped region overlapping `query`.
   *
   * Traversal holds the current entry's structural lock and acquires the next
   * entry's structural lock before inspecting it. If traversal advances, the
   * next entry remains locked while the previous entry is released.
   *
   * On a match, the content lock is acquired and the range is copied before
   * structural protection is released. `locked` then provides the stable
   * range snapshot together with access to the content-locked handler.
   * Adding and deleting nodes are invisible to readers. At level zero,
   * traversal couples past them to find a later live region that also
   * overlaps `query`. A replacing node may retain part of its original range,
   * so traversal instead drops its locks and retries after the replacement is
   * published.
   */
  l4_ret_t
  lock_region(L4Re::Util::Region const &query,
              Locked_region_read &locked) const noexcept
  {
    for (;;)
      {
        Forward_links const *current = &_region_head.links;
        current->lock.lock();
        bool retry = false;

        for (unsigned level = Max_height; !retry && level-- > 0;)
          for (;;)
            {
              Region_node const *next = current->at(level);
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
                      if (!locked.lock(next))
                        {
                          // Structural locking currently makes this
                          // impossible: a writer cannot make itself visible
                          // after Live was observed and before this handoff.
                          // Keep the retry path for a future optimistic
                          // traversal, where those events may legitimately
                          // race.
                          current->lock.unlock();
                          next->links.lock.unlock();
                          retry = true;
                          break;
                        }

                      current->lock.unlock();
                      next->links.lock.unlock();
                      return L4_EOK;
                    }

                  if (next->state == Region_state::Replacing)
                    {
                      // The final range is not known yet. Do not skip the node
                      // and risk missing the part that will remain mapped.
                      current->lock.unlock();
                      next->links.lock.unlock();
                      retry = true;
                      break;
                    }

                  current->lock.unlock();
                  current = &next->links;
                  continue;
                }

              next->links.lock.unlock();
              break;
            }

        if (retry)
          continue;

        current->lock.unlock();
        return -L4_ENOENT;
      }
  }

  /**
   * Perform the skip-list detach transaction.
   *
   * A region can be removed completely, shortened at either endpoint, or split
   * around a detached middle interval. A split allocates its suffix only after
   * making the original node transitional, but before any handler callback.
   * Allocation failure can therefore restore the unchanged node to Live;
   * after allocation succeeds, the original range reserves both retained
   * pieces until they are published together.
   *
   * The transition to Deleting is the logical removal point. It prevents new
   * content-lock handoffs while the still-linked node continues to reserve its
   * range. The content-write lock then drains readers and remains held through
   * the potentially long-running handler callbacks. It is released before
   * structural locks are reacquired to preserve the structural-before-content
   * lock order.
   *
   * An endpoint trim instead uses Replacing. The original range remains linked
   * and reserved while existing content users drain and the handler is
   * updated. Readers retry rather than skip this state. After callbacks finish,
   * the shortened range and its matching handler are published together by
   * returning the same node to Live.
   *
   * On success, return the detach result flags and copy the detached range and
   * handler. Outputs remain unchanged on failure.
   */
  int
  detach(void *addr, unsigned long size, unsigned flags,
         L4Re::Util::Region *reg, Hdlr *hdlr) noexcept
  {
    l4_addr_t start = reinterpret_cast<l4_addr_t>(addr);
    L4Re::Util::Region query(start, start + size - 1);
    L4Re::Util::Region mapped;
    L4Re::Util::Region detached;
    L4Re::Util::Region remaining;
    L4Re::Util::Region suffix;
    Hdlr handler;
    Region_node *node;
    Region_node *suffix_node = nullptr;
    unsigned char height;
    bool remove_node = false;
    bool split_node = false;
    bool advance_handler = false;

    for (;;)
      {
        Locked_predecessors position;
        node = lock_first_overlap(query, false, position);
        if (!node)
          return -L4_ENOENT;

        Structural_lock_guard node_guard(node->links.lock);

        if (node->state != Region_state::Live)
          {
            // Every transitional node still reserves its range. Drop the
            // traversal position and retry after its owner makes progress.
            continue;
          }

        mapped = node->range;
        if (flags & L4Re::Rm::Detach_overlap || query.contains(mapped))
          {
            detached = mapped;
            remove_node = true;
          }
        else if (query.start() <= mapped.start())
          {
            // Remove the beginning and retain a suffix of the same mapping.
            detached = L4Re::Util::Region(mapped.start(), query.end());
            remaining = L4Re::Util::Region(
              detached.end() + 1, mapped.end(), mapped.name(),
              mapped.name_len(), mapped.backing_offset() + detached.size());
            advance_handler = true;
          }
        else if (query.end() >= mapped.end())
          {
            // Remove the end and retain a prefix of the same mapping.
            detached = L4Re::Util::Region(query.start(), mapped.end());
            remaining = L4Re::Util::Region(
              mapped.start(), detached.start() - 1, mapped.name(),
              mapped.name_len(), mapped.backing_offset());
          }
        else
          {
            // Retain a prefix in the original node and prepare a new suffix.
            // The private suffix is allocated after structural locks have
            // been released, while the original range remains reserved.
            detached = query;
            remaining = L4Re::Util::Region(
              mapped.start(), detached.start() - 1, mapped.name(),
              mapped.name_len(), mapped.backing_offset());

            l4_addr_t suffix_offset = detached.end() + 1 - mapped.start();
            suffix = L4Re::Util::Region(
              detached.end() + 1, mapped.end(), mapped.name(),
              mapped.name_len(), mapped.backing_offset() + suffix_offset);
            split_node = true;
          }

        height = node->height;
        for (unsigned level = 0; level < height; ++level)
          l4_assert(position.predecessors[level]->at(level) == node);

        // Both states keep the original range linked and reserved. Deleting
        // is invisible to readers, whereas Replacing makes them retry until
        // the retained mapping has been published.
        node->state = remove_node ? Region_state::Deleting
                                  : Region_state::Replacing;
        break;
      }

    if (split_node)
      {
        // Allocate while previously admitted readers can still finish. The
        // private adding node receives its final handler after they drain.
        suffix_node = make_region_node(suffix, Hdlr());
        if (!suffix_node)
          {
            // No callback or content update has happened yet. The original
            // node can be made visible with its old contents intact.
            Structural_lock_guard node_guard(node->links.lock);
            l4_assert(node->state == Region_state::Replacing);
            node->state = Region_state::Live;
            return -L4_ENOMEM;
          }
      }

    // This transaction owns the still-linked transitional node, so it cannot
    // be reclaimed. Its state prevents new content readers; the content write
    // lock only waits for readers admitted while the node was live and remains
    // held through the handler callbacks.
    bool unmapped;
    {
      Locked_region_write locked;
      locked.lock(node);
      handler = locked.handler();

      if (split_node)
        {
          l4_addr_t suffix_offset = suffix.start() - mapped.start();
          suffix_node->handler = handler + suffix_offset;
        }

      if (handler.flags()
          & (L4Re::Rm::F::Anonymous | L4Re::Rm::F::Private))
        {
          // Handler storage is addressed relative to the original mapped
          // range, unlike the absolute virtual interval passed to detached().
          l4_addr_t free_offset = detached.start() - mapped.start();
          handler.free(free_offset, detached.size());
        }

      unmapped = handler.detached(detached.start(), detached.end());

      if (advance_handler)
        // The retained suffix begins later in both virtual and backing space.
        locked.handler() = handler + detached.size();
    }

    bool detach_again = false;

    // A later overlapping Replacing node requires a fresh lookup after the
    // structural locks are released. lock_region() itself retries Replacing
    // nodes, so the result reflects their final range. This is a safety path:
    // it requires concurrent detaches whose requests overlap or at least
    // affect the same mapped region, which is not expected in normal use.
    bool rescan_detach_again = false;

    // The transitional state excludes new content users and the write lock
    // above drained all previous users. Complete removal needs the incoming
    // predecessor locks to unlink the node. An endpoint replacement remains
    // linked and needs only its own lock. A split additionally locks
    // predecessors only when its suffix tower exceeds the original height.
    {
      Locked_predecessors position;
      if (remove_node)
        lock_predecessors(mapped, height, position);
      else if (split_node && suffix_node->height > height)
        // The original node protects the shared tower levels. Only a taller
        // suffix needs predecessor locks for its additional links.
        lock_predecessors(mapped, suffix_node->height, position);

      Structural_lock_guard node_guard(node->links.lock);

      if (split_node)
        {
          publish_region_split(node, remaining, suffix_node, position);

          // A split consumes a query strictly contained by the old node. The
          // new suffix begins after the query, so there can be no further
          // overlap to report.
          l4_assert(query < suffix_node->range);
        }
      else
        {
          Region_node *next;
          if (remove_node)
            {
              l4_assert(node->state == Region_state::Deleting);

              for (unsigned level = 0; level < height; ++level)
                l4_assert(position.predecessors[level]->at(level) == node);

              for (unsigned level = 0; level < height; ++level)
                position.predecessors[level]->at(level)
                  = node->links.at(level);

              next = position.predecessors[0]->at(0);
            }
          else
            {
              l4_assert(node->state == Region_state::Replacing);

              // Shortening either endpoint preserves the node's ordering
              // between the same neighbors. Its height remains valid and the
              // tower does not need to be rebuilt.
              node->range = remaining;
              node->state = Region_state::Live;
              next = node->links.at(0);
            }

          // The updated node was the first overlap and no longer intersects
          // the query. Any further live overlap must be at or after its
          // successor. Lock each successor before inspecting its protected
          // range and state.
          if (next)
            next->links.lock.lock();

          while (next)
            {
              if (query < next->range)
                {
                  next->links.lock.unlock();
                  break;
                }

              if (next->state == Region_state::Live)
                {
                  detach_again = true;
                  next->links.lock.unlock();
                  break;
                }

              if (next->state == Region_state::Replacing)
                {
                  // Waiting here would block this replacement's incoming
                  // predecessor and prevent it from publishing its final
                  // range. Release our position first and retry the lookup
                  // below.
                  rescan_detach_again = true;
                  next->links.lock.unlock();
                  break;
                }

              Region_node *successor = next->links.at(0);
              if (successor)
                successor->links.lock.lock();

              next->links.lock.unlock();
              next = successor;
            }
        }
    }

    if (remove_node)
      free_region_node(node);

    if (rescan_detach_again)
      {
        Locked_region_read next;
        detach_again = lock_region(query, next) >= 0;
      }

    int ret = remove_node ? L4Re::Rm::Detached_ds
              : split_node ? L4Re::Rm::Split_ds
                           : L4Re::Rm::Kept_ds;
    if (unmapped)
      ret |= L4Re::Rm::Unmapped_range;

    if (hdlr)
      {
        if (remove_node || split_node)
          *hdlr = handler;
        else
          *hdlr = Hdlr();
      }
    if (reg)
      *reg = detached;

    if (detach_again)
      ret |= L4Re::Rm::Detach_again;

    return ret;
  }

protected:
  void set_limits(l4_addr_t start, l4_addr_t end) noexcept
  {
    __atomic_store_n(&_search_hint, start, __ATOMIC_RELAXED);
    _start = start;
    _end = end;
  }

public:
  using Key_type = L4Re::Util::Region;
  using Region_handler = Hdlr;
  using Page_fault_failure = L4Re::Util::Page_fault_failure;

  Skip_list_region_map(l4_addr_t start, l4_addr_t end) noexcept
  : _search_hint(start), _start(start), _end(end)
  {}

  l4_addr_t min_addr() const noexcept { return _start; }
  l4_addr_t max_addr() const noexcept { return _end; }

  bool add_area(Key_type const &area,
                L4Re::Rm::Region_flags flags)
  {
    auto areas = _areas.write();
    return areas.insert(area, flags) == 0;
  }

  /**
   * Attach an area at an exact or automatically selected address.
   *
   * A searched attachment treats both regions and areas as occupied,
   * irrespective of whether the new area is reserved. A fixed non-reserved
   * area may still intentionally cover existing regions.
   *
   * The area write lock keeps both indices stable from search or validation
   * through authoritative AVL insertion. It also excludes every attachment
   * that could update the shared search hint.
   */
  l4_addr_t attach_area(l4_addr_t addr, unsigned long size,
                        L4Re::Rm::Flags flags = L4Re::Rm::Flags(0),
                        unsigned char align = L4_PAGESHIFT) noexcept
  {
    bool const search = static_cast<bool>(flags & L4Re::Rm::F::Search_addr);
    bool const use_hint = search && addr <= min_addr();

    if (!search
        && (addr < min_addr() || !range_fits(addr, max_addr(), size)))
      return L4_INVALID_ADDR;

    auto area_access = _areas.write();

    if (search)
      {
        l4_addr_t pass_start = addr;

        if (use_hint)
          {
            // Region searches hold area read access while claiming the hint,
            // and other area searches require write access. This write access
            // therefore excludes every competing hint update. We can use the
            // hint without a CAS and defer updating it until insertion has
            // made the chosen area authoritative.
            pass_start = search_hint();
            if (pass_start < min_addr() || pass_start > max_addr())
              pass_start = min_addr();
          }

        auto &area_cursor = area_access.cursor();
        addr = find_gap(area_cursor, pass_start, max_addr(), size, align,
                        false);

        // The wraparound pass deliberately searches the complete managed
        // interval: a valid gap may start below the hint and extend beyond it.
        if (addr == L4_INVALID_ADDR && use_hint && pass_start != min_addr())
          addr = find_gap(area_cursor, min_addr(), max_addr(), size, align,
                          false);

        if (addr == L4_INVALID_ADDR)
          return L4_INVALID_ADDR;
      }

    Key_type range(addr, addr + size - 1);

    // Reserved areas must not cover existing regions. Non-reserved areas may
    // be placed over existing regions. Searched areas were already checked
    // against both indices by the combined traversal.
    if (!search && (flags & L4Re::Rm::F::Reserved)
        && region_overlaps(range))
      return L4_INVALID_ADDR;

    if (area_access.insert(range, flags.region_flags()) != 0)
      return L4_INVALID_ADDR;

    if (use_hint)
      __atomic_store_n(&_search_hint, range.end() + 1, __ATOMIC_RELAXED);

    return addr;
  }

  bool detach_area(l4_addr_t addr) noexcept
  {
    auto areas = _areas.write();
    return areas.remove(addr) == 0;
  }

  /** Return the debug information stored for the region containing `addr`. */
  l4_ret_t get_info(l4_addr_t addr, char *name, unsigned name_capacity,
                    unsigned &name_len,
                    L4Re::Rm::Offset &backing_offset) const noexcept
  {
#ifdef CONFIG_L4RE_REGION_INFO
    if (!name || name_capacity == 0)
      return -L4_EINVAL;

    Locked_region_read locked;
    l4_ret_t err = lock_region(Key_type(addr), locked);
    if (err < 0)
      return err;

    Key_type const &region = locked.range();
    backing_offset = region.backing_offset();

    char const *src = region.name();
    unsigned src_len = region.name_len();
    unsigned i;
    for (i = 0; i < src_len && i < name_capacity - 1; ++i)
      name[i] = src[i];

    name_len = i + 1;
    name[i] = '\0';
    return L4_EOK;
#else
    (void)addr;
    (void)name;
    (void)name_capacity;
    (void)name_len;
    (void)backing_offset;
    return -L4_ENOSYS;
#endif
  }

  /**
   * Enumerate live regions using a lock-coupled forward scan.
   *
   * Each returned entry is stable while it is copied, but the complete batch
   * is not a linearizable snapshot: concurrent changes behind the cursor are
   * not revisited. A replacing node resets the cursor at the current address
   * so its final retained range is not skipped. A stronger snapshot could
   * retain all relevant structural locks until the batch has been copied, at
   * the cost of blocking concurrent updates; existing consumers do not require
   * those stronger semantics.
   */
  l4_ret_t get_regions(l4_addr_t addr, L4Re::Rm::Region *regions,
                       unsigned max) const noexcept
  {
    if (!regions && max)
      return -L4_EINVAL;

    unsigned num = 0;
    for (;;)
      {
        bool retry = false;
        {
          Region_scan_cursor cursor(*this, Key_type(addr));
          while (num < max)
            {
              Key_type range;
              if (!cursor.next(range))
                return num;

              if (cursor.next_is_replacing())
                {
                  // Replacing does not reveal the final retained range. Drop
                  // its structural lock before retrying so the updater can
                  // publish that range.
                  retry = true;
                  break;
                }

              if (cursor.copy_next_if_live(regions[num]))
                ++num;

              // Adding and deleting nodes are not returned, but advancing
              // past their reserved ranges keeps this scan monotonic.
              if (range.end() >= max_addr())
                return num;

              addr = range.end() + 1;
              cursor.advance_to(Key_type(addr));
            }
        }

        if (!retry)
          return num;
      }
  }

  l4_ret_t get_areas(l4_addr_t addr, L4Re::Rm::Area *areas,
                     unsigned max) const noexcept
  {
    if (!areas && max)
      return -L4_EINVAL;

    auto area_index = _areas.read();
    unsigned num = 0;
    // Consider using the AVL iterators if repeated lower-bound lookups become
    // significant for larger result sets.
    while (num < max)
      {
        L4Re::Rm::Area &area = areas[num];
        if (!area_index.lower_bound(addr, area))
          break;

        ++num;
        if (area.end >= max_addr())
          break;

        addr = area.end + 1;
      }

    return num;
  }

  /** Register a rescue jump for the half-open range [pc_begin, pc_end). */
  l4_ret_t add_rescue_jump(l4_addr_t pc_begin, l4_addr_t pc_end,
                           l4_addr_t rescue_pc) noexcept
  { return _rescue_map.add(pc_begin, pc_end, rescue_pc); }

  /** Return the registered rescue PC for `pc`, or zero if none exists. */
  l4_addr_t find_rescue_jump(l4_addr_t pc) const noexcept
  { return _rescue_map.find(pc); }

  /** Remove the rescue jump whose range contains `pc`. */
  l4_ret_t remove_rescue_jump(l4_addr_t pc) noexcept
  { return _rescue_map.remove(pc); }

  /**
   * Attach a region at an exact or automatically selected address.
   *
   * An ordinary attachment must not overlap an area. An F::In_area attachment
   * must be fully contained in a non-reserved area. The area index remains
   * read-locked from validation or search through the complete region
   * insertion transaction. Insertion performs the authoritative
   * region-overlap check while holding the structural locks for the candidate
   * position. Default full-map searches use the circular shared search hint;
   * explicit higher hints and searches inside areas use bounded first-fit.
   */
  void *attach(void *addr, unsigned long size, Hdlr const &handler,
               L4Re::Rm::Flags attach_flags = L4Re::Rm::Flags(0),
               unsigned char align = L4_PAGESHIFT,
               char const *name = nullptr, unsigned name_len = 0,
               L4Re::Rm::Offset backing_offset = 0) noexcept
  {
    bool search
      = static_cast<bool>(attach_flags & L4Re::Rm::F::Search_addr);
    bool const in_area
      = static_cast<bool>(attach_flags & L4Re::Rm::F::In_area);
    l4_addr_t const requested = reinterpret_cast<l4_addr_t>(addr);

    l4_addr_t beg;
    l4_addr_t map_end;
    l4_ret_t err = handler.map_info(&beg, &map_end);
    if (err > 0)
      {
        if ((!search && requested != beg) || (search && requested > beg))
          return L4_INVALID_PTR;

        // The handler has selected the only possible address. Search_addr
        // makes the supplied address a lower bound, but cannot relocate this
        // mapping away from beg.
        search = false;
      }
    else if (err == 0)
      beg = requested;
    else
      return L4_INVALID_PTR;

    auto areas = _areas.read();
    l4_addr_t end = max_addr();

    if (in_area)
      {
        Key_type area;
        L4Re::Rm::Region_flags area_flags;

        // Select the area with a point lookup. An overlap lookup using the
        // requested range could accept a hint below the area and allow the
        // searched region to begin outside it.
        if (!areas.find(Key_type(requested), area, area_flags)
            || (area_flags & L4Re::Rm::F::Reserved)
            || beg < area.start())
          return L4_INVALID_PTR;

        // The supplied address is also the lower search bound. Restricting
        // end to the selected area's end prevents either a searched or exact
        // attachment from extending beyond it.
        end = area.end();
      }
    else if (search && beg <= min_addr())
      beg = min_addr();

    if (search)
      {
        beg = search_and_add_region(areas, beg, end, in_area, size, align,
                                    handler, name, name_len, backing_offset);
        return beg == L4_INVALID_ADDR
               ? L4_INVALID_PTR : reinterpret_cast<void *>(beg);
      }

    if (beg < min_addr() || !range_fits(beg, end, size))
      return L4_INVALID_PTR;

    L4Re::Util::Region range(beg, beg + size - 1, name, name_len,
                             backing_offset);

    if (!in_area)
      {
        Key_type area;
        L4Re::Rm::Region_flags area_flags;
        if (areas.find(range, area, area_flags))
          return L4_INVALID_PTR;
      }

    if (!add_region(range, handler))
      return L4_INVALID_PTR;

    return reinterpret_cast<void *>(beg);
  }

  /**
   * Detach a region without exposing the stored region handler.
   *
   * The output arguments describe the detached range and its original client
   * capability index. They are cleared if the operation fails.
   */
  int detach(l4_addr_t addr, unsigned long size, unsigned flags,
             l4_addr_t &start, l4_addr_t &rsize,
             l4_cap_idx_t &client_cap_idx) noexcept
  {
    Key_type region;
    Hdlr handler;
    int err = detach(reinterpret_cast<void *>(addr), size, flags, &region,
                     &handler);
    if (err < 0 || region.invalid())
      {
        start = rsize = 0;
        client_cap_idx = L4_INVALID_CAP;
        return err < 0 ? err : -L4_ENOENT;
      }

    start = region.start();
    rsize = region.size();
    client_cap_idx = handler.client_cap_idx();
    return err;
  }

  /**
   * Resolve a page fault using a range snapshot and content-locked handler.
   *
   * The range was copied while its structural lock was held. The content lock
   * keeps the corresponding handler stable through the mapping operation.
   */
  l4_ret_t
  page_fault(l4_umword_t addr, typename Hdlr::Map_result &map_result,
             Page_fault_failure &failure) const noexcept
  {
    bool need_w = addr & 2;
    bool need_x = addr & 4;

    Locked_region_read locked;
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

  /**
   * Page in a range using a content-locked region snapshot.
   *
   * On success, `region_end` receives the copied end of the containing region.
   * This gives a caller a stable traversal bound without exposing the node or
   * overloading the handler-specific mapping result. The output remains
   * unchanged if lookup or paging fails.
   */
  l4_ret_t page_in(l4_addr_t min_addr, l4_addr_t max_addr,
                   L4Re::Rm::Region_flags rights,
                   typename Hdlr::Map_result *map_res,
                   l4_addr_t &region_end)
  {
    Locked_region_read locked;
    l4_ret_t err = lock_region(Key_type(min_addr), locked);
    if (err < 0)
      return err;

    Hdlr const &handler = locked.handler();
    L4Re::Rm::Region_flags region_flags = handler.flags();
    if (region_flags & (L4Re::Rm::F::Kernel | L4Re::Rm::F::Reserved))
      return -L4_ENODEV;

    // Cannot request more rights than the region was attached with.
    if ((region_flags & rights) != rights)
      return -L4_EACCESS;

    l4_addr_t end = cxx::min(max_addr, locked.range().end());
    err = handler.page_in(locked.range(), min_addr, end, rights, map_res);
    if (err >= 0)
      region_end = locked.range().end();

    return err;
  }

  l4_ret_t page_in(l4_addr_t min_addr, l4_addr_t max_addr,
                   L4Re::Rm::Region_flags rights,
                   typename Hdlr::Map_result *map_res)
  {
    l4_addr_t region_end;
    return page_in(min_addr, max_addr, rights, map_res, region_end);
  }

  /**
   * Find a mapped region or area without exposing index nodes or handlers.
   *
   * Mapped regions take precedence over areas. The area read lock remains
   * held while checking the region index so that area membership stays stable
   * across that choice. Output arguments remain unchanged if neither index
   * contains a match.
   */
  l4_ret_t
  find_info(Key_type const &query, Key_type &region,
            L4Re::Rm::Flags &flags, L4Re::Rm::Offset &offset,
            l4_cap_idx_t &client_cap_idx) const noexcept
  {
    auto area_access = _areas.read();

    Locked_region_read locked;
    l4_ret_t err = lock_region(query, locked);
    if (err >= 0)
      {
        Hdlr const &handler = locked.handler();
        region = locked.range();
        flags = handler.flags();
        offset = handler.offset();
        client_cap_idx = handler.client_cap_idx();
        return L4_EOK;
      }

    if (err != -L4_ENOENT)
      return err;

    Key_type area;
    L4Re::Rm::Region_flags area_flags;
    if (!area_access.find(query, area, area_flags))
      return -L4_ENOENT;

    region = area;
    flags = area_flags | L4Re::Rm::F::In_area;
    offset = 0;
    client_cap_idx = L4_INVALID_CAP;
    return L4_EOK;
  }
};
