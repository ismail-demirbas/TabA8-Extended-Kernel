/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LINUX_MM_INLINE_H
#define LINUX_MM_INLINE_H

#include <linux/huge_mm.h>
#include <linux/swap.h>

#ifndef try_cmpxchg
#define try_cmpxchg(_ptr, _oldp, _new) \
({ \
	typeof(*(_ptr)) *___op = (_oldp), ___o = *___op, ___r; \
	___r = cmpxchg((_ptr), ___o, (_new)); \
	if (unlikely(___r != ___o)) \
		*___op = ___r; \
	likely(___r == ___o); \
})
#endif /* try_cmpxchg */

/**
 * page_is_file_cache - should the page be on a file LRU or anon LRU?
 * @page: the page to test
 *
 * Returns 1 if @page is page cache page backed by a regular filesystem,
 * or 0 if @page is anonymous, tmpfs or otherwise ram or swap backed.
 * Used by functions that manipulate the LRU lists, to sort a page
 * onto the right LRU list.
 *
 * We would like to get this info without a page flag, but the state
 * needs to survive until the page is last deleted from the LRU, which
 * could be as far down as __page_cache_release.
 */
static inline int page_is_file_cache(struct page *page)
{
	return !PageSwapBacked(page);
}

static __always_inline void __update_lru_size(struct lruvec *lruvec,
				enum lru_list lru, enum zone_type zid,
				int nr_pages)
{
	struct pglist_data *pgdat = lruvec_pgdat(lruvec);

	mod_node_page_state(pgdat, NR_LRU_BASE + lru, nr_pages);
	mod_zone_page_state(&pgdat->node_zones[zid],
				NR_ZONE_LRU_BASE + lru, nr_pages);
}

static __always_inline void update_lru_size(struct lruvec *lruvec,
				enum lru_list lru, enum zone_type zid,
				int nr_pages)
{
	__update_lru_size(lruvec, lru, zid, nr_pages);
#ifdef CONFIG_MEMCG
	mem_cgroup_update_lru_size(lruvec, lru, zid, nr_pages);
#endif
}

/**
 * __clear_page_lru_flags - clear page lru flags before releasing a page
 * @page: the page that was on lru and now has a zero reference
 */
static __always_inline void __clear_page_lru_flags(struct page *page)
{
	VM_BUG_ON_PAGE(!PageLRU(page), page);

	__ClearPageLRU(page);

	/* this shouldn't happen, so leave the flags to bad_page() */
	if (PageActive(page) && PageUnevictable(page))
		return;

	__ClearPageActive(page);
	__ClearPageUnevictable(page);
}

/**
 * page_lru - which LRU list should a page be on?
 * @page: the page to test
 *
 * Returns the LRU list a page should be on, as an index
 * into the array of LRU lists.
 */
static __always_inline enum lru_list page_lru(struct page *page)
{
	enum lru_list lru;

	VM_BUG_ON_PAGE(PageActive(page) && PageUnevictable(page), page);

	if (PageUnevictable(page))
		return LRU_UNEVICTABLE;

	lru = page_is_file_cache(page) ? LRU_INACTIVE_FILE : LRU_INACTIVE_ANON;
	if (PageActive(page))
		lru += LRU_ACTIVE;

	return lru;
}

#define lru_to_page(head) (list_entry((head)->prev, struct page, lru))

#define folio page
#define folio_zonenum page_zonenum
#define folio_nr_pages hpage_nr_pages
#define folio_flags(folio, n) (&(folio)->flags)
#define const_folio_flags(folio, n) (&(folio)->flags)
#define VM_WARN_ON_ONCE_FOLIO(cond, folio) VM_WARN_ON_ONCE(cond)

static inline bool folio_test_lru(struct folio *folio)
{
	return PageLRU((struct page *)folio);
}

static inline int folio_is_file_lru(struct folio *folio)
{
	return page_is_file_cache((struct page *)folio);
}

static inline int lru_get_refs_flags(unsigned long flags)
{
	int refs;

	refs = (flags & BIT(PG_referenced)) ? BIT(0) : 0;
	refs += (flags & BIT(PG_workingset)) ? BIT(1) : 0;
	refs += ((flags & LRU_REFS_MASK) >> LRU_REFS_PGOFF) << 2;
	return refs;
}

static inline void lru_set_refs_flags(unsigned long *flags, unsigned int refs)
{
	VM_WARN_ON_ONCE(refs > LRU_REFS_MAX);
	BUILD_BUG_ON((LRU_REFS_MAX >> 2) > (BIT(LRU_REFS_WIDTH) - 1));

	*flags &= ~LRU_REFS_FLAGS;
	if (refs & BIT(0))
		*flags |= BIT(PG_referenced);
	if (refs & BIT(1))
		*flags |= BIT(PG_workingset);
	if (LRU_REFS_WIDTH)
		*flags |= (((unsigned long)refs) >> 2) << LRU_REFS_PGOFF;
}

static inline int folio_lru_refs(const struct folio *folio)
{
	return lru_get_refs_flags(READ_ONCE(*const_folio_flags(folio, 0)));
}

static inline void __folio_set_lru_refs(struct folio *folio, unsigned int refs)
{
	unsigned long new_flags, old_flags = READ_ONCE(*folio_flags(folio, 0));

	do {
		new_flags = old_flags;
		lru_set_refs_flags(&new_flags, refs);
	} while (!try_cmpxchg(folio_flags(folio, 0), &old_flags, new_flags));
}

static inline bool folio_is_referenced(const struct folio *folio)
{
	return folio_lru_refs(folio) >= LRU_REFS_REFERENCED;
}

static inline void folio_mark_referenced(struct folio *folio)
{
	unsigned long new_flags, old_flags = READ_ONCE(*folio_flags(folio, 0));

	do {
		new_flags = old_flags;
		if (lru_get_refs_flags(new_flags) >= LRU_REFS_REFERENCED)
			return;
		lru_set_refs_flags(&new_flags, LRU_REFS_REFERENCED);
	} while (!try_cmpxchg(folio_flags(folio, 0), &old_flags, new_flags));
}

static inline void __folio_init_referenced(struct folio *folio)
{
	lru_set_refs_flags(folio_flags(folio, 0), LRU_REFS_REFERENCED);
}

static inline void folio_mark_referenced_by_bit(struct folio *folio)
{
	set_bit(PG_referenced, folio_flags(folio, 0));
}

static inline void folio_clear_referenced_by_bit(struct folio *folio)
{
	clear_bit(PG_referenced, folio_flags(folio, 0));
}

static inline bool folio_test_clear_referenced_by_bit(struct folio *folio)
{
	return test_and_clear_bit(PG_referenced, folio_flags(folio, 0));
}

static inline bool folio_is_referenced_by_bit(const struct folio *folio)
{
	return test_bit(PG_referenced, const_folio_flags(folio, 0));
}

static inline bool folio_is_workingset(const struct folio *folio)
{
	return folio_lru_refs(folio) >= LRU_REFS_WORKINGSET;
}

static inline void folio_mark_workingset_by_bit(struct folio *folio)
{
	set_bit(PG_workingset, folio_flags(folio, 0));
}

static inline void folio_migrate_refs(struct folio *new, struct folio *old)
{
	VM_WARN_ON_ONCE_FOLIO(folio_test_lru(old), old);
	VM_WARN_ON_ONCE_FOLIO(folio_test_lru(new), new);
	__folio_set_lru_refs(new, folio_lru_refs(old));
}

#ifdef CONFIG_LRU_GEN
void folio_inc_lru_refs(struct folio *folio, bool is_fault, bool is_exec);
#else
static inline void folio_inc_lru_refs(struct folio *folio, bool is_fault, bool is_exec)
{
}
#endif

#ifdef CONFIG_LRU_GEN

static inline bool lru_gen_enabled(void)
{
#ifdef CONFIG_LRU_GEN_ENABLED
	DECLARE_STATIC_KEY_TRUE(lru_gen_caps[NR_LRU_GEN_CAPS]);

	return static_branch_likely(&lru_gen_caps[LRU_GEN_CORE]);
#else
	DECLARE_STATIC_KEY_FALSE(lru_gen_caps[NR_LRU_GEN_CAPS]);

	return static_branch_unlikely(&lru_gen_caps[LRU_GEN_CORE]);
#endif
}

static inline bool lru_gen_in_fault(void)
{
	return current->in_lru_fault;
}

static inline int lru_gen_from_seq(unsigned long seq)
{
	return seq % MAX_NR_GENS;
}

static inline int lru_hist_from_seq(unsigned long seq)
{
	return seq % NR_HIST_GENS;
}

static inline int lru_tier_from_refs(unsigned int refs)
{
	VM_WARN_ON_ONCE(refs > LRU_REFS_MAX);
	if (refs < LRU_REFS_WORKINGSET)
		return 0;
	return fls(refs - 1);
}

static inline int lru_get_gen_flags(unsigned long flags)
{
	return (int)((flags & LRU_GEN_MASK) >> LRU_GEN_PGOFF) - 1;
}

static inline void lru_set_gen_flags(unsigned long *flags, int gen)
{
	VM_WARN_ON_ONCE(gen > LRU_GEN_MAX || gen < 0);
	*flags &= ~LRU_GEN_MASK;
	*flags |= (gen + 1UL) << LRU_GEN_PGOFF;
}

static inline int page_lru_gen(struct page *page)
{
	return lru_get_gen_flags(READ_ONCE(page->flags));
}

static inline bool lru_gen_is_active(struct lruvec *lruvec, int gen)
{
	unsigned long max_seq = lruvec->lrugen.max_seq;

	VM_BUG_ON(gen >= MAX_NR_GENS);

	return gen == lru_gen_from_seq(max_seq) || gen == lru_gen_from_seq(max_seq - 1);
}

static inline bool lru_gen_at_tail(struct lruvec *lruvec, int type, int gen)
{
	unsigned long min_seq = READ_ONCE(lruvec->lrugen.min_seq[type]);

	return gen == lru_gen_from_seq(min_seq) ||
		   gen == lru_gen_from_seq(min_seq + 1);
}

static inline bool lru_refs_is_active(unsigned int refs)
{
	return refs >= LRU_REFS_ACTIVATED;
}

static inline void lru_gen_update_size(struct lruvec *lruvec, int type,
					   struct page *page, int old_gen, int new_gen)
{
	int zone = page_zonenum(page);
	int delta = hpage_nr_pages(page);
	struct lru_gen_struct *lrugen = &lruvec->lrugen;

	VM_WARN_ON_ONCE(old_gen != -1 && old_gen >= MAX_NR_GENS);
	VM_WARN_ON_ONCE(new_gen != -1 && new_gen >= MAX_NR_GENS);
	VM_WARN_ON_ONCE(old_gen == -1 && new_gen == -1);

	if (old_gen >= 0)
		atomic_long_sub(delta, (atomic_long_t *)&lrugen->nr_pages[old_gen][type][zone]);
	if (new_gen >= 0)
		atomic_long_add(delta, (atomic_long_t *)&lrugen->nr_pages[new_gen][type][zone]);
}

static inline unsigned long lru_gen_page_seq(struct lruvec *lruvec, struct page *page,
						 bool reclaiming)
{
	int gen;
	int refs = folio_lru_refs(page);
	int type = page_is_file_cache(page);
	struct lru_gen_struct *lrugen = &lruvec->lrugen;

	if (PageActive(page))
		gen = MIN_NR_GENS - (refs >= LRU_REFS_WORKINGSET);
	else if (reclaiming)
		gen = MAX_NR_GENS;
	else if ((!page_is_file_cache(page) && !PageSwapCache(page)) ||
		 (PageReclaim(page) && (PageDirty(page) || PageWriteback(page))))
		gen = MIN_NR_GENS;
	else
		gen = MAX_NR_GENS - (refs >= LRU_REFS_WORKINGSET);

	return max(READ_ONCE(lrugen->max_seq) - gen + 1, READ_ONCE(lrugen->min_seq[type]));
}

static inline bool lru_gen_add_page(struct lruvec *lruvec, struct page *page, bool reclaiming)
{
	unsigned long seq;
	unsigned long old_flags, new_flags;
	int gen, refs;
	int type = page_is_file_cache(page);
	int zone = page_zonenum(page);
	int delta = hpage_nr_pages(page);
	enum lru_list lru = type * LRU_INACTIVE_FILE;
	struct lru_gen_struct *lrugen = &lruvec->lrugen;

	if (PageUnevictable(page) || !lrugen->enabled)
		return false;

	seq = lru_gen_page_seq(lruvec, page, reclaiming);
	gen = lru_gen_from_seq(seq);

	do {
		new_flags = old_flags = READ_ONCE(page->flags);
		VM_WARN_ON_ONCE_PAGE(new_flags & LRU_GEN_MASK, page);

		new_flags &= ~(LRU_GEN_MASK | BIT(PG_active));
		new_flags |= (gen + 1UL) << LRU_GEN_PGOFF;
	} while (cmpxchg(&page->flags, old_flags, new_flags) != old_flags);

	refs = lru_get_refs_flags(old_flags);

	lru_gen_update_size(lruvec, type, page, -1, gen);
	if (lru_refs_is_active(refs))
		lru += LRU_ACTIVE;
	update_lru_size(lruvec, lru, zone, delta);

	if (reclaiming)
		list_add_tail(&page->lru, &lrugen->lists[gen][type][zone]);
	else
		list_add(&page->lru, &lrugen->lists[gen][type][zone]);

	return true;
}

static inline bool lru_gen_del_page(struct lruvec *lruvec, struct page *page, bool reclaiming)
{
	unsigned long old_flags, new_flags;
	int gen, refs;
	int type = page_is_file_cache(page);
	int zone = page_zonenum(page);
	int delta = hpage_nr_pages(page);
	enum lru_list lru = type * LRU_INACTIVE_FILE;
	unsigned long max_seq = READ_ONCE(lruvec->lrugen.max_seq);

	do {
		new_flags = old_flags = READ_ONCE(page->flags);
		gen = lru_get_gen_flags(old_flags);
		if (gen < 0)
			return false;

		VM_WARN_ON_ONCE_PAGE(PageActive(page), page);
		VM_WARN_ON_ONCE_PAGE(PageUnevictable(page), page);

		new_flags &= ~LRU_GEN_MASK;
		if (!reclaiming && ((max_seq - gen) % MAX_NR_GENS) < MIN_NR_GENS)
			new_flags |= BIT(PG_active);
	} while (cmpxchg(&page->flags, old_flags, new_flags) != old_flags);

	refs = lru_get_refs_flags(old_flags);

	lru_gen_update_size(lruvec, type, page, gen, -1);
	if (lru_refs_is_active(refs))
		lru += LRU_ACTIVE;
	update_lru_size(lruvec, lru, zone, -delta);
	list_del(&page->lru);

	return true;
}

#else

static inline bool lru_gen_enabled(void)
{
	return false;
}

static inline bool lru_gen_in_fault(void)
{
	return false;
}

static inline bool lru_gen_add_page(struct lruvec *lruvec, struct page *page, bool reclaiming)
{
	return false;
}

static inline bool lru_gen_del_page(struct lruvec *lruvec, struct page *page, bool reclaiming)
{
	return false;
}

#endif /* CONFIG_LRU_GEN */

static __always_inline void add_page_to_lru_list(struct page *page,
				struct lruvec *lruvec)
{
	enum lru_list lru = page_lru(page);

	if (lru_gen_add_page(lruvec, page, false))
		return;

	update_lru_size(lruvec, lru, page_zonenum(page), hpage_nr_pages(page));
	list_add(&page->lru, &lruvec->lists[lru]);
}

static __always_inline void add_page_to_lru_list_tail(struct page *page,
				struct lruvec *lruvec)
{
	enum lru_list lru = page_lru(page);

	if (lru_gen_add_page(lruvec, page, true))
		return;

	update_lru_size(lruvec, lru, page_zonenum(page), hpage_nr_pages(page));
	list_add_tail(&page->lru, &lruvec->lists[lru]);
}

static __always_inline void del_page_from_lru_list(struct page *page,
				struct lruvec *lruvec)
{
	if (lru_gen_del_page(lruvec, page, false))
		return;

	list_del(&page->lru);
	update_lru_size(lruvec, page_lru(page), page_zonenum(page),
			-hpage_nr_pages(page));
}
#endif
