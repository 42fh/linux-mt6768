/* SPDX-License-Identifier: GPL-2.0-only */
/* Private diagnostic: validate WC allocation backing before engine exposure. */
#ifndef __REPHONE_TRANSLATED_DMA_H
#define __REPHONE_TRANSLATED_DMA_H

#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/ioport.h>
#include <linux/mm.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>

static inline int rephone_scanout_dma_mapping(struct device *dev, void *cpu,
		dma_addr_t address, size_t size, const struct resource *firmware,
		phys_addr_t *first_physical, size_t *granules_checked)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct sg_table table = {};
	struct scatterlist *sg;
	unsigned long granule;
	size_t done = 0, off, checked = 0;
	phys_addr_t first = 0;
	unsigned int i;
	int ret;

	if (!first_physical || !granules_checked || !cpu || !size || !IS_ALIGNED(size, PAGE_SIZE) || !address ||
	    !IS_ALIGNED(address, PAGE_SIZE) ||
	    address > DMA_BIT_MASK(32) || size - 1 > DMA_BIT_MASK(32) - address ||
	    !firmware || firmware->end < firmware->start ||
	    (address <= firmware->end && address + size - 1 >= firmware->start))
		return -EINVAL;
	if (!device_iommu_mapped(dev) || !domain ||
	    (domain->type != IOMMU_DOMAIN_DMA && domain->type != IOMMU_DOMAIN_DMA_FQ) ||
	    !domain->pgsize_bitmap)
		return -EPERM;
	granule = 1UL << __ffs(domain->pgsize_bitmap);
	if (granule < SZ_4K || granule > PAGE_SIZE ||
	    address < domain->geometry.aperture_start ||
	    address + size - 1 > domain->geometry.aperture_end)
		return -ERANGE;
	/* WC allocations can be vmapped/noncontiguous: never virt_to_phys(cpu). */
	ret = dma_get_sgtable_attrs(dev, &table, cpu, address, size, DMA_ATTR_WRITE_COMBINE);
	if (ret)
		return ret;
	ret = -EINVAL;
	for_each_sgtable_sg(&table, sg, i) {
		phys_addr_t physical = sg_phys(sg);

		if (!sg->length || !IS_ALIGNED(physical, PAGE_SIZE) ||
		    !IS_ALIGNED(sg->length, PAGE_SIZE) || sg->length > size - done ||
		    sg->length - 1 > (phys_addr_t)~0 - physical ||
		    (physical <= firmware->end && physical + sg->length - 1 >= firmware->start))
			goto out;
		if (!done)
			first = physical;
		for (off = 0; off < sg->length; off += granule) {
			dma_addr_t iova = address + done + off;

			/* Offset one distinguishes a valid physical page zero from a gap. */
			if (iommu_iova_to_phys(domain, iova + 1) != physical + off + 1) {
				ret = -EFAULT;
				goto out;
			}
			/* Every backing page must distinguish this test from bypass DMA. */
			if (iova == physical + off) {
				ret = -EXDEV;
				goto out;
			}
			checked++;
		}
		done += sg->length;
	}
	ret = done == size ? 0 : -EINVAL;
	if (!ret) {
		*first_physical = first;
		*granules_checked = checked;
	}
out:
	sg_free_table(&table);
	return ret;
}

#endif
