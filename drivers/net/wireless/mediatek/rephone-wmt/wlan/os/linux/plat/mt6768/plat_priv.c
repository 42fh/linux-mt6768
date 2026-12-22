/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <uapi/linux/sched/types.h>
#include <linux/sched/task.h>
#include <linux/cpufreq.h>
#include "precomp.h"

#ifdef CONFIG_WLAN_MTK_EMI
#include <soc/mediatek/emi.h>
#define DOMAIN_AP	0
#define DOMAIN_CONN	2
#endif

struct wlan_cpu_request {
	struct list_head node;
	struct cpufreq_policy *policy;
	struct freq_qos_request qos;
};

uint32_t kalGetCpuBoostThreshold(void)
{
	DBGLOG(SW4, TRACE, "enter kalGetCpuBoostThreshold\n");
	/*  3, stands for 100Mbps */
	return 3;
}

static void mt6768_boost_release(struct wlan_cpu_boost *boost, struct cpufreq_policy *policy)
{
	struct wlan_cpu_request *req, *tmp;

	list_for_each_entry_safe(req, tmp, &boost->requests, node) {
		if (policy && req->policy != policy)
			continue;
		list_del(&req->node);
		freq_qos_remove_request(&req->qos);
		cpufreq_cpu_put(req->policy);
		kfree(req);
	}
}

static int mt6768_boost_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct wlan_cpu_boost *boost = container_of(nb, struct wlan_cpu_boost, notifier);

	if (event != CPUFREQ_REMOVE_POLICY)
		return NOTIFY_DONE;

	guard(mutex)(&boost->lock);
	mt6768_boost_release(boost, data);
	return NOTIFY_OK;
}

static int mt6768_boost_add(struct wlan_cpu_boost *boost, struct cpufreq_policy *policy)
{
	struct wlan_cpu_request *req;
	int ret;

	/* All CPUs sharing a policy need only one minimum frequency vote. */
	list_for_each_entry(req, &boost->requests, node) {
		if (req->policy == policy) {
			cpufreq_cpu_put(policy);
			return 0;
		}
	}

	req = kzalloc_obj(*req);
	if (!req) {
		ret = -ENOMEM;
		goto put_policy;
	}

	ret = freq_qos_add_request(&policy->constraints, &req->qos, FREQ_QOS_MIN,
				   policy->cpuinfo.max_freq);
	if (ret < 0) {
		kfree(req);
		goto put_policy;
	}

	req->policy = policy;
	list_add_tail(&req->node, &boost->requests);
	return 0;

put_policy:
	cpufreq_cpu_put(policy);
	return ret;
}

static void mt6768_boost_work(struct work_struct *work)
{
	struct wlan_cpu_boost *boost = container_of(work, struct wlan_cpu_boost, work);
	struct cpufreq_policy *policy;
	int cpu, ret;

	guard(mutex)(&boost->lock);
	if (!READ_ONCE(boost->requested)) {
		mt6768_boost_release(boost, NULL);
		return;
	}

	for_each_possible_cpu(cpu) {
		policy = cpufreq_cpu_get(cpu);
		if (!policy)
			continue;

		ret = mt6768_boost_add(boost, policy);
		if (ret) {
			mt6768_boost_release(boost, NULL);
			pr_warn_ratelimited("WLAN CPU frequency request failed: %d\n", ret);
			return;
		}
	}
}

void mt6768_boost_init(struct wlan_cpu_boost *boost)
{
	mutex_init(&boost->lock);
	INIT_LIST_HEAD(&boost->requests);
	INIT_WORK(&boost->work, mt6768_boost_work);
	boost->notifier.notifier_call = mt6768_boost_notify;
	if (cpufreq_register_notifier(&boost->notifier, CPUFREQ_POLICY_NOTIFIER))
		boost->notifier.notifier_call = NULL;
}

void mt6768_boost_destroy(struct wlan_cpu_boost *boost)
{
	disable_work_sync(&boost->work);
	if (boost->notifier.notifier_call)
		cpufreq_unregister_notifier(&boost->notifier, CPUFREQ_POLICY_NOTIFIER);
	mt6768_boost_release(boost, NULL);
	mutex_destroy(&boost->lock);
}

int kalBoostCpu(struct ADAPTER *adapter, u32 level, u32 threshold)
{
	struct wlan_cpu_boost *boost = &adapter->cpu_boost;

	if (!boost->notifier.notifier_call)
		return -EOPNOTSUPP;

	/* Stopping the traffic monitor always releases the request. */
	WRITE_ONCE(boost->requested, level && level >= threshold);
	schedule_work(&boost->work);
	return 0;
}

#ifdef CONFIG_WLAN_MTK_EMI
void kalSetEmiMpuProtection(phys_addr_t emiPhyBase, bool enable)
{
}

void kalSetDrvEmiMpuProtection(phys_addr_t emiPhyBase, uint32_t offset,
			       uint32_t size)
{
#if IS_ENABLED(CONFIG_MTK_EMI_LEGACY)
	struct emimpu_region_t region;
	unsigned long long start = emiPhyBase + offset;
	unsigned long long end = emiPhyBase + offset + size - 1;
	int ret;

	DBGLOG(INIT, INFO, "emiPhyBase: 0x%p, offset: %d, size: %d\n",
				emiPhyBase, offset, size);

	ret = mtk_emimpu_init_region(&region, 29);
	if (ret) {
		DBGLOG(INIT, ERROR, "mtk_emimpu_init_region failed, ret: %d\n",
				ret);
		return;
	}
	mtk_emimpu_set_addr(&region, start, end);
	mtk_emimpu_set_apc(&region, DOMAIN_AP, MTK_EMIMPU_NO_PROTECTION);
	mtk_emimpu_set_apc(&region, DOMAIN_CONN, MTK_EMIMPU_NO_PROTECTION);
	mtk_emimpu_lock_region(&region, MTK_EMIMPU_LOCK);
	ret = mtk_emimpu_set_protection(&region);
	if (ret)
		DBGLOG(INIT, ERROR,
			"mtk_emimpu_set_protection failed, ret: %d\n",
			ret);
	mtk_emimpu_free_region(&region);
#endif
}
#endif

int32_t kalGetFwFlavorByPlat(uint8_t *flavor)
{
	*flavor = 'a';
	return 1;
}
