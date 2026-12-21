// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for the Interconnect framework.
 *
 * Copyright (c) 2025 Kuan-Wei Chiu <visitorckw@gmail.com>
 *
 * This suite verifies the behavior of the interconnect core, including
 * topology construction, bandwidth aggregation, and path lifecycle.
 */

#include <kunit/device.h>
#include <kunit/platform_device.h>
#include <kunit/test.h>
#include <linux/interconnect-provider.h>
#include <linux/interconnect.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "internal.h"

enum {
	NODE_CPU,
	NODE_GPU,
	NODE_BUS,
	NODE_DDR,
	NODE_MAX
};

struct test_node_data {
	int id;
	const char *name;
	int num_links;
	int links[2];
};

/*
 * Static Topology:
 * CPU -\
 * -> BUS -> DDR
 * GPU -/
 */
static const struct test_node_data test_topology[] = {
	{ NODE_CPU, "cpu", 1, { NODE_BUS } },
	{ NODE_GPU, "gpu", 1, { NODE_BUS } },
	{ NODE_BUS, "bus", 1, { NODE_DDR } },
	{ NODE_DDR, "ddr", 0, { } },
};

struct icc_test_priv {
	struct icc_provider provider;
	struct platform_device *pdev;
	struct icc_node *nodes[NODE_MAX];
};

static struct icc_node *get_node(struct icc_test_priv *priv, int id)
{
	int idx = id - NODE_CPU;

	if (idx < 0 || idx >= ARRAY_SIZE(test_topology))
		return NULL;
	return priv->nodes[idx];
}

static int icc_test_set(struct icc_node *src, struct icc_node *dst)
{
	return 0;
}

static int icc_test_aggregate(struct icc_node *node, u32 tag, u32 avg_bw,
			      u32 peak_bw, u32 *agg_avg, u32 *agg_peak)
{
	return icc_std_aggregate(node, tag, avg_bw, peak_bw, agg_avg, agg_peak);
}

static struct icc_node *icc_test_xlate(const struct of_phandle_args *spec, void *data)
{
	return NULL;
}

static int icc_test_get_bw(struct icc_node *node, u32 *avg, u32 *peak)
{
	*avg = 0;
	*peak = 0;

	return 0;
}

static int icc_test_init(struct kunit *test)
{
	struct icc_test_priv *priv;
	struct icc_node *node;
	int i, j, ret;

	priv = kunit_kzalloc(test, sizeof(*priv), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv);
	test->priv = priv;

	priv->pdev = kunit_platform_device_alloc(test, "icc-test-dev", -1);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv->pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, priv->pdev), 0);

	priv->provider.set = icc_test_set;
	priv->provider.aggregate = icc_test_aggregate;
	priv->provider.xlate = icc_test_xlate;
	priv->provider.get_bw = icc_test_get_bw;
	priv->provider.dev = &priv->pdev->dev;
	priv->provider.data = priv;
	INIT_LIST_HEAD(&priv->provider.nodes);

	ret = icc_provider_register(&priv->provider);
	KUNIT_ASSERT_EQ(test, ret, 0);

	for (i = 0; i < ARRAY_SIZE(test_topology); i++) {
		const struct test_node_data *data = &test_topology[i];

		node = icc_node_create(data->id);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, node);

		node->name = data->name;
		icc_node_add(node, &priv->provider);
		priv->nodes[i] = node;
	}

	for (i = 0; i < ARRAY_SIZE(test_topology); i++) {
		const struct test_node_data *data = &test_topology[i];
		struct icc_node *src = get_node(priv, data->id);

		for (j = 0; j < data->num_links; j++) {
			ret = icc_link_create(src, data->links[j]);
			KUNIT_ASSERT_EQ_MSG(test, ret, 0, "Failed to link %s->%d",
					    src->name, data->links[j]);
		}
	}

	icc_sync_state(&priv->pdev->dev);

	return 0;
}

static void icc_test_exit(struct kunit *test)
{
	struct icc_test_priv *priv = test->priv;

	icc_nodes_remove(&priv->provider);
	icc_provider_deregister(&priv->provider);
}

/*
 * Helper to construct a mock path.
 *
 * Because we are bypassing icc_get(), we must manually link the requests
 * to the nodes' req_list so that icc_std_aggregate() can discover them.
 */
static struct icc_path *icc_test_create_path(struct kunit *test,
					     struct icc_node **nodes, int num)
{
	struct icc_path *path;
	int i;

	path = kunit_kzalloc(test, struct_size(path, reqs, num), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, path);

	path->num_nodes = num;
	for (i = 0; i < num; i++) {
		path->reqs[i].node = nodes[i];
		path->reqs[i].dev = nodes[i]->provider->dev;
		hlist_add_head(&path->reqs[i].req_node, &nodes[i]->req_list);
	}
	path->name = "mock-path";

	return path;
}

static void icc_test_destroy_path(struct kunit *test, struct icc_path *path)
{
	int i;

	for (i = 0; i < path->num_nodes; i++)
		hlist_del(&path->reqs[i].req_node);

	kunit_kfree(test, path);
}

static void icc_test_topology_integrity(struct kunit *test)
{
	struct icc_test_priv *priv = test->priv;
	struct icc_node *cpu = get_node(priv, NODE_CPU);
	struct icc_node *bus = get_node(priv, NODE_BUS);

	KUNIT_EXPECT_EQ(test, cpu->num_links, 1);
	KUNIT_EXPECT_PTR_EQ(test, cpu->links[0], bus);
	KUNIT_EXPECT_PTR_EQ(test, cpu->provider, &priv->provider);
}

static void icc_test_set_bw(struct kunit *test)
{
	struct icc_test_priv *priv = test->priv;
	struct icc_path *path;
	struct icc_node *path_nodes[3];
	int ret;

	/* Path: CPU -> BUS -> DDR */
	path_nodes[0] = get_node(priv, NODE_CPU);
	path_nodes[1] = get_node(priv, NODE_BUS);
	path_nodes[2] = get_node(priv, NODE_DDR);

	path = icc_test_create_path(test, path_nodes, 3);

	ret = icc_enable(path);
	KUNIT_ASSERT_EQ(test, ret, 0);

	ret = icc_set_bw(path, 1000, 2000);
	KUNIT_EXPECT_EQ(test, ret, 0);

	KUNIT_EXPECT_EQ(test, path_nodes[0]->avg_bw, 1000);
	KUNIT_EXPECT_EQ(test, path_nodes[0]->peak_bw, 2000);
	KUNIT_EXPECT_EQ(test, path_nodes[1]->avg_bw, 1000);
	KUNIT_EXPECT_EQ(test, path_nodes[1]->peak_bw, 2000);

	icc_set_tag(path, 0xABC);
	KUNIT_EXPECT_EQ(test, path->reqs[0].tag, 0xABC);

	icc_disable(path);
	KUNIT_EXPECT_EQ(test, path_nodes[0]->avg_bw, 0);

	icc_test_destroy_path(test, path);
}

static void icc_test_aggregation(struct kunit *test)
{
	struct icc_test_priv *priv = test->priv;
	struct icc_path *path_cpu, *path_gpu;
	struct icc_node *nodes_cpu[3], *nodes_gpu[2];
	struct icc_node *bus = get_node(priv, NODE_BUS);
	int ret;

	nodes_cpu[0] = get_node(priv, NODE_CPU);
	nodes_cpu[1] = bus;
	nodes_cpu[2] = get_node(priv, NODE_DDR);
	path_cpu = icc_test_create_path(test, nodes_cpu, 3);

	nodes_gpu[0] = get_node(priv, NODE_GPU);
	nodes_gpu[1] = bus;
	path_gpu = icc_test_create_path(test, nodes_gpu, 2);

	icc_enable(path_cpu);
	icc_enable(path_gpu);

	ret = icc_set_bw(path_cpu, 1000, 1000);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, bus->avg_bw, 1000);

	ret = icc_set_bw(path_gpu, 2000, 2000);
	KUNIT_EXPECT_EQ(test, ret, 0);

	/* Bus aggregates: CPU(1000) + GPU(2000) */
	KUNIT_EXPECT_EQ(test, bus->avg_bw, 3000);
	/* Peak aggregates: max(CPU, GPU) */
	KUNIT_EXPECT_EQ(test, bus->peak_bw, 2000);

	icc_test_destroy_path(test, path_cpu);
	icc_test_destroy_path(test, path_gpu);
}

static void icc_test_bulk_ops(struct kunit *test)
{
	struct icc_test_priv *priv = test->priv;
	struct icc_node *nodes_cpu[3], *nodes_gpu[2];
	struct icc_bulk_data bulk[2];
	int ret;

	nodes_cpu[0] = get_node(priv, NODE_CPU);
	nodes_cpu[1] = get_node(priv, NODE_BUS);
	nodes_cpu[2] = get_node(priv, NODE_DDR);

	nodes_gpu[0] = get_node(priv, NODE_GPU);
	nodes_gpu[1] = get_node(priv, NODE_BUS);

	bulk[0].path = icc_test_create_path(test, nodes_cpu, 3);
	bulk[0].avg_bw = 500;
	bulk[0].peak_bw = 500;

	bulk[1].path = icc_test_create_path(test, nodes_gpu, 2);
	bulk[1].avg_bw = 600;
	bulk[1].peak_bw = 600;

	ret = icc_bulk_set_bw(2, bulk);
	KUNIT_EXPECT_EQ(test, ret, 0);
	/* Paths disabled, bandwidth should be 0 */
	KUNIT_EXPECT_EQ(test, get_node(priv, NODE_BUS)->avg_bw, 0);

	ret = icc_bulk_enable(2, bulk);
	KUNIT_EXPECT_EQ(test, ret, 0);
	/* Paths enabled, aggregation applies */
	KUNIT_EXPECT_EQ(test, get_node(priv, NODE_BUS)->avg_bw, 1100);

	icc_bulk_disable(2, bulk);
	KUNIT_EXPECT_EQ(test, get_node(priv, NODE_BUS)->avg_bw, 0);

	icc_test_destroy_path(test, bulk[0].path);
	icc_test_destroy_path(test, bulk[1].path);
}

static struct kunit_case icc_test_cases[] = {
	KUNIT_CASE(icc_test_topology_integrity),
	KUNIT_CASE(icc_test_set_bw),
	KUNIT_CASE(icc_test_aggregation),
	KUNIT_CASE(icc_test_bulk_ops),
	{}
};

static struct kunit_suite icc_test_suite = {
	.name = "interconnect",
	.init = icc_test_init,
	.exit = icc_test_exit,
	.test_cases = icc_test_cases,
};

/*
 * Keep the test off the global topology. No other provider should see
 * a constraint change or a sync state transition from this fixture.
 */
struct icc_test_bus {
	struct icc_provider provider;
	struct icc_node nodes[NODE_MAX];
	struct icc_path *path;
	struct icc_path *peer;
	u32 applied_avg;
	u32 applied_peak;
	bool reject;
};

static int icc_test_apply(struct icc_node *src, struct icc_node *dst)
{
	struct icc_test_bus *bus = dst->provider->data;

	if (dst == &bus->nodes[NODE_BUS]) {
		bus->applied_avg = dst->avg_bw;
		bus->applied_peak = dst->peak_bw;
	}
	if (dst == &bus->nodes[NODE_DDR] && bus->reject) {
		bus->reject = false;
		return -ERANGE;
	}

	return 0;
}

static int icc_test_bus_init(struct kunit *test)
{
	struct icc_node *nodes[3];
	struct icc_test_bus *bus;
	int i;

	bus = kunit_kzalloc(test, sizeof(*bus), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bus);
	test->priv = bus;
	bus->provider.dev = kunit_device_register(test, "icc-test-bus");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, bus->provider.dev);
	bus->provider.data = bus;
	bus->provider.aggregate = icc_std_aggregate;
	bus->provider.set = icc_test_apply;
	for (i = 0; i < NODE_MAX; i++) {
		bus->nodes[i].provider = &bus->provider;
		bus->nodes[i].name = test_topology[i].name;
	}

	nodes[0] = &bus->nodes[NODE_CPU];
	nodes[1] = &bus->nodes[NODE_BUS];
	nodes[2] = &bus->nodes[NODE_DDR];
	bus->path = icc_test_create_path(test, nodes, ARRAY_SIZE(nodes));
	nodes[0] = &bus->nodes[NODE_GPU];
	bus->peer = icc_test_create_path(test, nodes, ARRAY_SIZE(nodes));

	KUNIT_ASSERT_EQ(test, icc_enable(bus->peer), 0);
	KUNIT_ASSERT_EQ(test, icc_set_bw(bus->peer, 10, 20), 0);
	KUNIT_ASSERT_EQ(test, icc_disable(bus->path), 0);
	KUNIT_ASSERT_EQ(test, icc_set_bw(bus->path, 40, 90), 0);

	return 0;
}

static void icc_test_bus_check(struct kunit *test, u32 avg, u32 peak)
{
	struct icc_test_bus *bus = test->priv;

	KUNIT_EXPECT_FALSE(test, bus->reject);
	KUNIT_EXPECT_EQ(test, bus->applied_avg, avg);
	KUNIT_EXPECT_EQ(test, bus->applied_peak, peak);
	KUNIT_EXPECT_EQ(test, bus->nodes[NODE_DDR].avg_bw, avg);
	KUNIT_EXPECT_EQ(test, bus->nodes[NODE_DDR].peak_bw, peak);
}

static void icc_test_failed_enable(struct kunit *test)
{
	struct icc_test_bus *bus = test->priv;

	bus->reject = true;
	KUNIT_EXPECT_EQ(test, icc_enable(bus->path), -ERANGE);
	icc_test_bus_check(test, 10, 20);
	KUNIT_ASSERT_EQ(test, icc_set_bw(bus->peer, 12, 24), 0);
	icc_test_bus_check(test, 12, 24);
	KUNIT_ASSERT_EQ(test, icc_enable(bus->path), 0);
	icc_test_bus_check(test, 52, 90);
}

static void icc_test_failed_disable(struct kunit *test)
{
	struct icc_test_bus *bus = test->priv;

	KUNIT_ASSERT_EQ(test, icc_enable(bus->path), 0);
	bus->reject = true;
	KUNIT_EXPECT_EQ(test, icc_disable(bus->path), -ERANGE);
	icc_test_bus_check(test, 50, 90);
	KUNIT_ASSERT_EQ(test, icc_set_bw(bus->peer, 12, 24), 0);
	icc_test_bus_check(test, 52, 90);
	KUNIT_ASSERT_EQ(test, icc_disable(bus->path), 0);
	icc_test_bus_check(test, 12, 24);
}

static void icc_test_failed_update(struct kunit *test)
{
	struct icc_test_bus *bus = test->priv;

	KUNIT_ASSERT_EQ(test, icc_enable(bus->path), 0);
	bus->reject = true;
	KUNIT_EXPECT_EQ(test, icc_set_bw(bus->path, 130, 180), -ERANGE);
	icc_test_bus_check(test, 50, 90);
	KUNIT_ASSERT_EQ(test, icc_disable(bus->path), 0);
	KUNIT_ASSERT_EQ(test, icc_enable(bus->path), 0);
	icc_test_bus_check(test, 50, 90);
}

static struct kunit_case icc_test_rollback_cases[] = {
	KUNIT_CASE(icc_test_failed_enable),
	KUNIT_CASE(icc_test_failed_disable),
	KUNIT_CASE(icc_test_failed_update),
	{}
};

static struct kunit_suite icc_test_rollback_suite = {
	.name = "interconnect-rollback",
	.init = icc_test_bus_init,
	.test_cases = icc_test_rollback_cases,
};

kunit_test_suites(&icc_test_suite, &icc_test_rollback_suite);

MODULE_AUTHOR("Kuan-Wei Chiu <visitorckw@gmail.com>");
MODULE_DESCRIPTION("KUnit tests for the Interconnect framework");
MODULE_LICENSE("GPL");
