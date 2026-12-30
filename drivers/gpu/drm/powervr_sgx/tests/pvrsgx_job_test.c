// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * KUnit tests of the job path's pure parts, included from pvrsgx_job.c: which
 * earlier jobs of a submit a wait depends on, and how many completions a
 * counting microkernel reports before a job's.
 */

#include <kunit/test.h>

static void job_test_intra_timeline(struct kunit *test)
{
	struct pvrsgx_signal s0[] = { { .handle = 5, .point = 3 } };
	struct pvrsgx_signal s1[] = { { .handle = 6, .point = 1 } };
	struct job_args prev[] = {
		{ .signals = s0, .nsignals = 1 },
		{ .signals = s1, .nsignals = 1 },
	};
	u32 intra[2];
	struct job_args ja = { .intra = intra };

	/* A later point than any signaled: not this submit's to satisfy. */
	KUNIT_EXPECT_FALSE(test, intra_waits(&ja, prev, 2, 5, 4));
	KUNIT_EXPECT_EQ(test, ja.nintra, 0);
	/* An earlier point: the job that signals past it, not the other handle's. */
	KUNIT_EXPECT_TRUE(test, intra_waits(&ja, prev, 2, 5, 2));
	KUNIT_EXPECT_EQ(test, ja.nintra, 1);
	KUNIT_EXPECT_EQ(test, ja.intra[0], 0);
	/* Waited on again: listed once. */
	KUNIT_EXPECT_TRUE(test, intra_waits(&ja, prev, 2, 5, 3));
	KUNIT_EXPECT_EQ(test, ja.nintra, 1);
}

static void job_test_intra_every_signaler(struct kunit *test)
{
	struct pvrsgx_signal s0[] = { { .handle = 7, .point = 1 } };
	struct pvrsgx_signal s1[] = { { .handle = 8 }, { .handle = 7, .point = 2 } };
	struct job_args prev[] = {
		{ .signals = s0, .nsignals = 1 },
		{ .signals = s1, .nsignals = 2 },
	};
	u32 intra[2];
	struct job_args ja = { .intra = intra };

	/* Point 0 (a binary syncobj, or a timeline's latest): every signaler. */
	KUNIT_EXPECT_TRUE(test, intra_waits(&ja, prev, 2, 7, 0));
	KUNIT_EXPECT_EQ(test, ja.nintra, 2);
	KUNIT_EXPECT_EQ(test, ja.intra[0], 0);
	KUNIT_EXPECT_EQ(test, ja.intra[1], 1);
}

static void job_test_completions(struct kunit *test)
{
	struct pvrsgx_device *sdev = kunit_kzalloc(test, sizeof(*sdev), GFP_KERNEL);
	struct pvrsgx_job job = { .noops_before = 10 };

	KUNIT_ASSERT_NOT_NULL(test, sdev);
	sdev->noops_seen = 10;
	/* No no-op ahead of it: its own completion. */
	KUNIT_EXPECT_EQ(test, job_completions(sdev, &job), 1);
	/* Two split invalidates sent ahead of it: they complete first. */
	job.noops_before = 12;
	KUNIT_EXPECT_EQ(test, job_completions(sdev, &job), 3);
	/* Across the counter's wrap. */
	sdev->noops_seen = 0xffffffff;
	job.noops_before = 1;
	KUNIT_EXPECT_EQ(test, job_completions(sdev, &job), 3);
}

/* fdinfo's engine time: render and transfer jobs, from send to end; not NULL jobs. */
static void job_test_account(struct kunit *test)
{
	struct pvrsgx_context *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct pvrsgx_job job = { .start_ns = 100 };

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->usage = pvrsgx_usage_new();
	KUNIT_ASSERT_NOT_NULL(test, ctx->usage);
	job.ctx = ctx;

	job.type = DRM_POWERVR_SGX_JOB_TYPE_RENDER;
	job_account(&job, 350);
	KUNIT_EXPECT_EQ(test, atomic64_read(&ctx->usage->busy_ns), 250);
	job.type = DRM_POWERVR_SGX_JOB_TYPE_TRANSFER;
	job_account(&job, 150);
	KUNIT_EXPECT_EQ(test, atomic64_read(&ctx->usage->busy_ns), 300);
	job.type = DRM_POWERVR_SGX_JOB_TYPE_NULL;
	job_account(&job, 1000);
	KUNIT_EXPECT_EQ(test, atomic64_read(&ctx->usage->busy_ns), 300);
	/* A clock read before the send adds nothing, rather than wrapping. */
	job.type = DRM_POWERVR_SGX_JOB_TYPE_RENDER;
	job_account(&job, 50);
	KUNIT_EXPECT_EQ(test, atomic64_read(&ctx->usage->busy_ns), 300);
	pvrsgx_usage_put(ctx->usage);
}

/*
 * The CPU latency limit: taken with the first job, kept while any is in
 * flight, released only by the delayed work after the last one.
 */
static void job_test_cpu_latency(struct kunit *test)
{
	struct pvrsgx_cpu_latency *cl = kunit_kzalloc(test, sizeof(*cl), GFP_KERNEL);

	if (!IS_ENABLED(CONFIG_CPU_IDLE))
		kunit_skip(test, "no CPU latency QoS without CONFIG_CPU_IDLE");
	KUNIT_ASSERT_NOT_NULL(test, cl);
	cpu_latency_init(cl, 50);
	cpu_latency_get(cl);
	KUNIT_EXPECT_TRUE(test, cpu_latency_qos_request_active(&cl->req));
	KUNIT_EXPECT_LE(test, cpu_latency_qos_limit(), 50);
	/* one of two freed: still held */
	cpu_latency_get(cl);
	cpu_latency_put(cl, 1);
	flush_delayed_work(&cl->release);
	KUNIT_EXPECT_TRUE(test, cpu_latency_qos_request_active(&cl->req));
	/* the last one: held until the delayed release runs */
	cpu_latency_put(cl, 1);
	KUNIT_EXPECT_TRUE(test, cpu_latency_qos_request_active(&cl->req));
	flush_delayed_work(&cl->release);
	KUNIT_EXPECT_FALSE(test, cpu_latency_qos_request_active(&cl->req));
	/* a submit during a pending release keeps the limit */
	cpu_latency_get(cl);
	cpu_latency_put(cl, 1);
	cpu_latency_get(cl);
	flush_delayed_work(&cl->release);
	KUNIT_EXPECT_TRUE(test, cpu_latency_qos_request_active(&cl->req));
	cpu_latency_put(cl, 1);
	cpu_latency_fini(cl);
	KUNIT_EXPECT_FALSE(test, cpu_latency_qos_request_active(&cl->req));
}

/* A core without a limit never adds a request. */
static void job_test_no_cpu_latency(struct kunit *test)
{
	struct pvrsgx_cpu_latency *cl = kunit_kzalloc(test, sizeof(*cl), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, cl);
	cpu_latency_init(cl, 0);
	cpu_latency_get(cl);
	KUNIT_EXPECT_FALSE(test, cpu_latency_qos_request_active(&cl->req));
	cpu_latency_put(cl, 1);
	cpu_latency_fini(cl);
}

static const char *job_test_fence_name(struct dma_fence *fence)
{
	return "pvrsgx_job_test";
}

static const struct dma_fence_ops job_test_fence_ops = {
	.get_driver_name = job_test_fence_name,
	.get_timeline_name = job_test_fence_name,
};

/*
 * A held job's turn: every other entity's job waits for it, its own entity's
 * never does, and once it is scheduled (or killed) nothing waits and the
 * record's reference is gone.
 */
static void job_test_ovl_turn(struct kunit *test)
{
	struct pvrsgx_overlap ovl = {};
	struct dma_fence *held, *other;
	spinlock_t *lock;	/* the two fences' */

	lock = kunit_kzalloc(test, sizeof(*lock), GFP_KERNEL);
	held = kzalloc_obj(*held);
	other = kzalloc_obj(*other);
	if (!lock || !held || !other) {
		kfree(held);
		kfree(other);
		KUNIT_FAIL_AND_ABORT(test, "no memory");
	}
	spin_lock_init(lock);
	dma_fence_init(held, &job_test_fence_ops, lock, dma_fence_context_alloc(1), 1, 0);
	dma_fence_init(other, &job_test_fence_ops, lock, dma_fence_context_alloc(1), 1, 0);

	KUNIT_EXPECT_NULL(test, ovl_turn_wait(&ovl, other));
	ovl.turn = dma_fence_get(held);
	KUNIT_EXPECT_PTR_EQ(test, ovl_turn_wait(&ovl, other), held);
	KUNIT_EXPECT_PTR_EQ(test, ovl_turn_wait(&ovl, other), held);	/* asked again: still */
	KUNIT_EXPECT_NULL(test, ovl_turn_wait(&ovl, held));
	KUNIT_EXPECT_PTR_EQ(test, ovl.turn, held);
	dma_fence_signal(held);
	KUNIT_EXPECT_NULL(test, ovl_turn_wait(&ovl, other));
	KUNIT_EXPECT_NULL(test, ovl.turn);
	KUNIT_EXPECT_EQ(test, kref_read(&held->refcount), 1);

	dma_fence_signal(other);
	dma_fence_put(held);
	dma_fence_put(other);
}

static struct kunit_case pvrsgx_job_test_cases[] = {
	KUNIT_CASE(job_test_intra_timeline),
	KUNIT_CASE(job_test_intra_every_signaler),
	KUNIT_CASE(job_test_completions),
	KUNIT_CASE(job_test_account),
	KUNIT_CASE(job_test_cpu_latency),
	KUNIT_CASE(job_test_no_cpu_latency),
	KUNIT_CASE(job_test_ovl_turn),
	{}
};

static struct kunit_suite pvrsgx_job_test_suite = {
	.name = "powervr_sgx_job",
	.test_cases = pvrsgx_job_test_cases,
};

kunit_test_suite(pvrsgx_job_test_suite);
