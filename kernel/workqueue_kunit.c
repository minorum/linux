// SPDX-License-Identifier: GPL-2.0-only
/* Included by workqueue.c to exercise freezer accounting on a private queue. */
#include <kunit/test.h>

struct wq_thaw_test {
	struct work_struct work;
	struct completion done;
};

static void wq_thaw_complete(struct work_struct *work)
{
	struct wq_thaw_test *ctx = container_of(work, struct wq_thaw_test, work);

	complete(&ctx->done);
}

static void wq_cancel_frozen(struct kunit *test)
{
	bool control, queued, cancelled, requeued, completed;
	struct workqueue_struct *wq;
	struct wq_thaw_test ctx;
	int cpu;

	/* Use the same queue type as devfreq without freezing other queues. */
	wq = create_freezable_workqueue("wq-thaw-test");
	KUNIT_ASSERT_NOT_NULL(test, wq);
	init_completion(&ctx.done);
	INIT_WORK_ONSTACK(&ctx.work, wq_thaw_complete);

	cpus_read_lock();
	cpu = cpumask_first(cpu_online_mask);
	control = queue_work_on(cpu, wq, &ctx.work) && wait_for_completion_timeout(&ctx.done, HZ);
	cancel_work_sync(&ctx.work);
	reinit_completion(&ctx.done);

	/* Freeze just this wq. Leave saved limits intact for normal thaw. */
	scoped_guard(mutex, &wq->mutex) {
		WRITE_ONCE(wq->max_active, 0);
		WRITE_ONCE(wq->min_active, 0);
		wq_update_node_max_active(wq, -1);
	}
	queued = queue_work_on(cpu, wq, &ctx.work);
	cancelled = cancel_work_sync(&ctx.work);
	scoped_guard(mutex, &wq->mutex)
		wq_adjust_max_active(wq);

	requeued = queue_work_on(cpu, wq, &ctx.work);
	completed = wait_for_completion_timeout(&ctx.done, HZ);
	cancel_work_sync(&ctx.work);
	cpus_read_unlock();

	destroy_work_on_stack(&ctx.work);
	destroy_workqueue(wq);

	kunit_info(test, "control=%d queued=%d cancelled=%d requeued=%d completed=%d\n",
		   control, queued, cancelled, requeued, completed);
	KUNIT_EXPECT_TRUE(test, control);
	KUNIT_EXPECT_TRUE(test, queued);
	KUNIT_EXPECT_TRUE(test, cancelled);
	KUNIT_EXPECT_TRUE(test, requeued);
	KUNIT_EXPECT_TRUE(test, completed);
}

static struct kunit_case wq_thaw_cases[] = {
	KUNIT_CASE(wq_cancel_frozen),
	{}
};

static struct kunit_suite wq_thaw_suite = {
	.name = "workqueue-thaw",
	.test_cases = wq_thaw_cases,
};
kunit_test_suite(wq_thaw_suite);
