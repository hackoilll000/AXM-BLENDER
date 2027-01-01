#ifndef AXM_POOL_H
#define AXM_POOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*axm_job_fn)(int item_idx, int worker_idx, void* user_data);

typedef struct axm_pool axm_pool;

/* Create a persistent lock-free pthread worker pool (zero libgomp).
 * Uses atomic sleeping_count + memory_order_seq_cst to prevent missed wakeups. */
axm_pool* axm_pool_create(int num_threads);
void axm_pool_destroy(axm_pool* pool);
int axm_pool_num_threads(const axm_pool* pool);

/* Execute fn(i, worker_idx, user_data) for i in [0, count) using dynamic work stealing. */
void axm_pool_parallel_for(axm_pool* pool, int count, int chunk_size, axm_job_fn fn, void* user_data);

/* Run N consecutive multi-thread stress iterations verifying zero deadlocks & exact sum. */
int axm_pool_stress_test(int num_threads, int iterations);

/* Detect host CPU core count portably. */
int axm_host_cpu_count(void);

#ifdef __cplusplus
}
#endif

#endif
