#define _POSIX_C_SOURCE 200809L
#include "axm_pool.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <unistd.h>

struct axm_pool {
    int total_threads;       /* includes caller thread */
    int num_workers;         /* background pthreads */
    pthread_t* workers;

    pthread_mutex_t mu;
    pthread_cond_t cv_work;
    pthread_cond_t cv_done;

    _Atomic int shutdown;
    _Atomic int sleeping_count;
    _Atomic int generation;
    _Atomic int next_item;
    _Atomic int remaining_active;

    int job_count;
    int job_chunk;
    axm_job_fn job_fn;
    void* job_user;
};

int axm_host_cpu_count(void) {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    if (n < 1) return 1;
    if (n > 128) return 128;
    return (int)n;
}

static void run_work_loop(axm_pool* pool, int worker_idx) {
    int count = pool->job_count;
    int chunk = pool->job_chunk > 0 ? pool->job_chunk : 1;
    axm_job_fn fn = pool->job_fn;
    void* user = pool->job_user;
    if (!fn || count <= 0) return;

    for (;;) {
        int start = atomic_fetch_add_explicit(&pool->next_item, chunk, memory_order_seq_cst);
        if (start >= count) break;
        int end = start + chunk;
        if (end > count) end = count;
        for (int i = start; i < end; ++i) {
            fn(i, worker_idx, user);
        }
    }
}

typedef struct {
    axm_pool* pool;
    int worker_idx;
} worker_arg;

static void* worker_entry(void* arg) {
    worker_arg wa = *(worker_arg*)arg;
    free(arg);
    axm_pool* pool = wa.pool;
    int seen_gen = 0;

    for (;;) {
        int cur_gen = atomic_load_explicit(&pool->generation, memory_order_seq_cst);
        if (cur_gen == seen_gen) {
            if (atomic_load_explicit(&pool->shutdown, memory_order_seq_cst)) break;
            pthread_mutex_lock(&pool->mu);
            atomic_fetch_add_explicit(&pool->sleeping_count, 1, memory_order_seq_cst);
            while (atomic_load_explicit(&pool->generation, memory_order_seq_cst) == seen_gen &&
                   !atomic_load_explicit(&pool->shutdown, memory_order_seq_cst)) {
                pthread_cond_wait(&pool->cv_work, &pool->mu);
            }
            atomic_fetch_sub_explicit(&pool->sleeping_count, 1, memory_order_seq_cst);
            pthread_mutex_unlock(&pool->mu);
            if (atomic_load_explicit(&pool->shutdown, memory_order_seq_cst) &&
                atomic_load_explicit(&pool->generation, memory_order_seq_cst) == seen_gen) {
                break;
            }
            cur_gen = atomic_load_explicit(&pool->generation, memory_order_seq_cst);
        }
        seen_gen = cur_gen;

        run_work_loop(pool, wa.worker_idx);

        if (atomic_fetch_sub_explicit(&pool->remaining_active, 1, memory_order_seq_cst) == 1) {
            pthread_mutex_lock(&pool->mu);
            pthread_cond_signal(&pool->cv_done);
            pthread_mutex_unlock(&pool->mu);
        }
    }
    return NULL;
}

axm_pool* axm_pool_create(int num_threads) {
    if (num_threads <= 0) num_threads = axm_host_cpu_count();
    if (num_threads > 128) num_threads = 128;

    axm_pool* pool = (axm_pool*)calloc(1, sizeof(axm_pool));
    if (!pool) return NULL;

    pool->total_threads = num_threads;
    pool->num_workers = (num_threads > 1) ? (num_threads - 1) : 0;
    pthread_mutex_init(&pool->mu, NULL);
    pthread_cond_init(&pool->cv_work, NULL);
    pthread_cond_init(&pool->cv_done, NULL);
    atomic_init(&pool->shutdown, 0);
    atomic_init(&pool->sleeping_count, 0);
    atomic_init(&pool->generation, 0);
    atomic_init(&pool->next_item, 0);
    atomic_init(&pool->remaining_active, 0);

    if (pool->num_workers > 0) {
        pool->workers = (pthread_t*)calloc((size_t)pool->num_workers, sizeof(pthread_t));
        if (!pool->workers) {
            pthread_mutex_destroy(&pool->mu);
            pthread_cond_destroy(&pool->cv_work);
            pthread_cond_destroy(&pool->cv_done);
            free(pool);
            return NULL;
        }
        for (int i = 0; i < pool->num_workers; ++i) {
            worker_arg* wa = (worker_arg*)malloc(sizeof(worker_arg));
            if (!wa) continue;
            wa->pool = pool;
            wa->worker_idx = i + 1;
            if (pthread_create(&pool->workers[i], NULL, worker_entry, wa) != 0) {
                free(wa);
                pool->num_workers = i;
                pool->total_threads = i + 1;
                break;
            }
        }
    }
    return pool;
}

void axm_pool_destroy(axm_pool* pool) {
    if (!pool) return;
    pthread_mutex_lock(&pool->mu);
    atomic_store_explicit(&pool->shutdown, 1, memory_order_seq_cst);
    pthread_cond_broadcast(&pool->cv_work);
    pthread_mutex_unlock(&pool->mu);

    for (int i = 0; i < pool->num_workers; ++i) {
        pthread_join(pool->workers[i], NULL);
    }
    free(pool->workers);
    pthread_cond_destroy(&pool->cv_done);
    pthread_cond_destroy(&pool->cv_work);
    pthread_mutex_destroy(&pool->mu);
    free(pool);
}

int axm_pool_num_threads(const axm_pool* pool) {
    return pool ? pool->total_threads : 1;
}

void axm_pool_parallel_for(axm_pool* pool, int count, int chunk_size, axm_job_fn fn, void* user_data) {
    if (!fn || count <= 0) return;
    if (!pool || pool->num_workers <= 0 || count <= chunk_size) {
        for (int i = 0; i < count; ++i) fn(i, 0, user_data);
        return;
    }

    pool->job_count = count;
    pool->job_chunk = (chunk_size > 0) ? chunk_size : 1;
    pool->job_fn = fn;
    pool->job_user = user_data;

    atomic_store_explicit(&pool->next_item, 0, memory_order_seq_cst);
    atomic_store_explicit(&pool->remaining_active, pool->num_workers, memory_order_seq_cst);
    atomic_fetch_add_explicit(&pool->generation, 1, memory_order_seq_cst);

    if (atomic_load_explicit(&pool->sleeping_count, memory_order_seq_cst) > 0) {
        pthread_mutex_lock(&pool->mu);
        pthread_cond_broadcast(&pool->cv_work);
        pthread_mutex_unlock(&pool->mu);
    } else {
        /* Guarantee zero missed wakeup even if a worker is entering wait */
        pthread_mutex_lock(&pool->mu);
        pthread_cond_broadcast(&pool->cv_work);
        pthread_mutex_unlock(&pool->mu);
    }

    /* Caller participates as worker 0 */
    run_work_loop(pool, 0);

    /* Wait until all background workers complete this generation */
    if (atomic_load_explicit(&pool->remaining_active, memory_order_seq_cst) > 0) {
        pthread_mutex_lock(&pool->mu);
        while (atomic_load_explicit(&pool->remaining_active, memory_order_seq_cst) > 0) {
            pthread_cond_wait(&pool->cv_done, &pool->mu);
        }
        pthread_mutex_unlock(&pool->mu);
    }
}

typedef struct {
    _Atomic uint64_t sum;
    int iter;
} stress_ctx;

static void stress_job(int item_idx, int worker_idx, void* user_data) {
    (void)worker_idx;
    stress_ctx* c = (stress_ctx*)user_data;
    uint64_t v = (uint64_t)(item_idx + 1) ^ ((uint64_t)c->iter * 0x9e3779b9ULL);
    atomic_fetch_add_explicit(&c->sum, v, memory_order_relaxed);
}

int axm_pool_stress_test(int num_threads, int iterations) {
    if (iterations <= 0) iterations = 16;
    if (num_threads <= 0) num_threads = 2;
    axm_pool* pool = axm_pool_create(num_threads);
    if (!pool) return 0;

    int passed = 0;
    const int n_items = 4096;
    for (int it = 0; it < iterations; ++it) {
        stress_ctx ctx;
        atomic_init(&ctx.sum, 0);
        ctx.iter = it + 1;
        axm_pool_parallel_for(pool, n_items, 16, stress_job, &ctx);

        uint64_t expected = 0;
        for (int i = 0; i < n_items; ++i) {
            expected += (uint64_t)(i + 1) ^ ((uint64_t)(it + 1) * 0x9e3779b9ULL);
        }
        if (atomic_load_explicit(&ctx.sum, memory_order_seq_cst) == expected) {
            passed++;
        }
    }
    axm_pool_destroy(pool);
    return passed;
}
