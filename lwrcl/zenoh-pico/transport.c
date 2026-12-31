#include "transport.h"
#include <stdatomic.h>
#include <pthread.h>
#include <stdlib.h>

#include <stdio.h>
#include <string.h>
#include <time.h>
#include <zenoh-pico.h>

static z_owned_session_t session;

static char zid[33];
static uint8_t attachment[33];
static unsigned entity_id;

struct pico_frame {
    struct pico_frame *next;
    size_t size;
    size_t capacity;
    uint8_t data[];
};

// One reusable small frame across all endpoints. Exchanging ownership
// keeps outstanding messages private even with asynchronous receivers.
enum { reusable_frame_limit = 512 };
static atomic_uintptr_t spare_frame;

// The 4-byte CDR header precedes an 8-byte aligned body. Reserve at
// most seven extra bytes so this holds even for 32-bit MCU allocators.
static pico_frame *allocate_frame(size_t size)
{
    if (size <= reusable_frame_limit) {
        pico_frame *spare = (pico_frame *)atomic_exchange_explicit(&spare_frame, 0, memory_order_acq_rel);
        if (spare && spare->capacity >= size) {
            spare->size = size;
            return spare;
        }
        if (spare) free(spare);
    }
    pico_frame *s = malloc(sizeof(*s) + size + 7);
    if (s) s->capacity = s->size = size;
    return s;
}

static uint8_t *frame_bytes(pico_frame *s)
{
    return s->data + ((4u - (uintptr_t)s->data) & 7u);
}

struct pico_endpoint {
    z_owned_liveliness_token_t token;
    z_owned_publisher_t pub;
    z_owned_subscriber_t sub, monitor;
    atomic_uint *matches;
    char pattern[320];
    uint64_t sequence, gid_tail;
    char key[256];
    unsigned depth, count;
    int subscriber;
    struct pico_frame *head, *tail;
    atomic_uint refs;
    atomic_uint ready;
    struct pico_endpoint *next;
};

static pico_endpoint *subscriptions;
static pthread_mutex_t queue_lock = PTHREAD_MUTEX_INITIALIZER;

static struct pico_frame *pop(pico_endpoint *ep)
{
    struct pico_frame *s = ep->head;
    if (s) {
        ep->head = s->next;
        if (!ep->head) ep->tail = NULL;
        --ep->count;
    }
    return s;
}

static void enqueue(pico_endpoint *ep, struct pico_frame *s)
{
    pthread_mutex_lock(&queue_lock);
    struct pico_frame *evicted = ep->count == ep->depth ? pop(ep) : NULL;
    s->next = NULL;
    if (ep->tail) ep->tail->next = s;
    else ep->head = s;
    ep->tail = s;
    ++ep->count;
    if (ep->count == 1) atomic_store_explicit(&ep->ready, 1, memory_order_release);
    pthread_mutex_unlock(&queue_lock);
    if (evicted) pico_release_frame(evicted);
}

static void receive(z_loaned_sample_t *sample, void *context)
{
    const z_loaned_bytes_t *payload = z_sample_payload(sample);
    size_t size = z_bytes_len(payload);
    if (size < 4 || size > MAX_FRAME) return;
    pico_frame *s = allocate_frame(size);
    if (!s) return;
    z_bytes_reader_t reader = z_bytes_get_reader(payload);
    if (z_bytes_reader_read(&reader, frame_bytes(s), size) == size) enqueue(context, s);
    else free(s);
}

size_t pico_take(pico_endpoint *ep, uint8_t *frame)
{
    return pico_take_pending(ep, frame, NULL);
}

size_t pico_take_pending(pico_endpoint *ep, uint8_t *frame, int *more)
{
    uint8_t *data;
    size_t size;
    pico_frame *s = pico_take_frame(ep, &data, &size, more);
    if (!s) return 0;
    memcpy(frame, data, size);
    pico_release_frame(s);
    return size;
}

pico_frame *pico_take_frame(pico_endpoint *ep, uint8_t **data, size_t *size, int *more)
{
    if (more) *more = 0;
    // Idle subscriptions share a single lock. Skip it until the first
    // enqueue, then recheck the queue under the lock as usual.
    if (!ep || !atomic_load_explicit(&ep->ready, memory_order_acquire)) return NULL;
    pthread_mutex_lock(&queue_lock);
    struct pico_frame *s = pop(ep);
    if (!ep->head) atomic_store_explicit(&ep->ready, 0, memory_order_release);
    if (more) *more = ep->head != NULL;
    pthread_mutex_unlock(&queue_lock);
    if (s) {
        *data = frame_bytes(s);
        *size = s->size;
    }
    return s;
}

void pico_release_frame(pico_frame *frame)
{
    if (frame && frame->capacity <= reusable_frame_limit)
        frame = (pico_frame *)atomic_exchange_explicit(&spare_frame, (uintptr_t)frame, memory_order_acq_rel);
    if (frame) free(frame);
}

int pico_open(void)
{
    z_owned_config_t config;
    if (z_config_default(&config) < 0) return -1;
    if (zp_config_insert(z_loan_mut(config), Z_CONFIG_MODE_KEY, "client") < 0 ||
        zp_config_insert(z_loan_mut(config), Z_CONFIG_CONNECT_KEY, ROUTER) < 0) {
        z_drop(z_move(config));
        return -1;
    }
    int rc = z_open(&session, z_move(config), NULL);
    if (rc < 0) return rc;
    z_id_t id = z_info_zid(z_loan(session));
    z_owned_string_t str;
    if (z_id_to_string(&id, &str) < 0) goto fail;
    memset(zid, 0, sizeof(zid));
    size_t len = z_string_len(z_loan(str));
    if (len < sizeof(zid)) memcpy(zid, z_string_data(z_loan(str)), len);
    z_drop(z_move(str));
    if (!zid[0]) goto fail;
    attachment[16] = 16;
    memcpy(attachment + 17, id.id, 16);



    return 0;
fail:
    z_drop(z_move(session));
    return -1;
}

void pico_close(void)
{
    z_drop(z_move(session));
    free((pico_frame *)atomic_exchange_explicit(&spare_frame, 0, memory_order_acq_rel));
}

static void mangle(char *str)
{
    for (; *str; ++str) if (*str == '/') *str = '%';
}

static void release_subscription(void *context);

pico_endpoint *pico_declare(unsigned node, const char *name, const char *ns,
                            const char *topic, const char *type, unsigned depth,
                            int subscriber, int best_effort)
{
    pico_endpoint *ep = calloc(1, sizeof(*ep));
    if (!ep) return NULL;
    unsigned eid = topic ? ++entity_id : 0;
    atomic_init(&ep->ready, 0);
    ep->depth = depth;
    ep->subscriber = subscriber;
    char graph[448];
    int n = snprintf(graph, sizeof(graph), "@ros2_lv/" DOMAIN "/%s/%u/%u/%s/%%/",
                     zid, node, eid, topic ? (subscriber ? "MS" : "MP") : "NN");
    if (n < 0 || (size_t)n >= sizeof(graph)) goto fail;
    size_t pos = n;
    n = snprintf(graph + pos, sizeof(graph) - pos, "%s", ns);
    if (n < 0 || (size_t)n >= sizeof(graph) - pos) goto fail;
    mangle(graph + pos);
    pos += n;
    n = snprintf(graph + pos, sizeof(graph) - pos, "/%s", name);
    if (n < 0 || (size_t)n >= sizeof(graph) - pos) goto fail;
    pos += n;
    if (topic) {
        if (!depth) goto fail;
        n = snprintf(ep->key, sizeof(ep->key), DOMAIN "%s/%s", topic, type);
        if (n < 0 || (size_t)n >= sizeof(ep->key)) goto fail;
        n = snprintf(graph + pos, sizeof(graph) - pos, "/%s", topic);
        if (n < 0 || (size_t)n >= sizeof(graph) - pos) goto fail;
        mangle(graph + pos + 1);
        int len = snprintf(ep->pattern, sizeof(ep->pattern),
                           "@ros2_lv/" DOMAIN "/*/*/*/%s/*/*/*%s/%s/*",
                           subscriber ? "MP" : "MS", graph + pos, type);
        if (len < 0 || (size_t)len >= sizeof(ep->pattern)) goto fail;
        pos += n;
        n = snprintf(graph + pos, sizeof(graph) - pos, "/%s/%s::,%u:,:,:,,",
                     type, best_effort ? "2" : "", depth);
        if (n < 0 || (size_t)n >= sizeof(graph) - pos) goto fail;
    }
    z_view_keyexpr_t view;
    if (z_view_keyexpr_from_str(&view, graph) < 0 ||
        z_liveliness_declare_token(z_loan(session), &ep->token, z_loan(view), NULL) < 0)
        goto fail;
    if (!topic) return ep;
    if (z_view_keyexpr_from_str(&view, ep->key) < 0) goto undo;
    if (subscriber) {
        z_owned_closure_sample_t callback;
        // Keep the queue alive until Zenoh releases its last callback.
        atomic_init(&ep->refs, 2);
        z_closure(&callback, receive, release_subscription, ep);
        if (z_declare_subscriber(z_loan(session), &ep->sub, z_loan(view),
                                 z_move(callback), NULL) < 0) goto undo;
        ep->next = subscriptions;
        subscriptions = ep;
    } else {
        z_id_t id = z_info_zid(z_loan(session));
        memcpy(&ep->gid_tail, id.id + 8, 8);
        ep->gid_tail ^= (uint64_t)eid << 32;
        if (z_declare_publisher(z_loan(session), &ep->pub, z_loan(view), NULL) < 0)
            goto undo;
    }
    return ep;
undo:
    z_drop(z_move(ep->token));
fail:
    free(ep);
    return NULL;
}

static void track(z_loaned_sample_t *sample, void *context)
{
    atomic_uint *count = context;
    if (z_sample_kind(sample) == Z_SAMPLE_KIND_PUT) atomic_fetch_add(count, 1);
    else if (atomic_load(count)) atomic_fetch_sub(count, 1);
}

// Only allocate a graph subscription if the application asks for a count.
unsigned pico_matches(pico_endpoint *ep)
{
    if (!ep) return 0;
    if (!ep->matches) {
        z_view_keyexpr_t view;
        if (z_view_keyexpr_from_str(&view, ep->pattern) < 0) return 0;
        atomic_uint *count = malloc(sizeof(*count));
        if (!count) return 0;
        atomic_init(count, 0);
        z_owned_closure_sample_t cb;
        z_closure(&cb, track, free, count);
        z_liveliness_subscriber_options_t opts;
        z_liveliness_subscriber_options_default(&opts);
        opts.history = true;
        if (z_liveliness_declare_subscriber(z_loan(session), &ep->monitor, z_loan(view),
                                            z_move(cb), &opts) < 0) return 0;
        ep->matches = count;
    }
    return atomic_load(ep->matches);
}

static void release_subscription(void *context)
{
    pico_endpoint *ep = context;
    if (atomic_fetch_sub(&ep->refs, 1) != 1) return;
    while (ep->head) free(pop(ep));
    free(ep);
}

void pico_drop(pico_endpoint *ep)
{
    if (!ep) return;
    if (ep->matches) z_drop(z_move(ep->monitor));
    z_drop(z_move(ep->token));
    if (ep->subscriber) {
        pico_endpoint **slot = &subscriptions;
        while (*slot != ep) slot = &(*slot)->next;
        *slot = ep->next;
        z_drop(z_move(ep->sub));
        release_subscription(ep);
        return;
    } else if (ep->key[0]) {
        z_drop(z_move(ep->pub));
    }
    free(ep);
}

static void store64(uint8_t *dst, uint64_t value)
{
    for (unsigned i = 0; i < 8; ++i) dst[i] = (uint8_t)(value >> (8 * i));
}

int pico_publish(pico_endpoint *ep, const uint8_t *frame, size_t size)
{
    if (!ep || size > MAX_FRAME) return -1;
    struct timespec ts = {0};
    clock_gettime(CLOCK_REALTIME, &ts);
    store64(attachment, ++ep->sequence);
    store64(attachment + 8, (uint64_t)ts.tv_sec * 1000000000 + ts.tv_nsec);
    store64(attachment + 25, ep->gid_tail);
    z_owned_bytes_t data, meta;
    if (z_bytes_copy_from_buf(&data, frame, size) < 0) return -1;
    if (z_bytes_copy_from_buf(&meta, attachment, sizeof(attachment)) < 0) {
        z_drop(z_move(data));
        return -1;
    }
    z_publisher_put_options_t opts;
    z_publisher_put_options_default(&opts);
    opts.attachment = z_move(meta);
    int result = z_publisher_put(z_loan(ep->pub), z_move(data), &opts);

#if !Z_FEATURE_LOCAL_SUBSCRIBER
    // A router does not reflect publications back to the same session.
    for (pico_endpoint *sub = subscriptions; sub; sub = sub->next) {
        if (strcmp(ep->key, sub->key)) continue;
        pico_frame *s = allocate_frame(size);
        if (!s) continue;
        memcpy(frame_bytes(s), frame, size);
        enqueue(sub, s);
    }
#endif
    return result;
}
