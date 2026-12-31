/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Authors: 郭知秋, Grok Bot
 * Host simulation of CAN switching and dual-bus auto-detection.
 */
#include "mock_all.h"
#include <assert.h>
#include <stdlib.h>
#include "drivers/drv_twai.c"
#include "protocols/proto_manager.h"
#include "drivers/drv_j1850.h"

static pthread_mutex_t guard = PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP;
static uint16_t sr;
static int state = -1;
static int tx_pin, rx_pin, rate;
static int levels[49], modes[49];
static bool matrix_twai[49];
static twai_filter_config_t filter;
static char trace[100][48];
static int trace_n;
static int fail_install;
static int ecu_bus = -1;
static uint32_t ecu_rate = 500000;
static bool ecu_ext;
static bool pending;
static int probed[100], probed_n;
static int legacy_calls;
static int64_t clock_us;

void mock_enter(void) { pthread_mutex_lock(&guard); }
void mock_exit(void) { pthread_mutex_unlock(&guard); }
const char *esp_err_to_name(esp_err_t e) { (void)e; return "mock"; }

static void log_event(const char *s)
{
    if (trace_n < 100) snprintf(trace[trace_n++], 48, "%s", s);
}
static void log_num(const char *fmt, int n)
{
    char b[48];
    snprintf(b, sizeof(b), fmt, n);
    log_event(b);
}

SemaphoreHandle_t xSemaphoreCreateRecursiveMutexStatic(StaticSemaphore_t *s)
{
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&s->m, &a);
    pthread_mutexattr_destroy(&a);
    return s;
}
int xSemaphoreTakeRecursive(SemaphoreHandle_t s, TickType_t t)
{
    (void)t;
    return pthread_mutex_trylock(&s->m) == 0;
}
int xSemaphoreGiveRecursive(SemaphoreHandle_t s)
{
    return pthread_mutex_unlock(&s->m) == 0;
}

bool drv_sr595_is_ready(void) { return true; }
esp_err_t drv_sr595_write_mask(uint16_t mask, uint16_t value)
{
    assert(mask == 0x0600);
    sr = (uint16_t)((sr & (uint16_t)~mask) | (value & mask));
    if (sr == 0x0600) log_event("silence");
    else {
        assert(state == TWAI_STATE_RUNNING);
        int bus = sr == 0x0400 ? 0 : sr == 0x0200 ? 1 : -1;
        assert(bus >= 0);
        assert(tx_pin == (bus ? 6 : 4));
        assert(rx_pin == (bus ? 7 : 5));
        assert(matrix_twai[tx_pin]);
        int other = bus ? 4 : 6;
        assert(!matrix_twai[other] && levels[other] == 1 && modes[other] == GPIO_MODE_OUTPUT);
        assert(modes[bus ? 5 : 7] == GPIO_MODE_INPUT);
        log_num("enable%d", bus);
    }
    return ESP_OK;
}

esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level) { levels[pin] = (int)level; return ESP_OK; }
esp_err_t gpio_config(const gpio_config_t *c)
{
    assert(sr == 0x0600);
    for (int i = 0; i < 49; i++) if (c->pin_bit_mask & (1ULL << i)) modes[i] = c->mode;
    return ESP_OK;
}
void esp_rom_gpio_connect_out_signal(uint32_t pin, uint32_t sig, bool inv, bool oen)
{
    (void)inv; (void)oen;
    assert(sig == SIG_GPIO_OUT_IDX);
    matrix_twai[pin] = false;
}
void esp_rom_delay_us(uint32_t us) { (void)us; }

esp_err_t twai_driver_install(const twai_general_config_t *g, const twai_timing_config_t *t,
                              const twai_filter_config_t *f)
{
    assert(sr == 0x0600);
    assert(state == -1);
    if (fail_install) { fail_install--; log_event("install-fail"); return ESP_FAIL; }
    tx_pin = g->tx_io; rx_pin = g->rx_io; rate = t->rate; filter = *f;
    matrix_twai[tx_pin] = true;
    modes[tx_pin] = GPIO_MODE_OUTPUT;
    state = TWAI_STATE_STOPPED;
    pending = false;
    log_num("install%d", tx_pin == 4 ? 0 : 1);
    if (probed_n < 100) probed[probed_n++] = tx_pin == 4 ? 0 : 1;
    return ESP_OK;
}
esp_err_t twai_driver_uninstall(void)
{
    assert(sr == 0x0600);
    assert(state == TWAI_STATE_STOPPED || state == TWAI_STATE_BUS_OFF);
    state = -1;
    modes[tx_pin] = 0;
    log_event("uninstall");
    return ESP_OK;
}
esp_err_t twai_start(void)
{
    assert(state == TWAI_STATE_STOPPED && sr == 0x0600);
    state = TWAI_STATE_RUNNING;
    log_event("start");
    return ESP_OK;
}
esp_err_t twai_stop(void)
{
    assert(sr == 0x0600 && state == TWAI_STATE_RUNNING);
    state = TWAI_STATE_STOPPED;
    log_event("stop");
    return ESP_OK;
}
esp_err_t twai_get_status_info(twai_status_info_t *i)
{
    assert(state != -1);
    i->state = state;
    return ESP_OK;
}
esp_err_t twai_transmit(const twai_message_t *m, TickType_t t)
{
    (void)t;
    int bus = tx_pin == 4 ? 0 : 1;
    assert(sr == (bus ? 0x0200 : 0x0400));
    if (bus == ecu_bus && (uint32_t)rate == ecu_rate && (bool)m->extd == ecu_ext) pending = true;
    return ESP_OK;
}
esp_err_t twai_receive(twai_message_t *m, TickType_t t)
{
    clock_us += (int64_t)t * 1000;
    if (!pending) return ESP_ERR_TIMEOUT;
    pending = false;
    memset(m, 0, sizeof(*m));
    m->identifier = ecu_ext ? 0x18DAF110 : 0x7E8;
    m->extd = ecu_ext;
    m->data_length_code = 8;
    m->data[0] = 6;
    m->data[1] = 0x41;
    m->data[2] = 0x00;
    return ESP_OK;
}
esp_err_t twai_clear_receive_queue(void) { pending = false; return ESP_OK; }
int64_t esp_timer_get_time(void) { return clock_us; }

/* Legacy protocol stubs. */
esp_err_t drv_j1850_init(drv_j1850_mode_t m) { (void)m; legacy_calls++; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t drv_kline_init(uint32_t b) { (void)b; legacy_calls++; return ESP_ERR_NOT_SUPPORTED; }
bool drv_j1850_is_ready(void) { return false; }
esp_err_t drv_j1850_set_mode(drv_j1850_mode_t m) { (void)m; return ESP_FAIL; }
esp_err_t drv_j1850_send(const uint8_t *d, size_t n, bool b) { (void)d;(void)n;(void)b;return ESP_FAIL; }
esp_err_t drv_j1850_receive(uint8_t *d,size_t n,size_t *r,bool b,uint32_t t)
{ (void)d;(void)n;(void)r;(void)b;(void)t;return ESP_FAIL; }
od_err_t kwp_hw_init_5baud(uint8_t a,od_protocol_t *p,uint8_t *x,uint8_t *y)
{ (void)a;(void)p;(void)x;(void)y;return OD_ERR_NO_DATA; }
od_err_t kwp_hw_init_fast(void) { return OD_ERR_NO_DATA; }
od_err_t kwp_hw_exchange(od_protocol_t p,const uint8_t *q,size_t n,uint8_t *r,size_t m,size_t *l,uint32_t t)
{ (void)p;(void)q;(void)n;(void)r;(void)m;(void)l;(void)t;return OD_ERR_NO_DATA; }

static void *other_task(void *arg)
{
    (void)arg;
    drv_twai_frame_t f = {0};
    uint8_t req[2] = {1,0}, resp[32];
    size_t len = 0;
    assert(drv_twai_send(&f, 0) == DRV_TWAI_ERR_BUSY);
    assert(drv_twai_receive(&f, 0) == DRV_TWAI_ERR_BUSY);
    assert(drv_twai_clear_rx_queue() == DRV_TWAI_ERR_BUSY);
    assert(drv_twai_select_bus(OD_CAN_BUS0) == DRV_TWAI_ERR_BUSY);
    assert(drv_twai_deinit() == DRV_TWAI_ERR_BUSY);
    assert(proto_manager_exchange(req,2,resp,sizeof(resp),&len,100) == PROTO_ERR_BUSY);
    assert(proto_manager_uds_exchange(0x7e0,0x7e8,false,req,2,resp,sizeof(resp),&len,100) == PROTO_ERR_BUSY);
    assert(proto_manager_auto_detect(NULL) == PROTO_ERR_BUSY);
    assert(proto_manager_select_can(OD_CAN_BUS0,DRV_TWAI_BITRATE_KEEP) == PROTO_ERR_BUSY);
    return NULL;
}

static drv_twai_status_t status(void)
{
    drv_twai_status_t s;
    assert(drv_twai_get_status(&s) == ESP_OK);
    return s;
}

int main(void)
{
    assert(drv_twai_lock_init() == ESP_OK);
    proto_manager_init();
    assert(drv_twai_init(DRV_TWAI_BITRATE_250K,true) == ESP_OK);
#if CONFIG_OPENDIAG_CAN1_MCP2518FD
    trace_n=0;
    assert(drv_twai_select_bus(OD_CAN_BUS1) == ESP_ERR_NOT_SUPPORTED);
    assert(trace_n == 0 && status().ready && status().bus == OD_CAN_BUS0);
    ecu_bus=-1;
    assert(proto_manager_auto_detect(NULL) == OD_ERR_NO_DATA);
    puts("MCP2518FD stub tests passed");
    return 0;
#endif
    assert(drv_twai_reconfigure(DRV_TWAI_BITRATE_250K,0x1234,0x5678) == ESP_OK);
    trace_n=0;
    assert(drv_twai_select_bus(OD_CAN_BUS1) == ESP_OK);
    const char *expected[]={"silence","stop","uninstall","install1","start","enable1"};
    assert(trace_n==6);
    for(int i=0;i<6;i++){ if(strcmp(trace[i],expected[i])) fprintf(stderr,"%d: %s != %s\n",i,trace[i],expected[i]); assert(strcmp(trace[i],expected[i])==0); }
    assert(rate==250000 && filter.acceptance_code==0x1234 && filter.acceptance_mask==0x5678 && filter.single_filter);

    assert(drv_twai_select_bus_bitrate(OD_CAN_BUS0,DRV_TWAI_BITRATE_500K)==ESP_OK);
    assert(rate==500000 && filter.acceptance_code==0x1234);
    trace_n=0;
    assert(drv_twai_select_bus((od_can_bus_t)2)==ESP_ERR_INVALID_ARG);
    assert(drv_twai_select_bus_bitrate(OD_CAN_BUS1,(drv_twai_bitrate_t)123)==ESP_ERR_INVALID_ARG);
    assert(trace_n==0);

    state=TWAI_STATE_BUS_OFF;
    assert(drv_twai_select_bus(OD_CAN_BUS1)==ESP_OK);
    assert(state==TWAI_STATE_RUNNING && status().bus==OD_CAN_BUS1);

    fail_install=1;
    assert(drv_twai_select_bus(OD_CAN_BUS0)==ESP_FAIL);
    assert(status().bus==OD_CAN_BUS1 && status().ready && sr==0x0200);
    fail_install=2;
    assert(drv_twai_select_bus(OD_CAN_BUS0)==ESP_FAIL);
    assert(!status().ready && sr==0x0600 && state==-1);
    assert(drv_twai_select_bus(OD_CAN_BUS0)==ESP_OK);

    assert(drv_twai_transaction_begin()==ESP_OK);
    assert(drv_twai_transaction_begin()==ESP_OK);
    pthread_t th;
    assert(pthread_create(&th,NULL,other_task,NULL)==0);
    assert(pthread_join(th,NULL)==0);
    drv_twai_transaction_end();
    drv_twai_transaction_end();

    od_protocol_t p;
    ecu_bus=0; ecu_rate=500000; ecu_ext=false;
    assert(proto_manager_auto_detect(&p)==OD_OK && p==OD_PROTO_ISO15765_11B_500K);
    assert(status().bus==OD_CAN_BUS0);

    ecu_bus=1; ecu_rate=250000; ecu_ext=true;
    probed_n=0;
    assert(proto_manager_auto_detect(&p)==OD_OK && p==OD_PROTO_ISO15765_29B_250K);
    assert(status().bus==OD_CAN_BUS1);
    bool changed=false;
    for(int i=1;i<probed_n;i++){
        if(probed[i]!=probed[i-1]){ assert(!changed); changed=true; }
        assert(!(changed && probed[i]==0));
    }
    assert(probed[0]==0 && changed);

    assert(proto_manager_select_can(OD_CAN_BUS0,DRV_TWAI_BITRATE_KEEP)==OD_OK);
    assert(proto_manager_can_is_manual());
    legacy_calls=0;
    probed_n=0;
    assert(proto_manager_auto_detect(&p)==OD_ERR_NO_DATA);
    for(int i=0;i<probed_n;i++) assert(probed[i]==0);
    assert(legacy_calls>0);

    assert(proto_manager_can_auto()==OD_OK);
    assert(!proto_manager_can_is_manual());
    assert(proto_manager_auto_detect(&p)==OD_OK && status().bus==OD_CAN_BUS1);

    assert(proto_manager_select_can(OD_CAN_BUS1,DRV_TWAI_BITRATE_125K)==OD_OK);
    ecu_rate=125000; ecu_ext=false;
    assert(proto_manager_auto_detect(&p)==OD_OK && status().bitrate==DRV_TWAI_BITRATE_125K);

    assert(drv_twai_deinit()==ESP_OK);
    assert(sr==0x0600 && !drv_twai_is_ready());
    puts("CAN switching and auto-detection tests passed");
    return 0;
}
