#include "ble.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "config.h"
#include "events.h"

#define TAG "ble"

#define SECURE_DEADLINE_S   60      // not encrypted this long with the pairing window open: dropped
#define UNPAIRED_DEADLINE_S 10      // the same with the window closed (BLE-11)
#define IDLE_DEADLINE_S     30      // encrypted and no write to RX or OTA this long: dropped (the app sends HELLO each 1 s)
#define UNSECURE_EVENT_MS   10000   // BT_UNSECURE not more often than this
#define SECREQ_DELAY_MS     1500    // столько ждём, что телефон включит шифрование сам
#define ASSEMBLY_QUIET_MS   3000    // assembly mode: a phone that writes nothing this long after it subscribed waits for the pairing
#define LOCKOUT_S           60      // пауза после трёх неверных кодов подряд
#define MAX_FAILS           3
#define RX_QUEUE            16      // 4 KB: the app sends up to 9 CAR_SET next to HELLO, and two phones share it
#define MSYS_RESERVE        6       // столько буферов стека оставляем ему самому

// Хвост у всех UUID одинаковый, отличается число n: 02CB000n-C0C3-40D0-819C-5A85998DCD99.
#define NOGPS_UUID(n) BLE_UUID128_INIT(0x99, 0xCD, 0x8D, 0x99, 0x85, 0x5A, 0x9C, 0x81, \
                                       0xD0, 0x40, 0xC3, 0xC0, (n), 0x00, 0xCB, 0x02)

static const ble_uuid128_t s_uuid_svc = NOGPS_UUID(1);
static const ble_uuid128_t s_uuid_tx  = NOGPS_UUID(2);
static const ble_uuid128_t s_uuid_rx  = NOGPS_UUID(3);
static const ble_uuid128_t s_uuid_ota = NOGPS_UUID(4);

typedef struct {
    uint16_t conn;
    char data[BLE_RX_MAX];
} rx_item_t;

// A connection. Changed in the task of the stack, read in net_task.
typedef struct {
    uint16_t conn;              // BLE_HS_CONN_HANDLE_NONE: the slot is free
    bool secure, subscribed, pairing;
    bool admitted;              // new phone pairing in the recovery window, not finished
    bool paired;                // paired with the code on this link: AUTH_SET may replace the key of the phone
    bool want_pair;             // assembly mode: the phone is a normal app: it sent AUTH or AUTH_SET, or stays silent (BLE-17)
    bool wrote;                 // the phone wrote to RX or OTA on this link
    bool peer_bonded, secreq_sent, resolved, unsecure_logged;
    int secreq_rc;              // the result of our own ble_gap_security_initiate(), valid with secreq_sent
    int enc_status;             // the status of the last failed encryption, 0 if none
    uint8_t tune_step;          // сколько просьб о настройке связи уже отправлено
    uint16_t mtu;
    uint32_t at_s;              // секунды от включения
    uint32_t last_rx_s;         // the last write to RX or OTA, or the moment the link got encrypted
    uint32_t at_ms, secure_ms;  // миллисекунды от включения
    uint32_t sub_ms;            // when the phone subscribed to TX
} link_t;

void ble_store_config_init(void);

// Стек нельзя останавливать, пока другая задача шлёт через него уведомление.
static SemaphoreHandle_t s_lock;
static bool s_up;
// The GATT table of this boot: with the assembly mode (BLE-17) RX and OTA take writes on a link that is not encrypted.
// Chosen once, as the stack is restarted by the radio switch; the mode itself ends at the first pairing
// (cfg_assembly), the table only at the next boot.
static bool s_open_table;
static volatile bool s_stopping;
static QueueHandle_t s_rx;
static char s_name[32];
static uint8_t s_addr_type;
static uint16_t s_tx_handle, s_rx_handle, s_ota_handle;
static void (*s_ota_cb)(uint16_t conn, const uint8_t *msg, size_t len);
// Данные производителя в рекламе: компания 0xFFFF, версия формата, флаги (ble.h).
#define ADV_OPEN 0x01
#define ADV_FULL 0x02
#define ADV_PHONES 0x04
#define ADV_ASSEMBLY 0x08
// Version 2: the flags byte, then the 4 characters of the box id (the XXXX of NonGPS-XXXX), as the scan response
// may not reach a phone that has the name cached.
#define ADV_ID_LEN 4
static uint8_t s_mfg[4 + ADV_ID_LEN] = {0xFF, 0xFF, 2, 0, '0', '0', '0', '0'};
static volatile uint8_t s_adv_flags;

static link_t s_links[BLE_LINKS];
static volatile uint32_t s_window_until, s_lock_until;    // секунды от включения
// The code of the pairing window, empty when it is closed. A code from BT_PAIR,<code> works for one phone.
static char s_code[7];
static bool s_code_once;
// The code is set in net_task and read in the task of the stack.
static portMUX_TYPE s_code_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile int s_bonds;
static int s_fails;
// Done once the stack is up: the box was powered on, open the recovery window.
static bool s_power_window, s_reset;
// The recovery window (BLE-16): opened by three quick power-ons, with the code BLE_DEFAULT_CODE. A phone that pairs in
// it erases nobody; on a full box it takes the place of the phone with the oldest last HELLO (BT_DROP). Set in the
// task of the stack and in ble_pair_open.
static volatile bool s_recovery;
static bool recovery_open(void);

// ---- окно сопряжения ----

static uint32_t now_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static bool pairing_allowed(void)
{
    uint32_t now = now_s();
    return now < s_window_until && now >= s_lock_until;
}

// A link that carries data: encrypted, or any link in the assembly mode.
static bool link_open(const link_t *l)
{
    return l->secure || cfg_assembly();
}

static bool full(void)
{
    return s_bonds >= BLE_MAX_BONDS;
}

static bool recovery_open(void)
{
    return s_recovery && pairing_allowed();
}

static link_t *link_find(uint16_t conn)
{
    for (int i = 0; i < BLE_LINKS; i++) {
        if (s_links[i].conn == conn && conn != BLE_HS_CONN_HANDLE_NONE) {
            return &s_links[i];
        }
    }
    return NULL;
}

static int links_used(void)
{
    int n = 0;
    for (int i = 0; i < BLE_LINKS; i++) {
        n += s_links[i].conn != BLE_HS_CONN_HANDLE_NONE;
    }
    return n;
}

// A new phone that began pairing in the recovery window (link_t.admitted) may write its keys after the window ended (the
// user types the code late, or another phone closed the window first), and must still drop the least recent phone.
static bool any_admitted(void)
{
    for (int i = 0; i < BLE_LINKS; i++) {
        if (s_links[i].admitted) {
            return true;
        }
    }
    return false;
}

static void link_clear(link_t *l)
{
    memset(l, 0, sizeof(*l));
    l->conn = BLE_HS_CONN_HANDLE_NONE;
    l->mtu = BLE_ATT_MTU_DFLT;
}

// BT_UNSECURE: a link that ended, or was dropped by us, without ever being encrypted, outside the pairing window.
// Once per link, and not more often than UNSECURE_EVENT_MS: it tells which side fails (#154).
static void log_unsecure(link_t *l)
{
    static uint32_t last_ms;
    uint32_t now = now_ms();
    if (l->secure || l->pairing || l->unsecure_logged || pairing_allowed() || cfg_assembly()) {
        return;
    }
    l->unsecure_logged = true;
    if (last_ms && now - last_ms < UNSECURE_EVENT_MS) {
        return;
    }
    last_ms = now ? now : 1;
    char sec[12] = "-", enc[12] = "-";
    if (l->secreq_sent) {
        snprintf(sec, sizeof(sec), "%d", l->secreq_rc);
    }
    if (l->enc_status) {
        snprintf(enc, sizeof(enc), "%d", l->enc_status);
    }
    events_add_kept('W', "BT_UNSECURE", "%lu bonded %d resolved %d secreq %s enc %s", (unsigned long)(now - l->at_ms),
               l->peer_bonded, l->resolved, sec, enc);
}

static void addr_str(const ble_addr_t *a, char out[BLE_ADDR_LEN])
{
    snprintf(out, BLE_ADDR_LEN, "%02X:%02X:%02X:%02X:%02X:%02X", a->val[5], a->val[4], a->val[3], a->val[2],
             a->val[1], a->val[0]);
}

// Уровень 1 — стек отклоняет любой запрос сопряжения; уровень 3 — принимает только сопряжение с
// кодом. Уже привязанные телефоны шифруют связь сохранённым ключом при любом уровне.
static void gate(void)
{
    ble_hs_cfg.sm_sec_lvl = pairing_allowed() ? 3 : 1;
}

// Окно сопряжения закрывается сразу, его код больше не действует.
static void window_close(void)
{
    s_recovery = false;
    taskENTER_CRITICAL(&s_code_lock);
    s_code[0] = '\0';
    s_window_until = now_s();
    taskEXIT_CRITICAL(&s_code_lock);
    gate();
}

static void pair_failed(int status)
{
    s_fails++;
    events_add_kept('W', "BT_PAIR_FAIL", "status %d", status);
    if (s_fails >= MAX_FAILS) {
        s_fails = 0;
        s_lock_until = now_s() + LOCKOUT_S;
        events_add_kept('W', "BT_LOCKOUT", "%d s", LOCKOUT_S);
    }
    gate();
}

// A full box refuses a new phone before this (PASSKEY_ACTION): a paired phone is removed only on purpose, by
// BT_FORGET. The exception is the recovery window: the keys are written after the right code, and the phone with the
// oldest last HELLO goes (BT_DROP). The stack would delete the oldest bond, whoever it is.
static int drop_least_recent(void);

static int on_store_status(struct ble_store_status_event *ev, void *arg)
{
    if (ev->event_code == BLE_STORE_EVENT_OVERFLOW) {
        if (!recovery_open() && !any_admitted()) {
            ESP_LOGW(TAG, "нет места для привязки");
            return BLE_HS_ENOMEM;
        }
        switch (ev->overflow.obj_type) {
        case BLE_STORE_OBJ_TYPE_OUR_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_ADDR:
            return drop_least_recent();
        default:
            break;
        }
    }
    return ble_store_util_status_rr(ev, arg);
}

static bool is_bonded(const ble_addr_t *id)
{
    struct ble_store_key_sec key = {0};
    struct ble_store_value_sec val;
    key.peer_addr = *id;
    return ble_store_read_peer_sec(&key, &val) == 0;
}

static void count_bonds(void)
{
    int n = 0;
    ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &n);
    s_bonds = n;
}

static int count_irk_cb(int obj_type, union ble_store_value *val, void *arg)
{
    int *irks = arg;
    if (val->sec.irk_present) {
        (*irks)++;
    }
    return 0;
}

// Bonded phones whose IRK is stored: the entries the resolving list of the controller is filled from.
static int count_irks(void)
{
    int irks = 0;
    ble_store_iterate(BLE_STORE_OBJ_TYPE_PEER_SEC, count_irk_cb, &irks);
    return irks;
}

// An identity address, not a private one the controller left unresolved.
static bool addr_is_identity(const ble_addr_t *a)
{
    return a->type == BLE_ADDR_PUBLIC || (a->val[5] & 0xC0) == 0xC0;
}

static int (*s_store_read)(int obj_type, const union ble_store_key *key, union ble_store_value *val);

// The controller asks for the key of a phone (LTK request) and the store has none: the phone gets an encryption
// failure and may drop its bond. Only this lookup reads OUR_SEC by an address; the iterations use BLE_ADDR_ANY.
static int store_read(int obj_type, const union ble_store_key *key, union ble_store_value *val)
{
    int rc = s_store_read(obj_type, key, val);
    if (rc == BLE_HS_ENOENT && obj_type == BLE_STORE_OBJ_TYPE_OUR_SEC &&
        ble_addr_cmp(&key->sec.peer_addr, BLE_ADDR_ANY) != 0) {
        char a[BLE_ADDR_LEN];
        addr_str(&key->sec.peer_addr, a);
        events_add_kept('W', "BT_KEY_MISSING", "%s type %d resolved %d irks %d bonds %d", a, key->sec.peer_addr.type,
                        addr_is_identity(&key->sec.peer_addr), count_irks(), (int)s_bonds);
    }
    return rc;
}

// ---- реклама и соединение ----

// The recovery window on a full box: the phone with the oldest last HELLO is forgotten and its link drops. A phone
// that never told the time (0) goes first. Called from the task of the stack. 0 if a place is free now.
static int drop_least_recent(void)
{
    ble_addr_t peers[BLE_MAX_BONDS];
    int n = 0, victim = -1;
    uint32_t oldest = UINT32_MAX;
    if (ble_store_util_bonded_peers(peers, &n, BLE_MAX_BONDS) != 0 || n == 0) {
        return BLE_HS_ENOMEM;
    }
    for (int i = 0; i < n; i++) {
        char a[BLE_ADDR_LEN], name[PHONE_NAME_MAX + 1];
        uint32_t seen = 0;
        addr_str(&peers[i], a);
        cfg_phone_get(a, name, sizeof(name), &seen);
        if (seen < oldest || victim < 0) {
            oldest = seen;
            victim = i;
        }
    }
    for (int k = 0; k < BLE_LINKS; k++) {
        struct ble_gap_conn_desc d;
        if (s_links[k].conn != BLE_HS_CONN_HANDLE_NONE && ble_gap_conn_find(s_links[k].conn, &d) == 0 &&
            ble_addr_cmp(&d.peer_id_addr, &peers[victim]) == 0) {
            ble_gap_terminate(s_links[k].conn, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
    int rc = ble_store_util_delete_peer(&peers[victim]);
    if (rc == 0) {
        char a[BLE_ADDR_LEN];
        addr_str(&peers[victim], a);
        cfg_phone_erase(a);
        events_add_kept('W', "BT_DROP", "%s", a);
    }
    count_bonds();
    return rc;
}

static int gap_event(struct ble_gap_event *ev, void *arg);

// BLE-1: в рекламном пакете — UUID сервиса и байт состояния, имя — в ответе на сканирование.
// Данные можно менять и на ходу, не останавливая рекламу.
static uint8_t adv_flags(void)
{
    return (pairing_allowed() ? ADV_OPEN : 0) | (full() ? ADV_FULL : 0) | (s_bonds > 0 ? ADV_PHONES : 0) |
           (cfg_assembly() ? ADV_ASSEMBLY : 0);
}

static int set_adv_data(void)
{
    uint8_t flags = adv_flags();
    struct ble_hs_adv_fields f = {0};
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.uuids128 = &s_uuid_svc;
    f.num_uuids128 = 1;
    f.uuids128_is_complete = 1;
    s_mfg[3] = flags;
    // s_name is "NonGPS-XXXX".
    if (strlen(s_name) >= ADV_ID_LEN) {
        memcpy(s_mfg + 4, s_name + strlen(s_name) - ADV_ID_LEN, ADV_ID_LEN);
    }
    f.mfg_data = s_mfg;
    f.mfg_data_len = sizeof(s_mfg);
    int rc = ble_gap_adv_set_fields(&f);
    if (rc == 0) {
        s_adv_flags = flags;
    }
    return rc;
}

// The stack stops advertising when a phone connects: start it again while there is room for one more.
static void advertise(void)
{
    if (s_stopping || links_used() >= BLE_LINKS || ble_gap_adv_active()) {
        return;
    }
    struct ble_hs_adv_fields r = {0};
    r.name = (const uint8_t *)s_name;
    r.name_len = strlen(s_name);
    r.name_is_complete = 1;
    struct ble_gap_adv_params p = {0};
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    p.itvl_min = BLE_GAP_ADV_ITVL_MS(100);
    p.itvl_max = BLE_GAP_ADV_ITVL_MS(150);
    int rc = set_adv_data();
    if (rc == 0) {
        rc = ble_gap_adv_rsp_set_fields(&r);
    }
    if (rc == 0) {
        rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    }
    if (rc == BLE_HS_ENOMEM) {
        // No free connection slot yet (a link is being set up); ble_poll() restarts advertising.
        ESP_LOGW(TAG, "advertising not started: no memory, retry");
    } else if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "реклама не запустилась: %d", rc);
    }
}

// Что блок просит у телефона после соединения. Сразу после соединения — ничего: телефон в это время
// сам включает шифрование для привязанного устройства, и встречные запросы блока с ним сталкиваются
// (связь с уже привязанным телефоном рвалась через 6 с). Поэтому:
//  - шифрование просим, только если телефон за полторы секунды не включил его сам;
//  - настройку связи (BLE-5: интервал 15–30 мс, длинные пакеты, 2M PHY) просим после того, как
//    шифрование включилось, по одной просьбе с паузами. Телефон вправе отказать.
// Зовётся из net_task под s_lock.
static void link_steps(link_t *l)
{
    uint16_t conn = l->conn;
    uint32_t now = now_ms();
    // The Android app sends nothing to a box it is not paired with, and pairs when the box asks (BLE-17); the app of the
    // assembly mode sends HELLO at once.
    if (cfg_assembly() && l->subscribed && !l->wrote && now - l->sub_ms >= ASSEMBLY_QUIET_MS) {
        l->want_pair = true;
    }
    if (cfg_assembly() && l->want_pair && !l->secure && !l->secreq_sent && !l->pairing && pairing_allowed()) {
        // The first normal pairing ends the mode (BLE-17); nothing else on an open link starts it, iOS in particular.
        l->secreq_sent = true;
        l->secreq_rc = ble_gap_security_initiate(conn);
        ESP_LOGI(TAG, "assembly: a normal app asks for the pairing (%d)", l->secreq_rc);
    }
    if (!l->secure && !cfg_assembly()) {
        if (!l->secreq_sent && !l->pairing && now - l->at_ms >= SECREQ_DELAY_MS &&
            (l->peer_bonded || pairing_allowed())) {
            l->secreq_sent = true;
            int rc = ble_gap_security_initiate(conn);
            l->secreq_rc = rc;
            ESP_LOGI(TAG, "телефон шифрование не включил — прошу сам (%d)", rc);
        }
        return;
    }
    static const uint16_t at_ms[] = {500, 1500, 2500};
    if (l->tune_step >= 3 || now - l->secure_ms < at_ms[l->tune_step]) {
        return;
    }
    struct ble_gap_conn_desc d;
    int rc = 0;
    switch (l->tune_step++) {
    case 0:
        // Интервал уже подходит (у Android и iOS обычно 30 мс) — не трогаем.
        if (ble_gap_conn_find(conn, &d) == 0 &&
            (d.conn_itvl < BLE_GAP_CONN_ITVL_MS(15) || d.conn_itvl > BLE_GAP_CONN_ITVL_MS(30) ||
             d.conn_latency != 0)) {
            struct ble_gap_upd_params p = {
                .itvl_min = BLE_GAP_CONN_ITVL_MS(15),
                .itvl_max = BLE_GAP_CONN_ITVL_MS(30),
                .latency = 0,
                .supervision_timeout = BLE_GAP_SUPERVISION_TIMEOUT_MS(4000),
            };
            rc = ble_gap_update_params(conn, &p);
            ESP_LOGI(TAG, "прошу интервал 15–30 мс (%d)", rc);
        }
        break;
    case 1:
        rc = ble_gap_set_data_len(conn, 251, 2120);
        ESP_LOGI(TAG, "прошу длинные пакеты (%d)", rc);
        break;
    default:
        rc = ble_gap_set_prefered_le_phy(conn, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
        ESP_LOGI(TAG, "прошу 2M PHY (%d)", rc);
        break;
    }
}

static int gap_event(struct ble_gap_event *ev, void *arg)
{
    struct ble_gap_conn_desc d;
    link_t *l;

    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status != 0) {
            advertise();
            return 0;
        }
        l = NULL;
        for (int i = 0; i < BLE_LINKS && !l; i++) {
            if (s_links[i].conn == BLE_HS_CONN_HANDLE_NONE) {
                l = &s_links[i];
            }
        }
        if (!l) {
            ble_gap_terminate(ev->connect.conn_handle, BLE_ERR_CONN_LIMIT);
            return 0;
        }
        link_clear(l);
        l->conn = ev->connect.conn_handle;
        l->at_s = now_s();
        l->at_ms = now_ms();
        if (cfg_assembly()) {
            // No encryption comes: the link is tuned and watched from the connection on.
            l->secure_ms = l->at_ms;
            l->last_rx_s = l->at_s;
        }
        gate();
        if (ble_gap_conn_find(ev->connect.conn_handle, &d) == 0) {
            bool bonded = is_bonded(&d.peer_id_addr);
            l->peer_bonded = bonded;
            // An identity address, not a private one the controller left unresolved.
            l->resolved = d.peer_id_addr.type == BLE_ADDR_PUBLIC || (d.peer_id_addr.val[5] & 0xC0) == 0xC0;
            ESP_LOGI(TAG, "подключился %02X:%02X:%02X:%02X:%02X:%02X, %s, интервал %d.%02d мс, links %d",
                     d.peer_id_addr.val[5], d.peer_id_addr.val[4], d.peer_id_addr.val[3],
                     d.peer_id_addr.val[2], d.peer_id_addr.val[1], d.peer_id_addr.val[0],
                     bonded ? "привязан" : pairing_allowed() ? "новый, окно сопряжения открыто"
                                                             : "новый, окно сопряжения закрыто",
                     d.conn_itvl * 125 / 100, d.conn_itvl * 125 % 100, links_used());
        }
        advertise();
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        l = link_find(ev->disconnect.conn.conn_handle);
        if (!l) {
            advertise();
            return 0;
        }
        ESP_LOGI(TAG, "отключился через %lu мс, причина %d (0x%X)%s",
                 (unsigned long)(now_ms() - l->at_ms), ev->disconnect.reason, ev->disconnect.reason,
                 l->secure ? "" : ", шифрование так и не включилось");
        if (l->pairing) {
            pair_failed(ev->disconnect.reason);
        }
        log_unsecure(l);
        link_clear(l);
        advertise();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        return 0;

    case BLE_GAP_EVENT_ENC_CHANGE: {
        l = link_find(ev->enc_change.conn_handle);
        if (!l) {
            return 0;
        }
        bool was_pairing = l->pairing;
        l->pairing = false;
        if (was_pairing) {
            l->last_rx_s = now_s();    // the idle time did not run while the code was typed
        }
        // Cleared after the keys were stored: the event follows the store write.
        l->admitted = false;
        if (ev->enc_change.status != 0) {
            if (was_pairing) {
                pair_failed(ev->enc_change.status);
                if (cfg_assembly()) {
                    // The link is open in the mode and secreq_sent blocks a second request: drop it, so the app
                    // reconnects and is asked again instead of staying on an unencrypted link it counts as paired.
                    ble_gap_terminate(ev->enc_change.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                }
            } else {
                l->enc_status = ev->enc_change.status;
                ESP_LOGW(TAG, "шифрование не включилось: %d", ev->enc_change.status);
            }
            return 0;
        }
        if (ble_gap_conn_find(ev->enc_change.conn_handle, &d) != 0) {
            return 0;
        }
        if (!d.sec_state.encrypted || !d.sec_state.authenticated) {
            // Сопряжение без кода не принимаем и привязку от него не оставляем.
            ESP_LOGW(TAG, "сопряжение без кода — отклонено");
            ble_store_util_delete_peer(&d.peer_id_addr);
            ble_gap_terminate(ev->enc_change.conn_handle, BLE_ERR_AUTH_FAIL);
            return 0;
        }
        s_fails = 0;
        l->secure_ms = now_ms();
        l->last_rx_s = now_s();
        l->secure = true;
        count_bonds();
        if (was_pairing) {
            char a[BLE_ADDR_LEN];
            addr_str(&d.peer_id_addr, a);
            if (cfg_assembly()) {
                // The first bond makes the box a normal one; links that are not encrypted lose their writes.
                cfg_assembly_end();
                net_assembly_paired(ev->enc_change.conn_handle, a);
                events_add('I', "ASSEMBLY_END", "%s", a);
            }
            // A phone that pairs again keeps its record and key: it may still hold the key as proven and would
            // refuse the box on ERR,NOKEY (#37). A phone that lost the key replaces it on this link (AUTH_SET).
            l->paired = true;
            events_add('I', "BT_PAIRED", "%s bonds %d", a, (int)s_bonds);
            if (recovery_open() || s_code_once) {
                window_close();
            }
        } else {
            ESP_LOGI(TAG, "связь зашифрована через %lu мс после соединения",
                     (unsigned long)(l->secure_ms - l->at_ms));
            if (recovery_open()) {
                // Подключился привязанный телефон: владелец рядом, восстанавливать нечего (например, три
                // перезагрузки от стартера). Окно закрывается, телефоны остаются.
                window_close();
                ESP_LOGI(TAG, "окно восстановления закрыто: подключился привязанный телефон");
            }
        }
        return 0;
    }

    case BLE_GAP_EVENT_SUBSCRIBE:
        l = link_find(ev->subscribe.conn_handle);
        if (l && ev->subscribe.attr_handle == s_tx_handle) {
            l->subscribed = ev->subscribe.cur_notify;
            l->sub_ms = now_ms();
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        l = link_find(ev->mtu.conn_handle);
        if (l) {
            l->mtu = ev->mtu.value;
        }
        ESP_LOGI(TAG, "MTU %d", ev->mtu.value);
        return 0;

    case BLE_GAP_EVENT_CONN_UPDATE:
        if (ble_gap_conn_find(ev->conn_update.conn_handle, &d) == 0) {
            ESP_LOGI(TAG, "интервал соединения %d.%02d мс", d.conn_itvl * 125 / 100,
                     d.conn_itvl * 125 % 100);
        }
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        // A paired phone pairs again (it deleted the bond). Outside a window the bond stays and the request is
        // ignored: a stranger who spoofs the address of a paired phone must not erase its bond (BLE-15). In a window the
        // old bond has to go before RETRY: NimBLE reads the store again and silently ignores the request while the
        // bond is there, so the phone would never pair.
        if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &d) == 0) {
            char a[BLE_ADDR_LEN];
            addr_str(&d.peer_id_addr, a);
            events_add_kept('W', "BT_REPAIR", "%s window %d", a, pairing_allowed());
        }
        if (!pairing_allowed()) {
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &d) == 0) {
            ble_store_util_delete_peer(&d.peer_id_addr);
            count_bonds();
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    case BLE_GAP_EVENT_PASSKEY_ACTION:
        // Блок «показывает» код, человек вводит его на телефоне: the code of the window.
        l = link_find(ev->passkey.conn_handle);
        if (ev->passkey.params.action != BLE_SM_IOACT_DISP || !pairing_allowed() || !l || !s_code[0]) {
            ble_gap_terminate(ev->passkey.conn_handle, BLE_ERR_AUTH_FAIL);
        } else if (full() && !l->peer_bonded && !recovery_open()) {
            // A new phone doesn't push out a paired one.
            events_add_kept('W', "BT_FULL", "%d", (int)s_bonds);
            ble_gap_terminate(ev->passkey.conn_handle, BLE_ERR_AUTH_FAIL);
        } else {
            taskENTER_CRITICAL(&s_code_lock);
            uint32_t passkey = (uint32_t)atoi(s_code);
            taskEXIT_CRITICAL(&s_code_lock);
            struct ble_sm_io io = {
                .action = BLE_SM_IOACT_DISP,
                .passkey = passkey,
            };
            l->pairing = true;
            // Also with a free place: another phone may take it before this one's keys are written.
            l->admitted = !l->peer_bonded && recovery_open();
            ble_sm_inject_io(ev->passkey.conn_handle, &io);
        }
        return 0;

    default:
        return 0;
    }
}

// ---- GATT ----

static int chr_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }
    link_t *l = link_find(conn);
    if (!l || !link_open(l)) {
        return BLE_ATT_ERR_INSUFFICIENT_AUTHEN;
    }
    l->last_rx_s = now_s();
    l->wrote = true;
    if (attr == s_rx_handle) {
        rx_item_t it;
        it.conn = conn;
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len >= sizeof(it.data) ||
            ble_hs_mbuf_to_flat(ctxt->om, it.data, sizeof(it.data) - 1, &len) != 0) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        it.data[len] = '\0';
        if (xQueueSend(s_rx, &it, 0) != pdTRUE) {
            return BLE_ATT_ERR_INSUFFICIENT_RES;    // a write with a response is refused, not acknowledged
        }
    } else if (attr == s_ota_handle && s_ota_cb) {
        uint8_t msg[BLE_RX_MAX];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len <= sizeof(msg) && ble_hs_mbuf_to_flat(ctxt->om, msg, sizeof(msg), &len) == 0) {
            s_ota_cb(conn, msg, len);
        }
    }
    return 0;
}

#define RX_FLAGS_OPEN (BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP)
#define OTA_FLAGS_OPEN BLE_GATT_CHR_F_WRITE_NO_RSP
#define PROTECT (BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN)

// Not const: stack_up() takes the protection off RX and OTA before the table is registered in the assembly mode.
static struct ble_gatt_chr_def s_chrs[] = {
    {
        .uuid = &s_uuid_tx.u,
        .access_cb = chr_access,
        .val_handle = &s_tx_handle,
        .flags = BLE_GATT_CHR_F_NOTIFY,
    },
    {
        .uuid = &s_uuid_rx.u,
        .access_cb = chr_access,
        .val_handle = &s_rx_handle,
        .flags = RX_FLAGS_OPEN | PROTECT,
    },
    {
        .uuid = &s_uuid_ota.u,
        .access_cb = chr_access,
        .val_handle = &s_ota_handle,
        .flags = OTA_FLAGS_OPEN | PROTECT,
    },
    {0},
};

static const struct ble_gatt_svc_def s_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_svc.u,
        .characteristics = s_chrs,
    },
    {0},
};

// ---- стек ----

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "стек сброшен, причина %d", reason);
}

static void on_sync(void)
{
    // The stack restores the bonds and the IRKs before this callback: advertising must not be on yet.
    bool adv_early = ble_gap_adv_active();
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) {
        rc = ble_hs_id_infer_auto(0, &s_addr_type);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "нет адреса: %d", rc);
        return;
    }
    count_bonds();
    events_add('I', "BT_BOOT", "bonds %d irks %d adv early %d", (int)s_bonds, count_irks(), adv_early);
    // Once, at the first start of the stack after a power-on.
    if (s_reset) {
        s_reset = false;
        // A box without phones has nothing to recover: it keeps the power-on window (BLE-12) below.
        if (s_bonds > 0) {
            s_power_window = false;
            ble_pair_open(BLE_PAIR_WINDOW, BLE_DEFAULT_CODE);
            s_recovery = true;
            ESP_LOGW(TAG, "recovery window: a new phone is added, the old %d stay", (int)s_bonds);
        }
    }
    if (s_power_window) {
        s_power_window = false;
        // A box with phones adds a new one only by BT_PAIR from a paired phone.
        if (s_bonds == 0) {
            ble_pair_open(BLE_PAIR_WINDOW, NULL);
        }
    }
    advertise();
    ESP_LOGI(TAG, "реклама %s, привязано телефонов: %d", s_name, (int)s_bonds);
}

static void host_task(void *arg)
{
    nimble_port_run();      // возвращается после nimble_port_stop()
    nimble_port_freertos_deinit();
}

static esp_err_t stack_up(void)
{
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        return err;
    }
    s_chrs[1].flags = RX_FLAGS_OPEN | (s_open_table ? 0 : PROTECT);
    s_chrs[2].flags = OTA_FLAGS_OPEN | (s_open_table ? 0 : PROTECT);
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = on_store_status;
    // BLE-9: сопряжение с запоминанием, только LE Secure Connections, код вводится на телефоне.
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_sc_only = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    gate();

    ble_svc_gap_init();
    ble_svc_gatt_init();
    int rc = ble_gatts_count_cfg(s_svcs);
    if (rc == 0) {
        rc = ble_gatts_add_svcs(s_svcs);
    }
    if (rc == 0) {
        rc = ble_svc_gap_device_name_set(s_name);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "сервис не зарегистрирован: %d", rc);
        nimble_port_deinit();
        return ESP_FAIL;
    }
    ble_store_config_init();
    s_store_read = ble_hs_cfg.store_read_cb;
    ble_hs_cfg.store_read_cb = store_read;
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

esp_err_t ble_start(const char *name, bool pair_window, bool reset)
{
    strlcpy(s_name, name, sizeof(s_name));
    for (int i = 0; i < BLE_LINKS; i++) {
        link_clear(&s_links[i]);
    }
    s_lock = xSemaphoreCreateMutex();
    s_rx = xQueueCreate(RX_QUEUE, sizeof(rx_item_t));
    if (!s_lock || !s_rx) {
        return ESP_ERR_NO_MEM;
    }
    s_power_window = pair_window;
    s_reset = reset;
    s_open_table = cfg_assembly();
    esp_err_t err = stack_up();
    s_up = err == ESP_OK;
    return err;
}

void ble_set_enabled(bool on)
{
    if (!s_lock) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (on && !s_up) {
        esp_err_t err = stack_up();
        s_up = err == ESP_OK;
        if (!s_up) {
            ESP_LOGE(TAG, "Bluetooth не включился: %s", esp_err_to_name(err));
        }
    } else if (!on && s_up) {
        // Останавливает рекламу, рвёт соединение и выключает контроллер.
        s_stopping = true;
        int rc = nimble_port_stop();
        if (rc == 0) {
            nimble_port_deinit();
            s_up = false;
        } else {
            ESP_LOGE(TAG, "Bluetooth не выключился: %d", rc);
        }
        for (int i = 0; i < BLE_LINKS; i++) {
            link_clear(&s_links[i]);
        }
        s_stopping = false;
    }
    xSemaphoreGive(s_lock);
}

void ble_get_state(ble_state_t *out)
{
    out->up = s_up;
    out->advertising = s_up && ble_gap_adv_active();
    out->connected = false;
    out->secure = false;
    for (int i = 0; i < BLE_LINKS; i++) {
        out->connected |= s_links[i].conn != BLE_HS_CONN_HANDLE_NONE;
        out->secure |= s_links[i].conn != BLE_HS_CONN_HANDLE_NONE && link_open(&s_links[i]);
    }
    out->pairing = pairing_allowed();
    out->bonds = s_bonds;
}

bool ble_link_up(uint16_t conn)
{
    link_t *l = link_find(conn);
    return l && link_open(l);
}

int ble_link_mtu(uint16_t conn)
{
    link_t *l = link_find(conn);
    return l ? l->mtu - 3 : 0;
}

bool ble_link_addr(uint16_t conn, char addr[BLE_ADDR_LEN])
{
    struct ble_gap_conn_desc d;
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return false;
    }
    bool ok = s_up && link_find(conn) && ble_gap_conn_find(conn, &d) == 0;
    if (ok) {
        addr_str(&d.peer_id_addr, addr);
    }
    xSemaphoreGive(s_lock);
    return ok;
}

void ble_link_want_pairing(uint16_t conn)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return;
    }
    link_t *l = s_up ? link_find(conn) : NULL;
    if (l) {
        l->want_pair = true;
    }
    xSemaphoreGive(s_lock);
}

bool ble_link_paired(uint16_t conn)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return false;
    }
    link_t *l = s_up ? link_find(conn) : NULL;
    bool paired = l && l->paired;
    xSemaphoreGive(s_lock);
    return paired;
}

static int chunks(int len, int max)
{
    return (len + max - 1) / max;
}

int ble_send(uint16_t to, const char *data, int len)
{
    if (!s_lock || xSemaphoreTake(s_lock, 0) != pdTRUE) {
        return 0;
    }
    int sent = -1;
    int need = 0;
    for (int i = 0; s_up && i < BLE_LINKS; i++) {
        link_t *l = &s_links[i];
        if (link_open(l) && l->subscribed && (to == BLE_TO_ALL || to == l->conn)) {
            // A notification may take two buffers of the stack.
            need += 2 * chunks(len, l->mtu - 3);
        }
    }
    if (need > 0) {
        sent = 0;
    }
    // BLE-3: поток байт. Строка, которая влезает в уведомление, не делится. A line goes to all links or to none:
    // a link the stack fails in the middle gets a cut line, the phone drops it by its checksum.
    if (need > 0 && os_msys_num_free() >= MSYS_RESERVE + need) {
        for (int i = 0; i < BLE_LINKS; i++) {
            link_t *l = &s_links[i];
            if (!link_open(l) || !l->subscribed || (to != BLE_TO_ALL && to != l->conn)) {
                continue;
            }
            int max = l->mtu - 3;
            for (int off = 0; off < len; off += max) {
                int n = len - off < max ? len - off : max;
                struct os_mbuf *om = ble_hs_mbuf_from_flat(data + off, n);
                // Буфер функция освобождает сама, в том числе при ошибке.
                if (!om || ble_gatts_notify_custom(l->conn, s_tx_handle, om) != 0) {
                    break;
                }
            }
        }
        sent = len;
    }
    xSemaphoreGive(s_lock);
    return sent;
}

bool ble_recv(char *buf, size_t size, uint16_t *from)
{
    rx_item_t it;
    if (!s_rx || xQueueReceive(s_rx, &it, 0) != pdTRUE) {
        return false;
    }
    strlcpy(buf, it.data, size);
    *from = it.conn;
    return true;
}

void ble_poll(void)
{
    if (!s_lock) {
        return;
    }
    gate();
    uint32_t now = now_s();
    if (now >= s_window_until && s_code[0]) {
        taskENTER_CRITICAL(&s_code_lock);
        s_code[0] = '\0';    // the code of a closed window doesn't work any more
        taskEXIT_CRITICAL(&s_code_lock);
    }
    if (xSemaphoreTake(s_lock, 0) != pdTRUE) {
        return;
    }
    if (s_up) {
        // Окно сопряжения открылось или закрылось, the box got full or has room again — поправить рекламу.
        if (adv_flags() != s_adv_flags) {
            set_adv_data();
        }
        // Повтор рекламы после неудачного запуска: только когда стек синхронизировался (до on_sync адреса ещё
        // нет и запуск всегда падает) и не чаще раза в секунду, чтобы ошибка не сыпалась в лог на каждом проходе.
        static uint32_t adv_retry_at;
        if (ble_hs_synced() && now != adv_retry_at) {
            adv_retry_at = now;
            advertise();    // no-op while advertising or full
        }
        for (int i = 0; i < BLE_LINKS; i++) {
            link_t *l = &s_links[i];
            if (l->conn == BLE_HS_CONN_HANDLE_NONE) {
                continue;
            }
            link_steps(l);
            // Чужой, который подключился и молчит, не должен занимать соединение вечно.
            int deadline = pairing_allowed() ? SECURE_DEADLINE_S : UNPAIRED_DEADLINE_S;
            // Signed: the host task sets at_s on connect without s_lock, possibly after `now` was read.
            if (!link_open(l) && !l->pairing && (int32_t)(now - l->at_s) >= deadline) {
                ESP_LOGW(TAG, "проверка не пройдена за %d с — отключаю", deadline);
                log_unsecure(l);
                ble_gap_terminate(l->conn, BLE_ERR_REM_USER_CONN_TERM);
                l->at_s = now;
            } else if (link_open(l) && !l->pairing && (int32_t)(now - l->last_rx_s) >= IDLE_DEADLINE_S) {
                // A phone whose GATT client died while the link stayed up holds a slot, and two of them hide the box.
                // The difference is signed: the host task writes last_rx_s without s_lock and can make it newer
                // than `now` (a write to RX or OTA, or ENC_CHANGE, right after now_s()); an unsigned difference
                // would wrap and drop a live link.
                ESP_LOGW(TAG, "связь молчит %d с — отключаю", IDLE_DEADLINE_S);
                events_add_kept('W', "BT_IDLE", "%d s", IDLE_DEADLINE_S);
                ble_gap_terminate(l->conn, BLE_ERR_REM_USER_CONN_TERM);
                l->last_rx_s = now;
            }
        }
    }
    xSemaphoreGive(s_lock);
}

void ble_set_ota_cb(void (*cb)(uint16_t conn, const uint8_t *msg, size_t len))
{
    s_ota_cb = cb;
}

void ble_pair_open(int seconds, const char *code)
{
    taskENTER_CRITICAL(&s_code_lock);
    strlcpy(s_code, code ? code : BLE_DEFAULT_CODE, sizeof(s_code));
    s_code_once = code != NULL;
    s_window_until = now_s() + seconds;
    taskEXIT_CRITICAL(&s_code_lock);
    s_recovery = false;     // BT_PAIR с привязанного телефона — обычное окно, старые телефоны остаются
    gate();
    events_add('I', "BT_PAIR_OPEN", "%d s%s", seconds, code ? " code" : "");
}

int ble_bonded(char addrs[][BLE_ADDR_LEN], int max)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return -1;
    }
    ble_addr_t peers[BLE_MAX_BONDS];
    int n = -1;
    if (s_up && ble_store_util_bonded_peers(peers, &n, BLE_MAX_BONDS) != 0) {
        n = -1;
    }
    for (int i = 0; i < n && i < max; i++) {
        addr_str(&peers[i], addrs[i]);
    }
    xSemaphoreGive(s_lock);
    return n < max ? n : max;
}

int ble_forget_one(const char *addr, uint16_t keep)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return -1;
    }
    int rc = -1;
    ble_addr_t peers[BLE_MAX_BONDS];
    int n = 0;
    if (s_up && ble_store_util_bonded_peers(peers, &n, BLE_MAX_BONDS) == 0) {
        rc = 1;
        for (int i = 0; i < n && rc == 1; i++) {
            char a[BLE_ADDR_LEN];
            addr_str(&peers[i], a);
            if (strcasecmp(a, addr) != 0) {
                continue;
            }
            // Its link goes too: a phone the box has forgotten gets no data.
            for (int k = 0; k < BLE_LINKS; k++) {
                struct ble_gap_conn_desc d;
                if (s_links[k].conn != BLE_HS_CONN_HANDLE_NONE && s_links[k].conn != keep &&
                    ble_gap_conn_find(s_links[k].conn, &d) == 0 &&
                    ble_addr_cmp(&d.peer_id_addr, &peers[i]) == 0) {
                    ble_gap_terminate(s_links[k].conn, BLE_ERR_REM_USER_CONN_TERM);
                }
            }
            rc = ble_store_util_delete_peer(&peers[i]) == 0 ? 0 : -1;
            if (rc == 0) {
                cfg_phone_erase(a);
            }
        }
        count_bonds();
    }
    xSemaphoreGive(s_lock);
    return rc;
}

void ble_drop(uint16_t conn)
{
    if (!s_lock || xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        return;
    }
    if (s_up && link_find(conn)) {
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    }
    xSemaphoreGive(s_lock);
}
