#include <stdio.h>
#include <string.h>

#include "btstack.h"
#include "ble/gatt-service/hids_client.h"
#include "ble/le_device_db_tlv.h"
#include "btstack_tlv.h"
#include "pico/async_context_poll.h"
#include "pico/btstack_hci_transport_cyw43.h"
#include "pico/btstack_run_loop_async_context.h"
#include "pico/cyw43_driver.h"
#include "pico/rand.h"
#include "pico/stdlib.h"
#ifdef XBOX_BLE_RUNTIME
#include "pico/multicore.h"
#include "pico/critical_section.h"
#include "xbox_ble_rp2350.h"
/* Do not print from core 1 or contend with the control loop's USB stdio. */
#define BLE_PRINT(...) ((void)0)
#define BLE_LINE(...) ((void)0)
#else
#define BLE_PRINT(...) printf(__VA_ARGS__)
#define BLE_LINE(...) puts(__VA_ARGS__)
#endif

static async_context_poll_t context;
static btstack_packet_callback_registration_t hci_events;
static btstack_packet_callback_registration_t security_events;
static btstack_timer_source_t scan_timer;
static btstack_timer_source_t connect_timer;
static uint8_t hci_state;
static uint8_t hid_descriptors[1024];
#ifndef XBOX_BLE_RUNTIME
static unsigned advertising_reports;
static unsigned xbox_reports;
static unsigned input_reports;
static unsigned input_changes;
static uint8_t last_report[64];
static uint16_t last_report_length;
#endif
static hci_con_handle_t connection = HCI_CON_HANDLE_INVALID;
static bool driver_ready;
static bool scanning;
static bool find_xbox;
static bool connecting;
#ifdef XBOX_BLE_RUNTIME
static critical_section_t mailbox_lock;
static xbox_sample mailbox;
static bool pair_requested;
/* The SDK's separate SCRATCH_X stack bank holds only 4 KiB. */
static _Alignas(8) uint32_t bluetooth_stack[2048];

static void publish_link(bool connected) {
    critical_section_enter_blocking(&mailbox_lock);
    ++mailbox.link_generation;
    mailbox.connected = connected;
    if (!connected) mailbox.link_timeout_ms = 0;
    mailbox.have_report = false;
    mailbox.pressed = 0;
    mailbox.input = (xbox_input){0};
    critical_section_exit(&mailbox_lock);
}

static unsigned link_updates;

/* A steadily held stick sends no reports, so a lost pad shows only as a lost link. BTstack connects with a supervision timeout of
   720 ms, but the pad may ask for a longer one: accept its request (as before) and then shorten the timeout again. If that fails,
   xbox_input_live falls back to the report timeout. */
static void link_parameters(uint16_t interval, uint16_t latency, uint16_t timeout) { /* units 1.25 ms, events, 10 ms */
    critical_section_enter_blocking(&mailbox_lock);
    mailbox.link_timeout_ms = 10u * timeout;
    critical_section_exit(&mailbox_lock);
    const uint16_t wanted = XBOX_LINK_TRUST_MS / 10;
    if (timeout <= wanted || link_updates >= 3) return;
    ++link_updates;
    /* the specification requires timeout > 2 x (1 + latency) x interval; leave twice that */
    const uint32_t most = (uint32_t)wanted * 8u / (4u * interval);
    if (latency + 1u > most) latency = most > 1u ? (uint16_t)(most - 1u) : 0u;
    gap_update_connection_parameters(connection, interval, interval, latency, wanted);
}

static void publish_report(const uint8_t *data, uint16_t length) {
    xbox_input input;
    if (!xbox_decode(data, length, &input)) return;
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    critical_section_enter_blocking(&mailbox_lock);
    if (mailbox.connected) {
        if (mailbox.have_report) mailbox.pressed |= input.buttons & (uint16_t)~mailbox.input.buttons;
        mailbox.input = input;
        mailbox.report_ms = now;
        mailbox.have_report = true;
    }
    critical_section_exit(&mailbox_lock);
}
#endif

// The diagnostic has one peer slot, stored in RAM until the next reset.
static struct {
    uint32_t tag;
    uint32_t size;
    uint8_t value[128];
} peer_record;

static int get_peer(void *context, uint32_t tag, uint8_t *buffer, uint32_t size) {
    (void)context;
    if (tag != peer_record.tag) return 0;
    if (!buffer) return (int)peer_record.size;
    if (size > peer_record.size) size = peer_record.size;
    memcpy(buffer, peer_record.value, size);
    return (int)size;
}

static int store_peer(void *context, uint32_t tag, const uint8_t *value, uint32_t size) {
    (void)context;
    if (size > sizeof(peer_record.value)) return 1;
    peer_record.tag = tag;
    peer_record.size = size;
    memcpy(peer_record.value, value, size);
    return 0;
}

static void delete_peer(void *context, uint32_t tag) {
    (void)context;
    if (tag == peer_record.tag) memset(&peer_record, 0, sizeof(peer_record));
}

static const btstack_tlv_t ram_db = {get_peer, store_peer, delete_peer};

static void connection_timeout(btstack_timer_source_t *timer) {
    (void)timer;
    BLE_LINE("XBOX TIMEOUT");
    if (connecting) gap_connect_cancel();
    else if (connection != HCI_CON_HANDLE_INVALID) gap_disconnect(connection);
}

static void connect_xbox(const uint8_t *packet) {
    bd_addr_t address;
    gap_event_advertising_report_get_address(packet, address);
    gap_stop_scan();
    btstack_run_loop_remove_timer(&scan_timer);
    scanning = false;
    find_xbox = false;
    uint8_t status = gap_connect(address, gap_event_advertising_report_get_address_type(packet));
    if (status != ERROR_CODE_SUCCESS) { BLE_PRINT("XBOX CONNECT ERROR status=0x%02x\n", status); return; }
    connecting = true;
#ifndef XBOX_BLE_RUNTIME
    input_reports = 0;
    input_changes = 0;
    last_report_length = 0;
#endif
    BLE_LINE("XBOX CONNECTING");
    btstack_run_loop_set_timer_handler(&connect_timer, connection_timeout);
    btstack_run_loop_set_timer(&connect_timer, 25000);
    btstack_run_loop_add_timer(&connect_timer);
}

static void advertising_report(const uint8_t *packet) {
#ifndef XBOX_BLE_RUNTIME
    ++advertising_reports;
#endif
    const uint8_t *data = gap_event_advertising_report_get_data(packet);
    const uint8_t data_length = gap_event_advertising_report_get_data_length(packet);
    ad_context_t field;
    for (ad_iterator_init(&field, data_length, data); ad_iterator_has_more(&field); ad_iterator_next(&field)) {
        const uint8_t type = ad_iterator_get_data_type(&field);
        const uint8_t length = ad_iterator_get_data_len(&field);
        const char *name = (const char *)ad_iterator_get_data(&field);
        if ((type == BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME || type == BLUETOOTH_DATA_TYPE_SHORTENED_LOCAL_NAME) &&
            length >= 4 && memcmp(name, "Xbox", 4) == 0) {
#ifndef XBOX_BLE_RUNTIME
            if (++xbox_reports == 1) BLE_PRINT("SCAN XBOX rssi=%d\n", (int8_t)gap_event_advertising_report_get_rssi(packet));
#endif
            if (find_xbox) connect_xbox(packet);
            break;
        }
    }
}

static void handle_hci_event(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void)channel;
    (void)size;
    if (type != HCI_EVENT_PACKET) return;
    switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
        hci_state = btstack_event_state_get_state(packet);
        if (hci_state == HCI_STATE_WORKING) BLE_LINE("RM2 HCI READY");
        break;
    case GAP_EVENT_ADVERTISING_REPORT:
        if (scanning) advertising_report(packet);
        break;
    case HCI_EVENT_META_GAP:
        if (!connecting || hci_event_gap_meta_get_subevent_code(packet) != GAP_SUBEVENT_LE_CONNECTION_COMPLETE) break;
        connecting = false;
        if (gap_subevent_le_connection_complete_get_status(packet) != ERROR_CODE_SUCCESS) {
            btstack_run_loop_remove_timer(&connect_timer);
            BLE_PRINT("XBOX LINK ERROR status=0x%02x\n", gap_subevent_le_connection_complete_get_status(packet));
            break;
        }
        connection = gap_subevent_le_connection_complete_get_connection_handle(packet);
        BLE_LINE("XBOX LINK UP");
#ifdef XBOX_BLE_RUNTIME
        link_updates = 0;
        link_parameters(gap_subevent_le_connection_complete_get_conn_interval(packet), gap_subevent_le_connection_complete_get_conn_latency(packet),
                        gap_subevent_le_connection_complete_get_supervision_timeout(packet));
#endif
        sm_request_pairing(connection);
        break;
#ifdef XBOX_BLE_RUNTIME
    case HCI_EVENT_LE_META:
        if (hci_event_le_meta_get_subevent_code(packet) != HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE ||
            hci_subevent_le_connection_update_complete_get_connection_handle(packet) != connection ||
            hci_subevent_le_connection_update_complete_get_status(packet) != ERROR_CODE_SUCCESS) break;
        link_parameters(hci_subevent_le_connection_update_complete_get_conn_interval(packet),
                        hci_subevent_le_connection_update_complete_get_conn_latency(packet),
                        hci_subevent_le_connection_update_complete_get_supervision_timeout(packet));
        break;
#endif
    case HCI_EVENT_DISCONNECTION_COMPLETE:
        if (hci_event_disconnection_complete_get_connection_handle(packet) != connection) break;
        btstack_run_loop_remove_timer(&connect_timer);
        connection = HCI_CON_HANDLE_INVALID;
#ifdef XBOX_BLE_RUNTIME
        publish_link(false);
#endif
        BLE_PRINT("XBOX DISCONNECTED reports=%u changes=%u\n", input_reports, input_changes);
        break;
    }
}

static void handle_hid_event(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void)channel;
    (void)size;
    // BTstack delivers input notifications with the meta event as the packet type.
    if (type != HCI_EVENT_PACKET && type != HCI_EVENT_GATTSERVICE_META) return;
    if (hci_event_packet_get_type(packet) != HCI_EVENT_GATTSERVICE_META) return;
    switch (hci_event_gattservice_meta_get_subevent_code(packet)) {
    case GATTSERVICE_SUBEVENT_HID_SERVICE_CONNECTED: {
        uint8_t status = gattservice_subevent_hid_service_connected_get_status(packet);
        if (status == ERROR_CODE_SUCCESS) {
            btstack_run_loop_remove_timer(&connect_timer);
#ifdef XBOX_BLE_RUNTIME
            publish_link(true);
#endif
            BLE_LINE("XBOX HID READY");
        } else {
            BLE_PRINT("XBOX HID ERROR status=0x%02x\n", status);
            gap_disconnect(connection);
        }
        break;
    }
    case GATTSERVICE_SUBEVENT_HID_REPORT: {
        const uint8_t *data = gattservice_subevent_hid_report_get_report(packet);
        uint16_t length = gattservice_subevent_hid_report_get_report_len(packet);
#ifdef XBOX_BLE_RUNTIME
        publish_report(data, length);
#else
        if (length > sizeof(last_report)) length = sizeof(last_report);
        ++input_reports;
        if (length == last_report_length && memcmp(last_report, data, length) == 0) break;
        last_report_length = length;
        memcpy(last_report, data, length);
        if (++input_changes > 16) break;
        printf("XBOX INPUT reports=%u bytes=", input_reports);
        for (uint16_t i = 0; i < length; ++i) printf("%02x", data[i]);
        putchar('\n');
#endif
        break;
    }
    }
}

static void handle_security_event(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void)channel;
    (void)size;
    if (type != HCI_EVENT_PACKET || connection == HCI_CON_HANDLE_INVALID) return;
    const uint8_t event = hci_event_packet_get_type(packet);
    if (event == SM_EVENT_JUST_WORKS_REQUEST) {
        sm_just_works_confirm(sm_event_just_works_request_get_handle(packet));
    } else if (event == SM_EVENT_PAIRING_COMPLETE || event == SM_EVENT_REENCRYPTION_COMPLETE) {
        uint8_t status = event == SM_EVENT_PAIRING_COMPLETE ? sm_event_pairing_complete_get_status(packet)
                                                           : sm_event_reencryption_complete_get_status(packet);
        if (status == ERROR_CODE_SUCCESS) {
            BLE_LINE("XBOX PAIRED");
            uint16_t hid_client_id;
            status = hids_client_connect(connection, handle_hid_event, HID_PROTOCOL_MODE_REPORT, &hid_client_id);
            if (status == ERROR_CODE_SUCCESS) return;
        }
        BLE_PRINT("XBOX SECURITY OR HID ERROR status=0x%02x\n", status);
        gap_disconnect(connection);
    }
}

static void stop_scan(btstack_timer_source_t *timer) {
    (void)timer;
    gap_stop_scan();
    scanning = false;
    find_xbox = false;
    BLE_PRINT("SCAN DONE reports=%u xbox_reports=%u\n", advertising_reports, xbox_reports);
}

static void start_scan(bool pair) {
    if (hci_state != HCI_STATE_WORKING) { BLE_LINE("ERROR RM2 HCI not ready"); return; }
    if (scanning || connecting || connection != HCI_CON_HANDLE_INVALID) { BLE_LINE("ERROR RM2 test already active"); return; }
#ifndef XBOX_BLE_RUNTIME
    advertising_reports = 0;
    xbox_reports = 0;
#endif
    scanning = true;
    find_xbox = pair;
    BLE_PRINT("SCAN START seconds=%u pair=%u\n", pair ? 20u : 10u, (unsigned)pair);
    gap_set_scan_parameters(1, 0x60, 0x60);
    gap_start_scan();
    btstack_run_loop_set_timer_handler(&scan_timer, stop_scan);
    btstack_run_loop_set_timer(&scan_timer, pair ? 20000 : 10000);
    btstack_run_loop_add_timer(&scan_timer);
}

static void init_radio(void) {
    driver_ready = async_context_poll_init_with_defaults(&context) && cyw43_driver_init(&context.core);
    if (driver_ready) {
        // Initialize the transport without the flash-backed pairing database.
        btstack_memory_init();
        btstack_run_loop_init(btstack_run_loop_async_context_get_instance(&context.core));
        hci_init(hci_transport_cyw43_instance(), NULL);
        le_device_db_tlv_configure(&ram_db, NULL);
        l2cap_init();
        sm_init();
        rng_128_t random_value;
        sm_key_t key;
        get_rand_128(&random_value);
        memcpy(key, &random_value, sizeof(key));
        sm_set_er(key);
        get_rand_128(&random_value);
        memcpy(key, &random_value, sizeof(key));
        sm_set_ir(key);
        sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
        sm_set_authentication_requirements(SM_AUTHREQ_BONDING | SM_AUTHREQ_SECURE_CONNECTION);
        gatt_client_init();
        hids_client_init(hid_descriptors, sizeof(hid_descriptors));
        hci_events.callback = handle_hci_event;
        hci_add_event_handler(&hci_events);
        security_events.callback = handle_security_event;
        sm_add_event_handler(&security_events);
        hci_power_control(HCI_POWER_ON);
    }
}

#ifdef XBOX_BLE_RUNTIME
static void bluetooth_core(void) {
    init_radio();
    while (true) {
        if (driver_ready) async_context_poll(&context.core);
        critical_section_enter_blocking(&mailbox_lock);
        mailbox.radio_ready = hci_state == HCI_STATE_WORKING;
        const bool request = pair_requested;
        pair_requested = false;
        mailbox.pairing = request || scanning || connecting || (connection != HCI_CON_HANDLE_INVALID && !mailbox.connected);
        critical_section_exit(&mailbox_lock);
        if (request) start_scan(true);
        sleep_ms(2);
    }
}

void xbox_ble_launch(void) {
    critical_section_init(&mailbox_lock);
    multicore_launch_core1_with_stack(bluetooth_core, bluetooth_stack, sizeof(bluetooth_stack));
}

bool xbox_ble_request_pair(void) {
    critical_section_enter_blocking(&mailbox_lock);
    const bool can_pair = mailbox.radio_ready && !mailbox.pairing && !mailbox.connected;
    if (can_pair) mailbox.pairing = pair_requested = true;
    critical_section_exit(&mailbox_lock);
    return can_pair;
}

xbox_sample xbox_ble_snapshot(bool consume_edges) {
    critical_section_enter_blocking(&mailbox_lock);
    const xbox_sample sample = mailbox;
    if (consume_edges) mailbox.pressed = 0;
    critical_section_exit(&mailbox_lock);
    return sample;
}
#else
int main(void) {
    stdio_init_all();
    init_radio();
    while (true) {
        switch (getchar_timeout_us(0)) {
        case '?':
            printf("RM2 STATUS driver=%u hci=%u ready=%u scanning=%u reports=%u changes=%u\n", (unsigned)driver_ready,
                   (unsigned)hci_state, (unsigned)(hci_state == HCI_STATE_WORKING), (unsigned)scanning, input_reports, input_changes);
            break;
        case 's': start_scan(false); break;
        case 'p': start_scan(true); break;
        case 'x': if (connection != HCI_CON_HANDLE_INVALID) gap_disconnect(connection); break;
        }
        if (driver_ready) async_context_poll(&context.core);
        sleep_ms(2);
    }
}
#endif
