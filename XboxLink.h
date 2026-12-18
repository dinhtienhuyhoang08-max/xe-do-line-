#pragma once
// Bluepad32 4.1.0 on the original ESP32. Include after Bluepad32.h.
// A held axis can be silent while the radio is exchanging link packets.
// Only use that behavior after a short radio loss timeout is confirmed.
// All BTstack API calls and HCI parsing run in the Bluetooth task.
#include <atomic>
#include <cstring>
#include "Config.h"

class XboxLink {
    static constexpr unsigned noSession=0;
    // Arduino task owns the scheduling fields. BTstack owns the queued
    // arguments until it clears pending. No device pointer crosses tasks.
    unsigned session=1, requestedSession=0;
    uint32_t requestedAt=0, lastSchedule=0;
    bool first=true;
    bd_addr_t address={};
    btstack_context_callback_registration_t work={};
    std::atomic<bool> pending{false};
    std::atomic<unsigned> verified{0}, lost{0};
    std::atomic<uint32_t> checkedAt{0};

    // Bluetooth task only
    unsigned active=0, tries=0;
    uint32_t triedAt=0;
    uint16_t handle=HCI_CON_HANDLE_INVALID;
    bool ble=false, installed=false, readBack=false;
    btstack_packet_callback_registration_t events={};

    void confirm(uint32_t us) {
        verified.store(us && us<=cfg::RADIO_LOSS_MS*1000u ? active : noSession);
    }
    void onEvent(const uint8_t* packet, uint16_t n) {
        if (handle==HCI_CON_HANDLE_INVALID || n<2) return;
        switch (packet[0]) {
            case HCI_EVENT_DISCONNECTION_COMPLETE:
                if (n>=6 && !hci_event_disconnection_complete_get_status(packet) &&
                    hci_event_disconnection_complete_get_connection_handle(packet)==handle) {
                    verified.store(noSession); lost.store(active);
                    handle=HCI_CON_HANDLE_INVALID;
                }
                break;
            case HCI_EVENT_LE_META:
                if (ble && n>=12 && hci_event_le_meta_get_subevent_code(packet)==HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE &&
                    hci_subevent_le_connection_update_complete_get_connection_handle(packet)==handle &&
                    !hci_subevent_le_connection_update_complete_get_status(packet))
                    confirm(10000u*hci_subevent_le_connection_update_complete_get_supervision_timeout(packet));
                break;
            case HCI_EVENT_COMMAND_COMPLETE: {
                if (ble || n<8) return;
                const auto opcode=hci_event_command_complete_get_command_opcode(packet);
                const auto* result=hci_event_command_complete_get_return_parameters(packet);
                if (result[0] || little_endian_read_16(result,1)!=handle) return;
                if (opcode==HCI_OPCODE_HCI_WRITE_LINK_SUPERVISION_TIMEOUT) {
                    verified.store(noSession);
                    readBack=true; // sending a command never proves the timeout
                } else if (opcode==HCI_OPCODE_HCI_READ_LINK_SUPERVISION_TIMEOUT && n>=10)
                    confirm(625u*little_endian_read_16(result,3));
                break;
            }
            case HCI_EVENT_LINK_SUPERVISION_TIMEOUT_CHANGED:
                if (!ble && n>=6 && hci_event_link_supervision_timeout_changed_get_handle(packet)==handle)
                    confirm(625u*hci_event_link_supervision_timeout_changed_get_link_supervision_timeout(packet));
                break;
        }
    }
    static void event(uint8_t type,uint16_t,uint8_t* packet,uint16_t n) {
        if (type==HCI_EVENT_PACKET) instance().onEvent(packet,n);
    }
    void audit() {
        if (active!=requestedSession) {
            active=requestedSession;
            verified.store(noSession);
            handle=HCI_CON_HANDLE_INVALID;
            tries=0; readBack=false;
        }
        if (lost.load()==active) return;
        auto* d=uni_hid_device_get_instance_for_address(address);
        if (!d || !d->conn.connected || d->conn.state!=UNI_BT_CONN_STATE_DEVICE_READY ||
            d->controller_type!=k_eControllerType_XBoxOneController ||
            d->conn.handle==HCI_CON_HANDLE_INVALID) {
            if (verified.load()==active) lost.store(active);
            verified.store(noSession);
            return;
        }
        if (handle!=HCI_CON_HANDLE_INVALID && handle!=d->conn.handle) {
            verified.store(noSession); lost.store(active); return;
        }
        handle=d->conn.handle;
        ble=d->conn.protocol==UNI_BT_CONN_PROTOCOL_BLE;
        if (!installed) {
            events.callback=event;
            hci_add_event_handler(&events);
            installed=true;
        }
        checkedAt.store(requestedAt);
        if (verified.load()==active) return;
        if (!ble && readBack) {
            if (hci_can_send_command_packet_now() &&
                !hci_send_cmd(&hci_read_link_supervision_timeout,handle)) readBack=false;
            return;
        }
        if (tries>=3 || (tries && requestedAt-triedAt<1000)) return;
        if (ble) {
            // Preserve the working interval whenever possible. Units are
            // 1.25 ms for interval and 10 ms for supervision timeout.
            uint16_t interval=gap_le_connection_interval(handle);
            if (interval<6 || interval>32) interval=12;
            gap_update_connection_parameters(handle,interval,interval,0,cfg::RADIO_LOSS_MS/10);
        } else {
            if (!hci_can_send_command_packet_now()) return;
            if (gap_get_role(handle)==HCI_ROLE_MASTER)
                hci_send_cmd(&hci_write_link_supervision_timeout,handle,cfg::RADIO_LOSS_MS*1000u/625u);
            else
                hci_send_cmd(&hci_read_link_supervision_timeout,handle);
        }
        ++tries; triedAt=requestedAt;
    }
    static void dispatch(void* ctx) {
        auto& link=*static_cast<XboxLink*>(ctx);
        link.audit();
        link.pending.store(false);
    }
    XboxLink() { work.callback=dispatch; work.context=this; }
public:
    static XboxLink& instance() { static XboxLink link; return link; }
    void reset() {
        if (!++session) ++session;
        first=true;
    }
    bool disconnected() const { return lost.load()==session; }
    bool check(const ControllerProperties& pad,uint32_t now) {
        if (!cfg::SUPERVISED_HOLD || pad.type!=k_eControllerType_XBoxOneController || disconnected()) return false;
        if ((first || now-lastSchedule>=60) && !pending.load()) {
            first=false;
            requestedSession=session;
            lastSchedule=requestedAt=now;
            std::memcpy(address,pad.btaddr,sizeof(address));
            pending.store(true);
            btstack_run_loop_execute_on_main_thread(&work);
        }
        // Even a previously confirmed setting cannot mask a stalled BT task.
        return verified.load()==session && now-checkedAt.load()<200;
    }
};
