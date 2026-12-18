#pragma once
// Bluepad32 Arduino 4.1.0, with the bundled BTstack. Include after Bluepad32.h.
// This object only requests data. It cannot set the rover's inputs or reset
// its timeout. Replies pass through the normal Bluepad32 gamepad parser.
#include <atomic>
#include <cstring>

class XboxRefresh {
    enum State : unsigned { Idle, Queued, BleRead, ClassicRead, Busy, Unsupported, Unavailable };
    std::atomic<unsigned> state{Idle};
    std::atomic<unsigned> session{0};
    unsigned queuedSession = 0;
    btstack_context_callback_registration_t work = {};
    bd_addr_t address = {};
    static constexpr uint8_t inputId = 1;

    // On Classic BT, Bluepad32 4.1.0 routes the control channel to the
    // feature callback with the HIDP header removed. Only accept the
    // Xbox input report of the size specified in this pad's descriptor.
    static void classicReply(uni_hid_device_t* d, const uint8_t* data, uint16_t len) {
        if (!d || !data || len < 2 || data[0] != inputId ||
            d->controller_type != k_eControllerType_XBoxOneController ||
            !d->conn.connected || d->conn.state != UNI_BT_CONN_STATE_DEVICE_READY) return;
        const int bytes=btstack_hid_get_report_size_for_id(inputId,HID_REPORT_TYPE_INPUT,
                                                            d->hid_descriptor_len,d->hid_descriptor);
        if (bytes < 12 || len != bytes+1) return;
        uni_hid_parse_input_report(d,data,len);
        uni_hid_device_process_controller(d);
    }
    State sendOnBluetoothThread() {
        if (session.load() != queuedSession) return Idle;
        // Resolve afresh on BTstack's own thread. Never keep a stale device pointer.
        uni_hid_device_t* d=uni_hid_device_get_instance_for_address(address);
        if (!d || !d->conn.connected || d->conn.state != UNI_BT_CONN_STATE_DEVICE_READY)
            return Unavailable;
        if (d->controller_type != k_eControllerType_XBoxOneController) return Unsupported;
        if (d->conn.protocol == UNI_BT_CONN_PROTOCOL_BLE) {
            if (!d->hids_cid || !gatt_client_is_ready(d->conn.handle)) return Busy;
            // BTstack delivers a successful read as a normal HID report.
            const auto rc=hids_client_send_get_report(d->hids_cid,inputId,HID_REPORT_TYPE_INPUT);
            if (rc==ERROR_CODE_SUCCESS) return BleRead;
            return rc==ERROR_CODE_COMMAND_DISALLOWED ? Busy : Unsupported;
        }
        // Some Classic connections leave protocol unset. Require both HID channels.
        if (!d->conn.control_cid || !d->conn.interrupt_cid) return Unavailable;
        auto& cb=d->report_parser.parse_feature_report;
        if (cb && cb!=classicReply) return Unsupported;
        if (!l2cap_can_send_packet_now(d->conn.control_cid)) return Busy;
        cb=classicReply;
        const uint8_t query[2]={uint8_t((HID_MESSAGE_TYPE_GET_REPORT << 4) | HID_REPORT_TYPE_INPUT),inputId};
        return l2cap_send(d->conn.control_cid,query,sizeof(query))==ERROR_CODE_SUCCESS
            ? ClassicRead : Busy;
    }
    static void dispatch(void* context) {
        auto* self=static_cast<XboxRefresh*>(context);
        const State result=self->sendOnBluetoothThread();
        self->state.store(result);
    }
public:
    unsigned attempts = 0;
    XboxRefresh() {
        work.callback=dispatch;
        work.context=this;
    }
    void reset() {
        ++session;
        attempts=0;
        // The BT thread owns the address until it finishes a queued callback.
        if (state.load()!=Queued) state.store(Idle);
    }
    void request(const ControllerProperties& props) {
        if (state.load()==Queued) return;
        if (props.type!=k_eControllerType_XBoxOneController) { state.store(Unsupported); return; }
        ++attempts;
        queuedSession=session.load();
        std::memcpy(address,props.btaddr,sizeof(address));
        state.store(Queued);
        btstack_run_loop_execute_on_main_thread(&work);
    }
    const char* status() const {
        switch (state.load()) {
            case Queued: return "queued";
            case BleRead: return "BLE-read";
            case ClassicRead: return "Classic-read";
            case Busy: return "busy";
            case Unsupported: return "unsupported";
            case Unavailable: return "unavailable";
            default: return "idle";
        }
    }
};
