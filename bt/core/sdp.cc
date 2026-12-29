// Freestanding Bluetooth Classic SDP Client (PSM 0x0001) for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/core/sdp.h"

namespace bt {

namespace {

inline uint16_t get_be16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline uint32_t get_be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

inline void put_be16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

inline void copy_bytes(uint8_t* dst, const uint8_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

// SDP Data Element types (upper 5 bits of header byte)
constexpr uint8_t kDeNil    = 0u;
constexpr uint8_t kDeUint   = 1u;
constexpr uint8_t kDeUuid   = 3u;
constexpr uint8_t kDeString = 4u;
constexpr uint8_t kDeDes    = 6u;

struct DataElem {
    uint8_t        type = 0;
    const uint8_t* val = nullptr;
    size_t         len = 0;
    size_t         total_size = 0;
};

bool read_de(const uint8_t* data, size_t cap, DataElem& out) {
    if (!data || cap < 1) return false;
    const uint8_t hdr = data[0];
    const uint8_t type = static_cast<uint8_t>(hdr >> 3);
    const uint8_t sz_desc = static_cast<uint8_t>(hdr & 0x07u);

    size_t hdr_len = 1;
    size_t val_len = 0;

    if (type == kDeNil && sz_desc == 0) {
        val_len = 0;
    } else {
        switch (sz_desc) {
        case 0: val_len = 1; break;
        case 1: val_len = 2; break;
        case 2: val_len = 4; break;
        case 3: val_len = 8; break;
        case 4: val_len = 16; break;
        case 5:
            if (cap < 2) return false;
            hdr_len = 2;
            val_len = data[1];
            break;
        case 6:
            if (cap < 3) return false;
            hdr_len = 3;
            val_len = get_be16(data + 1);
            break;
        case 7:
            if (cap < 5) return false;
            hdr_len = 5;
            val_len = get_be32(data + 1);
            break;
        default:
            return false;
        }
    }

    if (val_len > cap - hdr_len) return false;
    out.type = type;
    out.val = data + hdr_len;
    out.len = val_len;
    out.total_size = hdr_len + val_len;
    return true;
}

uint32_t de_uint(const DataElem& e) {
    if (e.len == 1) return e.val[0];
    if (e.len == 2) return get_be16(e.val);
    if (e.len == 4) return get_be32(e.val);
    return 0;
}

uint16_t de_uuid16(const DataElem& e) {
    if (e.type != kDeUuid) return 0;
    if (e.len == 2) return get_be16(e.val);
    if (e.len == 4) return static_cast<uint16_t>(get_be32(e.val) & 0xFFFFu);
    if (e.len == 16) return get_be16(e.val + 2);
    return 0;
}

// Parse a ProtocolDescriptorList DES looking for L2CAP (UUID 0x0100) + PSM uint16.
uint16_t parse_protocol_list_psm(const uint8_t* data, size_t len) {
    size_t pos = 0;
    while (pos < len) {
        DataElem proto_des{};
        if (!read_de(data + pos, len - pos, proto_des)) break;
        pos += proto_des.total_size;
        if (proto_des.type != kDeDes) continue;

        size_t p2 = 0;
        DataElem uuid_el{};
        if (!read_de(proto_des.val, proto_des.len, uuid_el)) continue;
        p2 += uuid_el.total_size;
        if (de_uuid16(uuid_el) == 0x0100u && p2 < proto_des.len) {
            DataElem psm_el{};
            if (read_de(proto_des.val + p2, proto_des.len - p2, psm_el) &&
                psm_el.type == kDeUint) {
                return static_cast<uint16_t>(de_uint(psm_el));
            }
        }
    }
    return 0;
}

void parse_profile_desc_list(const uint8_t* data, size_t len, uint16_t& version_out) {
    size_t pos = 0;
    while (pos < len) {
        DataElem prof_des{};
        if (!read_de(data + pos, len - pos, prof_des)) break;
        pos += prof_des.total_size;
        if (prof_des.type != kDeDes) continue;

        size_t p2 = 0;
        DataElem uuid_el{};
        if (!read_de(prof_des.val, prof_des.len, uuid_el)) continue;
        p2 += uuid_el.total_size;
        if (uuid_el.type == kDeUuid && p2 < prof_des.len) {
            DataElem ver_el{};
            if (read_de(prof_des.val + p2, prof_des.len - p2, ver_el) &&
                ver_el.type == kDeUint) {
                version_out = static_cast<uint16_t>(de_uint(ver_el));
                return;
            }
        }
    }
}

void parse_hid_descriptor_list(const uint8_t* data, size_t len, SdpResult& out) {
    size_t pos = 0;
    while (pos < len) {
        DataElem item_des{};
        if (!read_de(data + pos, len - pos, item_des)) break;
        pos += item_des.total_size;
        if (item_des.type != kDeDes) continue;

        size_t p2 = 0;
        DataElem type_el{};
        if (!read_de(item_des.val, item_des.len, type_el)) continue;
        p2 += type_el.total_size;
        if (type_el.type == kDeUint && de_uint(type_el) == 0x22u && p2 < item_des.len) {
            DataElem str_el{};
            if (read_de(item_des.val + p2, item_des.len - p2, str_el) &&
                str_el.type == kDeString && str_el.len > 0) {
                const size_t n = (str_el.len <= sizeof(out.hid_descriptor))
                                     ? str_el.len
                                     : sizeof(out.hid_descriptor);
                copy_bytes(out.hid_descriptor, str_el.val, n);
                out.hid_descriptor_len = n;
                return;
            }
        }
    }
}

void parse_attribute_list(const uint8_t* data, size_t len, SdpResult& out) {
    size_t pos = 0;
    while (pos < len) {
        DataElem id_el{};
        if (!read_de(data + pos, len - pos, id_el)) break;
        pos += id_el.total_size;
        if (pos >= len) break;

        DataElem val_el{};
        if (!read_de(data + pos, len - pos, val_el)) break;
        pos += val_el.total_size;

        if (id_el.type != kDeUint || id_el.len != 2) continue;
        const uint16_t attr_id = static_cast<uint16_t>(de_uint(id_el));

        switch (attr_id) {
        case kSdpAttrProtocolDescList:
            if (val_el.type == kDeDes) {
                const uint16_t psm = parse_protocol_list_psm(val_el.val, val_el.len);
                if (psm != 0) out.protocol_psm = psm;
            }
            break;
        case kSdpAttrAddProtocolDescLists:
            if (val_el.type == kDeDes) {
                size_t p2 = 0;
                while (p2 < val_el.len) {
                    DataElem sub_list{};
                    if (!read_de(val_el.val + p2, val_el.len - p2, sub_list)) break;
                    p2 += sub_list.total_size;
                    if (sub_list.type == kDeDes) {
                        const uint16_t psm = parse_protocol_list_psm(sub_list.val, sub_list.len);
                        if (psm != 0) {
                            out.additional_psm = psm;
                            break;
                        }
                    }
                }
            }
            break;
        case kSdpAttrProfileDescList:
            if (val_el.type == kDeDes) {
                parse_profile_desc_list(val_el.val, val_el.len, out.profile_version);
            }
            break;
        case kSdpAttrHidDescriptorList:
            if (val_el.type == kDeDes) {
                parse_hid_descriptor_list(val_el.val, val_el.len, out);
            }
            break;
        default:
            break;
        }
    }
}

} // namespace

void SdpClient::parse_service_records(const uint8_t* data, size_t len, SdpResult& out) {
    DataElem outer{};
    if (!read_de(data, len, outer) || outer.type != kDeDes) return;

    size_t pos = 0;
    while (pos < outer.len) {
        DataElem rec{};
        if (!read_de(outer.val + pos, outer.len - pos, rec)) break;
        pos += rec.total_size;
        if (rec.type == kDeDes) {
            parse_attribute_list(rec.val, rec.len, out);
        }
    }
}

bool SdpClient::query_service(uint16_t conn_handle, uint16_t uuid16,
                              SdpResultCb cb, void* ctx) {
    if (!l2cap_ || active_) return false;

    active_ = true;
    conn_handle_ = conn_handle & 0x0FFFu;
    uuid16_ = uuid16;
    cb_ = cb;
    cb_ctx_ = ctx;
    attr_len_ = 0;
    result_ = SdpResult{};
    result_.uuid16 = uuid16;

    L2capCallbacks lcb{};
    lcb.ctx = this;
    lcb.on_open = [](void* c, uint16_t local_cid, uint16_t /*conn_handle*/,
                     uint16_t /*psm*/, uint16_t /*remote_mtu*/) {
        static_cast<SdpClient*>(c)->on_l2cap_open(local_cid);
    };
    lcb.on_data = [](void* c, uint16_t local_cid, const uint8_t* data, size_t len) {
        static_cast<SdpClient*>(c)->on_l2cap_data(local_cid, data, len);
    };
    lcb.on_close = [](void* c, uint16_t local_cid) {
        static_cast<SdpClient*>(c)->on_l2cap_close(local_cid);
    };

    local_cid_ = l2cap_->connect(conn_handle_, kPsmSdp, L2cap::kDefaultMtu, lcb);
    if (local_cid_ == 0) {
        active_ = false;
        return false;
    }
    return true;
}

void SdpClient::on_l2cap_open(uint16_t local_cid) {
    if (!active_ || local_cid != local_cid_) return;
    send_search_attr_req(nullptr, 0);
}

void SdpClient::send_search_attr_req(const uint8_t* cont, uint8_t cont_len) {
    if (cont_len > 16u) cont_len = 16u;
    // PDU payload:
    //   ServiceSearchPattern: 0x35 0x03 0x19 <uuid_hi> <uuid_lo> (5 bytes)
    //   MaximumAttributeByteCount: 0x03 0x00 (2 bytes = 768)
    //   AttributeIDList: 0x35 0x05 0x0A 0x00 0x00 0xFF 0xFF (7 bytes)
    //   ContinuationState: <cont_len> [cont bytes] (1 + cont_len bytes)
    const uint16_t param_len = static_cast<uint16_t>(15u + cont_len);
    uint8_t pdu[5 + 15 + 16];
    pdu[0] = kSdpServiceSearchAttrReq;
    put_be16(pdu + 1, tx_id_++);
    put_be16(pdu + 3, param_len);

    size_t pos = 5;
    pdu[pos++] = 0x35u; // DES (1-byte length)
    pdu[pos++] = 0x03u;
    pdu[pos++] = 0x19u; // UUID16
    put_be16(pdu + pos, uuid16_);
    pos += 2;

    put_be16(pdu + pos, 0x0300u); // MaxAttributeByteCount
    pos += 2;

    pdu[pos++] = 0x35u; // DES (1-byte length)
    pdu[pos++] = 0x05u;
    pdu[pos++] = 0x0Au; // Uint32 (attribute range 0x0000..0xFFFF)
    pdu[pos++] = 0x00u;
    pdu[pos++] = 0x00u;
    pdu[pos++] = 0xFFu;
    pdu[pos++] = 0xFFu;

    pdu[pos++] = cont_len;
    if (cont_len > 0 && cont) {
        copy_bytes(pdu + pos, cont, cont_len);
        pos += cont_len;
    }

    l2cap_->send(local_cid_, pdu, pos);
}

void SdpClient::on_l2cap_data(uint16_t local_cid, const uint8_t* data, size_t len) {
    if (!active_ || local_cid != local_cid_ || !data || len < 5) return;

    const uint8_t pdu_id = data[0];
    const uint16_t param_len = get_be16(data + 3);
    if (len < static_cast<size_t>(5u + param_len)) return;

    if (pdu_id == kSdpErrorResponse) {
        finish(false);
        return;
    }
    if (pdu_id != kSdpServiceSearchAttrRsp || param_len < 3) return;

    const uint8_t* p = data + 5;
    const uint16_t list_bytes = get_be16(p);
    if (static_cast<size_t>(2u + list_bytes + 1u) > param_len) {
        finish(false);
        return;
    }

    if (attr_len_ + list_bytes <= kAttrBufCap) {
        copy_bytes(attr_buf_ + attr_len_, p + 2, list_bytes);
        attr_len_ += list_bytes;
    }

    const uint8_t cont_len = p[2 + list_bytes];
    if (cont_len > 0 && static_cast<size_t>(3u + list_bytes + cont_len) <= param_len &&
        attr_len_ < kAttrBufCap) {
        send_search_attr_req(p + 3 + list_bytes, cont_len);
        return;
    }

    parse_service_records(attr_buf_, attr_len_, result_);
    finish(true);
}

void SdpClient::on_l2cap_close(uint16_t local_cid) {
    if (!active_ || local_cid != local_cid_) return;
    local_cid_ = 0;
    finish(false);
}

void SdpClient::finish(bool success) {
    if (!active_) return;
    active_ = false;
    result_.success = success;

    const uint16_t cid = local_cid_;
    local_cid_ = 0;
    if (cid != 0 && l2cap_) {
        l2cap_->disconnect(cid);
    }

    const SdpResultCb cb = cb_;
    void* ctx = cb_ctx_;
    const uint16_t h = conn_handle_;
    const SdpResult res = result_;
    cb_ = nullptr;
    cb_ctx_ = nullptr;

    if (cb) cb(ctx, h, res);
}

} // namespace bt
