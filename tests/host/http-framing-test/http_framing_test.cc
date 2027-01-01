// HTTP request framing and connection-token regression coverage
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "scripts/fake-kernel.h"
#define KRNL_HOST_TEST
#include "user/ext2bin/http_framing.h"

namespace {

bool valid(const char* headers) {
    bool keep_alive = true;
    return parse_http_framing(headers, headers + __builtin_strlen(headers), keep_alive, false);
}

} // namespace

int main() {
    CHECK(valid("Host: example\r\n\r\n"));
    CHECK(valid("Content-Length: 0\r\n\r\n"));
    CHECK(valid("content-length: 0 \r\n\r\n"));
    CHECK(!valid("Content-Length: 1\r\n\r\n"));
    CHECK(!valid("Content-Length: +0\r\n\r\n"));
    CHECK(!valid("Content-Length: 0\r\nContent-Length: 0\r\n\r\n"));
    CHECK(!valid("Transfer-Encoding: chunked\r\n\r\n"));
    CHECK(!valid("transfer-encoding: chunked\r\nContent-Length: 0\r\n\r\n"));
    CHECK(!valid("Content-Length:\r\n 0\r\n\r\n"));
    CHECK(!valid("Content-Length : 0\r\n\r\n"));
    CHECK(!valid("Broken\r\n\r\n"));
    CHECK(!valid("X-Test: a\x01\r\n\r\n"));
    CHECK(!valid("X-Test: a\x7f\r\n\r\n"));

    bool keep = true;
    const char close_tokens[] = "Connection: keep-alive, close\r\n\r\n";
    CHECK(parse_http_framing(close_tokens, close_tokens + sizeof(close_tokens) - 1, keep, false) && !keep);
    keep = true;
    const char split_close[] = "Connection: close\r\nConnection: keep-alive\r\n\r\n";
    CHECK(parse_http_framing(split_close, split_close + sizeof(split_close) - 1, keep, false) && !keep);
    keep = false;
    const char keep_tokens[] = "Connection: close, keep-alive\r\n\r\n";
    CHECK(parse_http_framing(keep_tokens, keep_tokens + sizeof(keep_tokens) - 1, keep, false) && !keep);
    const char keep_only[] = "Connection: keep-alive\r\n\r\n";
    CHECK(parse_http_framing(keep_only, keep_only + sizeof(keep_only) - 1, keep, false) && keep);
    keep = false;
    CHECK(parse_http_framing(keep_only, keep_only + sizeof(keep_only) - 1, keep, true) && !keep);

    return fake::result("HTTP framing");
}
