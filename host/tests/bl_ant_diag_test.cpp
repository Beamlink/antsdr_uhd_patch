//
// Copyright 2026 Beamlink Inc.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Tests for the Beamlink RX streaming diagnostics hooks and the ant_diag parsers.
//

#include "../common/mock_zero_copy.hpp"
#include "../lib/transport/super_recv_packet_handler.hpp"
#include "../lib/usrp/ant/ant_diag.hpp"
#include <arpa/inet.h>
#include <stdlib.h>
#include <unistd.h>
#include <boost/test/unit_test.hpp>
#include <complex>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <vector>

using namespace uhd::transport;
using uhd::transport::sph::rx_diag_event_t;

namespace {

const double TICK_RATE = 30.72e6;
const double SAMP_RATE = 7.68e6; // 4 ticks per sample
const size_t WORDS     = 100; // sc16: 100 samples per packet

struct fixture
{
    mock_zero_copy xport{vrt::if_packet_info_t::LINK_TYPE_VRLP};
    vrt::if_packet_info_t ifpi;
    sph::recv_packet_handler handler{1};
    std::vector<rx_diag_event_t> events;

    fixture()
    {
        ifpi.packet_type         = vrt::if_packet_info_t::PACKET_TYPE_DATA;
        ifpi.num_payload_words32 = WORDS;
        ifpi.packet_count        = 0;
        ifpi.sob = ifpi.eob = false;
        ifpi.has_sid = ifpi.has_cid = ifpi.has_tlr = false;
        ifpi.has_tsi = ifpi.has_tsf = true;
        ifpi.tsi = ifpi.tsf = 0;

        uhd::convert::id_type id;
        id.input_format  = "sc16_item32_be";
        id.num_inputs    = 1;
        id.output_format = "fc32";
        id.num_outputs   = 1;
        handler.set_vrt_unpacker(&vrt::if_hdr_unpack_be);
        handler.set_tick_rate(TICK_RATE);
        handler.set_samp_rate(SAMP_RATE);
        handler.set_xport_chan_get_buff(
            0, [this](double timeout) { return xport.get_recv_buff(timeout); });
        handler.set_converter(id);
        handler.set_diag_callback(
            [this](const rx_diag_event_t& ev) {
                if (ev.kind != rx_diag_event_t::RECV_PERIOD)
                    events.push_back(ev);
            },
            1000000 /* no HOST_STALL in tests */);
    }

    void push(const bool send = true)
    {
        if (send) {
            std::vector<uint32_t> data(WORDS, 0);
            xport.push_back_recv_packet(ifpi, data);
        }
        ifpi.packet_count = (ifpi.packet_count + 1) & 0xfff;
        ifpi.tsf += WORDS * 4;
    }

    void drain(const size_t n)
    {
        std::vector<std::complex<float>> buff(WORDS);
        uhd::rx_metadata_t md;
        for (size_t i = 0; i < n; i++)
            handler.recv(&buff.front(), buff.size(), md, 0.1, true);
    }
};

} // namespace

BOOST_AUTO_TEST_CASE(test_diag_clean_stream_has_no_events)
{
    fixture f;
    for (int i = 0; i < 20; i++)
        f.push();
    f.drain(20);
    BOOST_CHECK(f.events.empty());
}

BOOST_AUTO_TEST_CASE(test_diag_lost_packets_report_seq_gap_and_samples)
{
    fixture f;
    f.push();
    f.push();
    f.push(false); // lost on the link
    f.push(false);
    f.push();
    f.push();
    f.drain(5);
    BOOST_REQUIRE_EQUAL(f.events.size(), 1u);
    const auto& ev = f.events[0];
    BOOST_CHECK_EQUAL(ev.kind, rx_diag_event_t::SEQ_GAP);
    BOOST_CHECK_EQUAL(ev.expected_seq, 2u);
    BOOST_CHECK_EQUAL(ev.got_seq, 4u);
    BOOST_CHECK(ev.has_time);
    BOOST_CHECK_EQUAL(ev.got_tsf - ev.expected_tsf, 2 * WORDS * 4); // 200 samples
    BOOST_CHECK_EQUAL(ev.spp, WORDS);
}

BOOST_AUTO_TEST_CASE(test_diag_time_jump_without_seq_gap)
{
    fixture f;
    f.push();
    f.push();
    f.ifpi.tsf += 500 * 4; // radio skipped 500 samples but numbered packets normally
    f.push();
    f.push();
    f.drain(4);
    BOOST_REQUIRE_EQUAL(f.events.size(), 1u);
    BOOST_CHECK_EQUAL(f.events[0].kind, rx_diag_event_t::TIME_JUMP);
    BOOST_CHECK_EQUAL(f.events[0].got_tsf - f.events[0].expected_tsf, 500u * 4);
}

BOOST_AUTO_TEST_CASE(test_diag_pause_between_bursts_is_not_a_time_jump)
{
    fixture f;
    f.push();
    f.ifpi.eob = true; // end of the first burst
    f.push();
    f.ifpi.eob = false;
    f.ifpi.tsf += 100000 * 4; // idle, then a second burst; counter keeps going
    f.push();
    f.push();
    f.drain(4);
    BOOST_CHECK(f.events.empty());
}

BOOST_AUTO_TEST_CASE(test_diag_stream_cmd_resets_time_baseline)
{
    fixture f;
    f.push();
    f.push();
    f.drain(2);
    f.handler.issue_stream_cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    f.ifpi.tsf += 100000 * 4; // the new stream starts later
    f.push();
    f.push();
    f.drain(2);
    BOOST_CHECK(f.events.empty());
}

BOOST_AUTO_TEST_CASE(test_diag_timeout_event)
{
    fixture f;
    f.drain(1);
    BOOST_REQUIRE_EQUAL(f.events.size(), 1u);
    BOOST_CHECK_EQUAL(f.events[0].kind, rx_diag_event_t::TIMEOUT);
}

BOOST_AUTO_TEST_CASE(test_parse_snmp_udp)
{
    const std::string text =
        "Ip: Forwarding DefaultTTL\nIp: 1 64\n"
        "Udp: InDatagrams NoPorts InErrors OutDatagrams RcvbufErrors SndbufErrors InCsumErrors IgnoredMulti MemErrors\n"
        "Udp: 1000 2 37 900 35 1 0 0 0\n"
        "UdpLite: InDatagrams NoPorts\nUdpLite: 0 0\n";
    const auto m = uhd::usrp::ant_diag::parse_snmp_udp(text);
    BOOST_CHECK_EQUAL(m.at("InErrors"), 37);
    BOOST_CHECK_EQUAL(m.at("RcvbufErrors"), 35);
    BOOST_CHECK_EQUAL(m.at("SndbufErrors"), 1);
}

BOOST_AUTO_TEST_CASE(test_parse_proc_net_udp_filters_by_radio)
{
    in_addr radio{}, other{};
    inet_pton(AF_INET, "172.16.0.100", &radio);
    inet_pton(AF_INET, "8.8.8.8", &other);
    char rem1[16], rem2[16];
    std::snprintf(rem1, sizeof(rem1), "%08X", radio.s_addr); // kernel prints __be32 as %08X
    std::snprintf(rem2, sizeof(rem2), "%08X", other.s_addr);
    const std::string text =
        std::string("   sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode ref pointer drops\n")
        + "  1: 0100A8C0:C350 " + rem1 + ":C350 01 00000000:00000400 00:00000000 00000000     0        0 1 2 0000000000000000 12\n"
        + "  2: 0100A8C0:C351 " + rem1 + ":C351 01 00000000:00002000 00:00000000 00000000     0        0 2 2 0000000000000000 3\n"
        + "  3: 0100A8C0:0035 " + rem2 + ":0035 01 00000000:00FFFFFF 00:00000000 00000000     0        0 3 2 0000000000000000 999\n";
    long long drops = 0, rxq = 0;
    int socks = 0;
    uhd::usrp::ant_diag::parse_proc_net_udp(text, radio.s_addr, drops, rxq, socks);
    BOOST_CHECK_EQUAL(socks, 2);
    BOOST_CHECK_EQUAL(drops, 15);
    BOOST_CHECK_EQUAL(rxq, 0x2000);
}

BOOST_AUTO_TEST_CASE(test_diag_writer_thread_writes_queued_lines)
{
    char path[] = "/tmp/bl_diag_test_XXXXXX";
    const int fd = mkstemp(path);
    BOOST_REQUIRE(fd >= 0);
    close(fd);
    {
        uhd::device_addr_t args;
        args["bl_diag"]      = "1";
        args["bl_diag_file"] = path;
        auto diag = uhd::usrp::ant_diag::make_if_enabled(args, "127.0.0.1");
        BOOST_REQUIRE(diag);
        for (int i = 0; i < 10; i++)
            diag->note("LINE " + std::to_string(i));
    } // the destructor stops the writer and flushes what is left
    std::ifstream f(path);
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    std::remove(path);
    BOOST_CHECK(text.find(" BLDIAG START radio=127.0.0.1") != std::string::npos);
    for (int i = 0; i < 10; i++)
        BOOST_CHECK(text.find(" BLDIAG LINE " + std::to_string(i) + "\n") != std::string::npos);
    BOOST_CHECK(text.find(" BLDIAG STOP\n") != std::string::npos);
    BOOST_CHECK(text.find(" BLDIAG LINE 9") < text.find(" BLDIAG STOP"));
}
