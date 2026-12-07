//
// Copyright 2026 Beamlink Inc.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Streaming diagnostics for the ANT (AntSDR-derived) radio driver.
//
// Turns the one-letter fast-path flags (O, D, S, U, L) into timestamped,
// greppable lines that say which side of the link lost data, so a TRX
// discontinuity in lteenb can be traced to one of:
//
//   host stalled       HOST_STALL (lteenb did not call recv()), socket drops
//   host socket full   UDP RcvbufErrors / per-socket drops toward the radio
//   NIC / cable / PHY  NIC rx_crc/rx_missed/rx_dropped, carrier_changes
//   lost on the link   RX_SEQ_GAP (packet counter skipped)
//   radio overflowed   RX_OVERFLOW / RX_TIME_JUMP without a counter gap
//   TX side            TX_SEQ_ERROR (radio saw TX packets missing),
//                      TX_UNDERFLOW, TX_LATE, TX_FC_WAIT / TX_FC_TIMEOUT
//
// Off by default. Enable with the device argument bl_diag=1 (rf_driver args
// in enb.cfg) or the environment variable BL_UHD_DIAG=1. Options, as device
// args or environment variables:
//   bl_diag_file      / BL_UHD_DIAG_FILE      append lines here instead of the UHD log
//   bl_diag_period    / BL_UHD_DIAG_PERIOD    seconds between STATS lines (default 10)
//   bl_diag_stall_us  / BL_UHD_DIAG_STALL_US  HOST_STALL threshold (default 5000)
//   bl_diag_fc_wait_us/ BL_UHD_DIAG_FC_WAIT_US TX_FC_WAIT threshold (default 5000)
//   bl_diag_iface     / BL_UHD_DIAG_IFACE     NIC toward the radio (auto-detected)
//   bl_diag_max_lps   / BL_UHD_DIAG_MAX_LPS   event lines per second cap (default 100)
//

#pragma once

#include "../../transport/super_recv_packet_handler.hpp"
#include <uhd/transport/zero_copy.hpp>
#include <uhd/types/device_addr.hpp>
#include <uhd/types/metadata.hpp>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace uhd { namespace usrp {

class ant_diag
{
public:
    typedef std::shared_ptr<ant_diag> sptr;

    //! Returns nullptr unless diagnostics are enabled.
    static sptr make_if_enabled(
        const uhd::device_addr_t& args, const std::string& radio_addr);

    ~ant_diag();

    //! Log the effective parameters of a data transport, and flag device
    //! args that were given but not applied to it.
    void log_transport(const std::string& name,
        const uhd::transport::zero_copy_if& xport,
        const uhd::device_addr_t& user_args);

    //! Free-form line (stream setup etc.)
    void note(const std::string& msg);

    //! RX streamer events (called on the recv() thread)
    void on_rx_event(const uhd::transport::sph::rx_diag_event_t& ev);

    //! TX async message from the radio. host_last_seq_out < 0 if unknown.
    void on_tx_async(const uhd::async_metadata_t& md,
        const double tick_rate,
        const long long host_last_seq_out,
        const char* path);

    //! TX flow control: the radio had not acked enough packets
    void on_tx_fc_wait(const uint64_t wait_us,
        const size_t last_seq_out,
        const size_t last_seq_ack,
        const size_t window,
        const bool timed_out);

    uint64_t stall_threshold_us() const
    {
        return _stall_us;
    }
    uint64_t fc_wait_threshold_us() const
    {
        return _fc_wait_us;
    }

    // Parsers, exposed for tests.
    static std::map<std::string, long long> parse_snmp_udp(const std::string& text);
    //! Sum of 'drops' and max rx_queue over sockets whose remote IPv4 is
    //! addr_be (network byte order, as in in_addr::s_addr).
    static void parse_proc_net_udp(const std::string& text,
        const uint32_t addr_be,
        long long& drops,
        long long& max_rx_queue,
        int& sockets);

private:
    ant_diag(const uhd::device_addr_t& args, const std::string& radio_addr);

    //! Queue a line for the writer thread; never blocks on I/O.
    void _emit(const std::string& line, const bool rate_limited);
    void _write(const std::string& time, const std::string& line);
    bool _take_token();
    void _stats_line(std::map<std::string, long long>& prev, uint64_t* last);
    void _writer_loop();
    void _sample_link(std::map<std::string, long long>& out);
    static std::string _now_str();
    static std::string _detect_iface(const std::string& radio_addr);

    const std::string _radio_addr;
    uint32_t _radio_addr_be = 0;
    std::string _iface;
    std::FILE* _file = nullptr;
    double _period_s;
    uint64_t _stall_us;
    uint64_t _fc_wait_us;
    double _max_lps;

    // Lines waiting for the writer thread, and its stop flag. Streaming
    // threads only hold _q_mutex to push a string.
    static constexpr size_t MAX_QUEUED = 4096;
    std::mutex _q_mutex;
    std::condition_variable _q_cv;
    std::deque<std::pair<std::string, std::string>> _queue; // time, line
    bool _stop = false;
    double _tokens = 0;
    std::chrono::steady_clock::time_point _token_time;
    std::atomic<uint64_t> _suppressed{0}, _dropped{0};

    // counters (deltas reported every period)
    std::atomic<uint64_t> _rx_seq_gaps{0}, _rx_lost_pkts{0}, _rx_lost_samps{0},
        _rx_time_jumps{0}, _rx_overflows{0}, _rx_timeouts{0}, _rx_bad{0},
        _rx_align{0}, _host_stalls{0}, _tx_underflow{0}, _tx_seq_err{0},
        _tx_late{0}, _tx_fc_waits{0}, _tx_fc_timeouts{0};
    std::atomic<uint64_t> _max_outside_us{0}, _max_inside_us{0}, _max_fc_wait_us{0},
        _recv_calls{0};
    std::atomic<double> _rx_rate{0.0};

    std::thread _thread;
};

}} // namespace uhd::usrp
