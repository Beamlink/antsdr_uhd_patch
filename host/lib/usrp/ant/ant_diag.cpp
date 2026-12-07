//
// Copyright 2026 Beamlink Inc.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#include "ant_diag.hpp"
#include <uhd/utils/log.hpp>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

using namespace uhd;
using namespace uhd::usrp;
using uhd::transport::sph::rx_diag_event_t;

namespace {

std::string opt(const device_addr_t& args,
    const std::string& key,
    const char* env,
    const std::string& def)
{
    if (args.has_key(key))
        return args[key];
    const char* v = std::getenv(env);
    return (v and *v) ? std::string(v) : def;
}

bool truthy(const std::string& s)
{
    return not s.empty() and s != "0" and s != "false" and s != "no" and s != "off";
}

std::string read_file(const std::string& path)
{
    std::ifstream f(path);
    if (not f)
        return std::string();
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

long long read_ll(const std::string& path)
{
    std::ifstream f(path);
    long long v = -1;
    if (f)
        f >> v;
    return v;
}

void bump_max(std::atomic<uint64_t>& a, const uint64_t v)
{
    uint64_t cur = a.load(std::memory_order_relaxed);
    while (v > cur and not a.compare_exchange_weak(cur, v, std::memory_order_relaxed)) {
    }
}

std::string hex32(const uint32_t v)
{
    std::ostringstream ss;
    ss << "0x" << std::hex << std::setw(8) << std::setfill('0') << v;
    return ss.str();
}

// Signed difference of two tick counts, in samples.
long long ticks_to_samps(const uint64_t a, const uint64_t b, const double tick_rate, const double samp_rate)
{
    if (tick_rate <= 0.0 or samp_rate <= 0.0)
        return 0;
    const long long dt = static_cast<long long>(a - b);
    return static_cast<long long>(double(dt) * samp_rate / tick_rate
                                  + (dt >= 0 ? 0.5 : -0.5));
}

const char* const LINK_KEYS[] = {"udp_InErrors",
    "udp_RcvbufErrors",
    "udp_SndbufErrors",
    "sock_drops",
    "nic_rx_dropped",
    "nic_rx_missed_errors",
    "nic_rx_fifo_errors",
    "nic_rx_over_errors",
    "nic_rx_crc_errors",
    "nic_rx_errors",
    "nic_tx_errors",
    "nic_tx_dropped",
    "nic_carrier_changes"};

} // namespace

/***********************************************************************
 * Construction
 **********************************************************************/
ant_diag::sptr ant_diag::make_if_enabled(
    const device_addr_t& args, const std::string& radio_addr)
{
    if (not truthy(opt(args, "bl_diag", "BL_UHD_DIAG", "0")))
        return sptr();
    return sptr(new ant_diag(args, radio_addr));
}

ant_diag::ant_diag(const device_addr_t& args, const std::string& radio_addr)
    : _radio_addr(radio_addr)
{
    _period_s   = std::max(1.0, std::atof(opt(args, "bl_diag_period", "BL_UHD_DIAG_PERIOD", "10").c_str()));
    _stall_us   = std::strtoull(opt(args, "bl_diag_stall_us", "BL_UHD_DIAG_STALL_US", "5000").c_str(), nullptr, 10);
    _fc_wait_us = std::strtoull(opt(args, "bl_diag_fc_wait_us", "BL_UHD_DIAG_FC_WAIT_US", "5000").c_str(), nullptr, 10);
    _max_lps    = std::max(1.0, std::atof(opt(args, "bl_diag_max_lps", "BL_UHD_DIAG_MAX_LPS", "100").c_str()));
    _tokens     = _max_lps;
    _token_time = std::chrono::steady_clock::now();

    in_addr a{};
    if (inet_pton(AF_INET, radio_addr.c_str(), &a) == 1)
        _radio_addr_be = a.s_addr;

    _iface = opt(args, "bl_diag_iface", "BL_UHD_DIAG_IFACE", "");
    if (_iface.empty())
        _iface = _detect_iface(radio_addr);

    const std::string path = opt(args, "bl_diag_file", "BL_UHD_DIAG_FILE", "");
    if (not path.empty()) {
        _file = std::fopen(path.c_str(), "a");
        if (not _file) {
            UHD_LOGGER_WARNING("BLDIAG")
                << "cannot open " << path << ", logging to the UHD log instead";
        }
    }

    std::ostringstream ss;
    ss << "START radio=" << radio_addr << " iface=" << (_iface.empty() ? "?" : _iface)
       << " period_s=" << _period_s << " stall_us=" << _stall_us
       << " fc_wait_us=" << _fc_wait_us << " pid=" << ::getpid();
    _emit(ss.str(), false);

    _thread = std::thread(&ant_diag::_writer_loop, this);
}

ant_diag::~ant_diag()
{
    {
        std::lock_guard<std::mutex> lk(_q_mutex);
        _stop = true;
    }
    _q_cv.notify_all();
    if (_thread.joinable())
        _thread.join();
    // The writer has exited: write anything queued after its last pass.
    for (const auto& l : _queue)
        _write(l.first, l.second);
    _write(_now_str(), "STOP");
    if (_file)
        std::fclose(_file);
}

std::string ant_diag::_detect_iface(const std::string& radio_addr)
{
    // Ask the kernel which local address it would use to reach the radio,
    // then find the interface that owns it.
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port   = htons(9);
    if (inet_pton(AF_INET, radio_addr.c_str(), &dst.sin_addr) != 1)
        return std::string();
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
        return std::string();
    std::string name;
    sockaddr_in local{};
    socklen_t len = sizeof(local);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&dst), sizeof(dst)) == 0
        and ::getsockname(fd, reinterpret_cast<sockaddr*>(&local), &len) == 0) {
        ifaddrs* ifs = nullptr;
        if (::getifaddrs(&ifs) == 0) {
            for (ifaddrs* i = ifs; i; i = i->ifa_next) {
                if (i->ifa_addr and i->ifa_addr->sa_family == AF_INET
                    and reinterpret_cast<sockaddr_in*>(i->ifa_addr)->sin_addr.s_addr
                            == local.sin_addr.s_addr) {
                    name = i->ifa_name;
                    break;
                }
            }
            ::freeifaddrs(ifs);
        }
    }
    ::close(fd);
    return name;
}

/***********************************************************************
 * Output
 **********************************************************************/
std::string ant_diag::_now_str()
{
    timeval tv{};
    ::gettimeofday(&tv, nullptr);
    tm t{};
    ::localtime_r(&tv.tv_sec, &t);
    char buf[48];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &t);
    char out[64];
    std::snprintf(out, sizeof(out), "%s.%03ld", buf, long(tv.tv_usec / 1000));
    return out;
}

bool ant_diag::_take_token()
{
    // caller holds _q_mutex
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - _token_time).count();
    _token_time = now;
    _tokens     = std::min(_max_lps, _tokens + dt * _max_lps);
    if (_tokens < 1.0)
        return false;
    _tokens -= 1.0;
    return true;
}

void ant_diag::_emit(const std::string& line, const bool rate_limited)
{
    // Called on the recv() and TX message threads: stamp the time now, queue the
    // line and return. The writer thread does the file / UHD-log I/O, which can block.
    std::string now = _now_str();
    {
        std::lock_guard<std::mutex> lk(_q_mutex);
        if (rate_limited and not _take_token()) {
            _suppressed++;
            return;
        }
        if (_queue.size() >= MAX_QUEUED) {
            _dropped++;
            return;
        }
        _queue.emplace_back(std::move(now), line);
    }
    _q_cv.notify_one();
}

void ant_diag::_write(const std::string& time, const std::string& line)
{
    if (_file) {
        std::fprintf(_file, "%s BLDIAG %s\n", time.c_str(), line.c_str());
        std::fflush(_file);
    } else {
        // WARNING, not ERROR: the eNB watchdog treats "[ERROR] [UHD]" as a radio fault.
        UHD_LOGGER_WARNING("BLDIAG") << time << " " << line;
    }
}

void ant_diag::note(const std::string& msg)
{
    _emit(msg, false);
}

void ant_diag::log_transport(const std::string& name,
    const uhd::transport::zero_copy_if& xport,
    const device_addr_t& user_args)
{
    std::ostringstream ss;
    ss << "XPORT " << name << " recv_frame_size=" << xport.get_recv_frame_size()
       << " num_recv_frames=" << xport.get_num_recv_frames()
       << " send_frame_size=" << xport.get_send_frame_size()
       << " num_send_frames=" << xport.get_num_send_frames();
    // The data transports are built from fixed defaults, so rf_driver args
    // like num_recv_frames=64 may not reach them. Say so when they differ.
    const std::pair<const char*, size_t> checks[] = {
        {"recv_frame_size", xport.get_recv_frame_size()},
        {"num_recv_frames", xport.get_num_recv_frames()},
        {"send_frame_size", xport.get_send_frame_size()},
        {"num_send_frames", xport.get_num_send_frames()}};
    for (const auto& c : checks) {
        if (user_args.has_key(c.first)) {
            const size_t want = size_t(user_args.cast<double>(c.first, 0));
            if (want != c.second)
                ss << " NOT_APPLIED:" << c.first << "=" << want;
        }
    }
    _emit(ss.str(), false);
}

/***********************************************************************
 * Events
 **********************************************************************/
void ant_diag::on_rx_event(const rx_diag_event_t& ev)
{
    if (ev.samp_rate > 0.0)
        _rx_rate.store(ev.samp_rate, std::memory_order_relaxed);

    std::ostringstream ss;
    switch (ev.kind) {
        case rx_diag_event_t::RECV_PERIOD:
            bump_max(_max_outside_us, ev.gap_us);
            bump_max(_max_inside_us, ev.inside_us);
            _recv_calls += ev.calls;
            return; // folded into STATS
        case rx_diag_event_t::HOST_STALL: {
            _host_stalls++;
            bump_max(_max_outside_us, ev.gap_us);
            ss << "HOST_STALL outside_recv_us=" << ev.gap_us;
            if (ev.samp_rate > 0.0)
                ss << " samps_to_buffer=" << (long long)(ev.gap_us * 1e-6 * ev.samp_rate);
            break;
        }
        case rx_diag_event_t::SEQ_GAP: {
            const size_t lost_pkts = ev.seq_mask ? ((ev.got_seq - ev.expected_seq) & ev.seq_mask) : 0;
            _rx_seq_gaps++;
            _rx_lost_pkts += lost_pkts;
            ss << "RX_SEQ_GAP chan=" << ev.chan << " expected_seq=" << ev.expected_seq
               << " got_seq=" << ev.got_seq << " lost_pkts>=" << lost_pkts;
            if (ev.has_time) {
                const long long lost = ticks_to_samps(ev.got_tsf, ev.expected_tsf, ev.tick_rate, ev.samp_rate);
                if (lost > 0)
                    _rx_lost_samps += uint64_t(lost);
                ss << " lost_samps=" << lost;
                if (ev.spp)
                    ss << " (~" << (lost / (long long)ev.spp) << " pkts of " << ev.spp << ")";
            }
            ss << " where=link_or_host_socket";
            break;
        }
        case rx_diag_event_t::TIME_JUMP: {
            const long long jump = ticks_to_samps(ev.got_tsf, ev.expected_tsf, ev.tick_rate, ev.samp_rate);
            _rx_time_jumps++;
            if (jump > 0)
                _rx_lost_samps += uint64_t(jump);
            ss << "RX_TIME_JUMP chan=" << ev.chan << " seq=" << ev.got_seq
               << " jump_samps=" << jump << " where=radio(no_seq_gap)";
            break;
        }
        case rx_diag_event_t::OVERFLOW_MSG:
            _rx_overflows++;
            ss << "RX_OVERFLOW chan=" << ev.chan << " where=radio_rx_fifo";
            break;
        case rx_diag_event_t::TIMEOUT:
            _rx_timeouts++;
            ss << "RX_TIMEOUT chan=" << ev.chan;
            break;
        case rx_diag_event_t::BAD_PACKET:
            _rx_bad++;
            ss << "RX_BAD_PACKET chan=" << ev.chan;
            break;
        case rx_diag_event_t::ALIGNMENT:
            _rx_align++;
            ss << "RX_ALIGNMENT_FAIL chan=" << ev.chan;
            break;
    }
    if (ev.has_time and ev.tick_rate > 0.0) {
        ss << " tsf=" << ev.got_tsf << " t=" << std::fixed << std::setprecision(6)
           << double(ev.got_tsf) / ev.tick_rate;
    }
    _emit(ss.str(), true);
}

void ant_diag::on_tx_async(const async_metadata_t& md,
    const double tick_rate,
    const long long host_last_seq_out,
    const char* path)
{
    const auto code = md.event_code;
    const char* name = nullptr;
    if (code & (async_metadata_t::EVENT_CODE_UNDERFLOW | async_metadata_t::EVENT_CODE_UNDERFLOW_IN_PACKET)) {
        _tx_underflow++;
        name = "TX_UNDERFLOW where=host_sent_too_late_or_link";
    } else if (code & (async_metadata_t::EVENT_CODE_SEQ_ERROR | async_metadata_t::EVENT_CODE_SEQ_ERROR_IN_BURST)) {
        _tx_seq_err++;
        name = "TX_SEQ_ERROR where=tx_packets_lost_host_to_radio";
    } else if (code & async_metadata_t::EVENT_CODE_TIME_ERROR) {
        _tx_late++;
        name = "TX_LATE where=host_sent_after_tx_time";
    } else {
        return; // burst ACKs and flow-control acks are normal
    }
    std::ostringstream ss;
    ss << name << " chan=" << md.channel << " code=" << hex32(uint32_t(code))
       << " payload=" << hex32(md.user_payload[0]) << "," << hex32(md.user_payload[1])
       << " path=" << path;
    if (host_last_seq_out >= 0)
        ss << " host_last_seq_out=" << (host_last_seq_out & 0xfff);
    if (md.has_time_spec) {
        ss << " t=" << std::fixed << std::setprecision(6) << md.time_spec.get_real_secs();
        if (tick_rate > 0.0)
            ss << " tsf=" << md.time_spec.to_ticks(tick_rate);
    }
    _emit(ss.str(), true);
}

void ant_diag::on_tx_fc_wait(const uint64_t wait_us,
    const size_t last_seq_out,
    const size_t last_seq_ack,
    const size_t window,
    const bool timed_out)
{
    bump_max(_max_fc_wait_us, wait_us);
    if (timed_out)
        _tx_fc_timeouts++;
    else
        _tx_fc_waits++;
    std::ostringstream ss;
    ss << (timed_out ? "TX_FC_TIMEOUT" : "TX_FC_WAIT") << " waited_us=" << wait_us
       << " seq_out=" << (last_seq_out & 0xfff) << " seq_ack=" << (last_seq_ack & 0xfff)
       << " in_flight=" << ((last_seq_out - last_seq_ack) & 0xfff) << " window=" << window
       << " where=radio_not_acking";
    _emit(ss.str(), true);
}

/***********************************************************************
 * Periodic link statistics
 **********************************************************************/
std::map<std::string, long long> ant_diag::parse_snmp_udp(const std::string& text)
{
    // Two lines start with "Udp:": the header names, then the values.
    std::map<std::string, long long> out;
    std::istringstream in(text);
    std::string line, header;
    while (std::getline(in, line)) {
        if (line.compare(0, 4, "Udp:") != 0)
            continue;
        if (header.empty()) {
            header = line;
            continue;
        }
        std::istringstream hs(header.substr(4)), vs(line.substr(4));
        std::string k;
        long long v;
        while (hs >> k and vs >> v)
            out[k] = v;
        break;
    }
    return out;
}

void ant_diag::parse_proc_net_udp(const std::string& text,
    const uint32_t addr_be,
    long long& drops,
    long long& max_rx_queue,
    int& sockets)
{
    drops        = 0;
    max_rx_queue = 0;
    sockets      = 0;
    std::istringstream in(text);
    std::string line;
    std::getline(in, line); // header
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::vector<std::string> f;
        std::string tok;
        while (ls >> tok)
            f.push_back(tok);
        // sl local rem st tx:rx tr:when retrnsmt uid timeout inode ref ptr drops
        if (f.size() < 13)
            continue;
        const std::string& rem = f[2];
        const size_t colon     = rem.find(':');
        if (colon == std::string::npos)
            continue;
        const uint32_t rem_ip = uint32_t(std::strtoul(rem.substr(0, colon).c_str(), nullptr, 16));
        if (rem_ip != addr_be)
            continue;
        sockets++;
        const size_t qc = f[4].find(':');
        if (qc != std::string::npos) {
            max_rx_queue = std::max<long long>(
                max_rx_queue, std::strtoll(f[4].substr(qc + 1).c_str(), nullptr, 16));
        }
        drops += std::strtoll(f.back().c_str(), nullptr, 10);
    }
}

void ant_diag::_sample_link(std::map<std::string, long long>& out)
{
    const auto snmp = parse_snmp_udp(read_file("/proc/net/snmp"));
    for (const char* k : {"InErrors", "RcvbufErrors", "SndbufErrors"}) {
        auto it = snmp.find(k);
        out[std::string("udp_") + k] = (it == snmp.end()) ? -1 : it->second;
    }
    long long drops = 0, rxq = 0;
    int socks = 0;
    if (_radio_addr_be)
        parse_proc_net_udp(read_file("/proc/net/udp"), _radio_addr_be, drops, rxq, socks);
    out["sock_drops"]       = drops;
    out["sock_rx_queue_max"] = rxq;
    out["sock_count"]       = socks;
    if (not _iface.empty()) {
        const std::string base = "/sys/class/net/" + _iface + "/";
        for (const char* k : {"rx_dropped", "rx_missed_errors", "rx_fifo_errors",
                 "rx_over_errors", "rx_crc_errors", "rx_errors", "tx_errors",
                 "tx_dropped", "rx_packets", "tx_packets"}) {
            out[std::string("nic_") + k] = read_ll(base + "statistics/" + k);
        }
        out["nic_carrier_changes"] = read_ll(base + "carrier_changes");
        out["nic_speed"]           = read_ll(base + "speed");
    }
}

void ant_diag::_stats_line(std::map<std::string, long long>& prev, uint64_t* last)
{
    std::atomic<uint64_t>* const ctr[14] = {&_rx_seq_gaps, &_rx_lost_pkts, &_rx_lost_samps,
        &_rx_time_jumps, &_rx_overflows, &_rx_timeouts, &_rx_bad, &_rx_align,
        &_host_stalls, &_tx_underflow, &_tx_seq_err, &_tx_late, &_tx_fc_waits,
        &_tx_fc_timeouts};
    const char* const names[14] = {"rx_seq_gaps", "rx_lost_pkts", "rx_lost_samps",
        "rx_time_jumps", "rx_overflows", "rx_timeouts", "rx_bad_pkts", "rx_align_fail",
        "host_stalls", "tx_underflows", "tx_seq_errors", "tx_late", "tx_fc_waits",
        "tx_fc_timeouts"};

    std::map<std::string, long long> cur;
    _sample_link(cur);

    std::ostringstream ss;
    bool trouble = false;
    ss << "STATS period_s=" << _period_s;
    for (int i = 0; i < 14; i++) {
        const uint64_t v = ctr[i]->load(std::memory_order_relaxed);
        const uint64_t d = v - last[i];
        last[i]          = v;
        if (d) {
            ss << " " << names[i] << "=" << d;
            trouble = true;
        }
    }
    ss << " recv_calls=" << _recv_calls.exchange(0)
       << " max_outside_recv_us=" << _max_outside_us.exchange(0)
       << " max_recv_call_us=" << _max_inside_us.exchange(0);
    const uint64_t fcw = _max_fc_wait_us.exchange(0);
    if (fcw)
        ss << " max_fc_wait_us=" << fcw;
    for (const char* k : LINK_KEYS) {
        auto c = cur.find(k);
        auto p = prev.find(k);
        if (c == cur.end() or p == prev.end() or c->second < 0 or p->second < 0)
            continue;
        const long long d = c->second - p->second;
        if (d) {
            ss << " " << k << "=+" << d;
            trouble = true;
        }
    }
    if (cur.count("nic_rx_packets") and prev.count("nic_rx_packets"))
        ss << " nic_rx_pps=" << (long long)((cur["nic_rx_packets"] - prev["nic_rx_packets"]) / _period_s)
           << " nic_tx_pps=" << (long long)((cur["nic_tx_packets"] - prev["nic_tx_packets"]) / _period_s);
    if (cur.count("nic_speed"))
        ss << " nic_speed=" << cur["nic_speed"];
    ss << " sock_rx_queue_max=" << cur["sock_rx_queue_max"];
    const uint64_t sup = _suppressed.exchange(0);
    if (sup)
        ss << " suppressed_lines=" << sup;
    const uint64_t drp = _dropped.exchange(0);
    if (drp)
        ss << " dropped_lines=" << drp;
    ss << (trouble ? " status=ERRORS" : " status=clean");
    prev.swap(cur);
    _write(_now_str(), ss.str());
}

// The only thread that writes output: drains queued event lines as they come
// and adds a STATS line every period.
void ant_diag::_writer_loop()
{
    typedef std::chrono::steady_clock clk;
    const auto period = std::chrono::duration_cast<clk::duration>(
        std::chrono::duration<double>(_period_s));
    std::map<std::string, long long> prev;
    _sample_link(prev);
    uint64_t last[14] = {};
    auto next_stats = clk::now() + period;

    std::deque<std::pair<std::string, std::string>> batch;
    std::unique_lock<std::mutex> lk(_q_mutex);
    while (true) {
        _q_cv.wait_until(lk, next_stats, [this] { return _stop or not _queue.empty(); });
        batch.swap(_queue);
        const bool stop = _stop;
        lk.unlock();

        for (const auto& l : batch)
            _write(l.first, l.second);
        batch.clear();
        if (stop)
            return;
        const auto now = clk::now();
        if (now >= next_stats) {
            _stats_line(prev, last);
            next_stats += period;
            if (next_stats <= now)
                next_stats = now + period;
        }
        lk.lock();
    }
}
