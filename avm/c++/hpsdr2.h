// hpsdr2.h -- an openHPSDR protocol 2 radio (Apache Labs ANAN-7000DLE / 8000DLE
// (Orion MkII), ANAN-10/100 (Hermes), ANAN-200D (Orion), G2 (Saturn) and
// similar) over the network: avm_rx / avm_tx --sdr hpsdr2. (hpsdr_source.py
// is the Python receiver this came from; the packet layouts, the filter-board
// words and the TX pacing follow piHPSDR's new_protocol.c / transmitter.c.)
//
// Protocol 2 has a port per kind of packet. The host sends, from ONE socket
// (the radio answers the port the commands came from):
//   general (port 1024, 60 bytes): the phase-word frequencies, the hardware
//     watchdog, PA off, the filter board(s) present;
//   receive-specific (1025, 1444): the ADC count, which DDC is on, its ADC,
//     its rate and sample width;
//   transmit-specific (1026, 60): one DAC; the ADC attenuators during TX;
//   high-priority (1027, 1444): run, the DDC frequency (phase word), the
//     filter board words (Alex0 at 1432, Alex1 at 1428), the ADC step
//     attenuators (ADC0 1443, ADC1 1442). TX drive 0.
// The radio sends DDC n's IQ from port 1035+n (16-byte header -- sequence,
// time stamp, bits per sample, samples -- then 238 points of 24-bit I Q) and
// its status from 1025 (byte 5 bit 0: ADC0 overload). piHPSDR's start-up
// order and pauses are kept (the FPGA "digests" each packet), and its repeats
// while running: high-priority every 100 ms, receive- and transmit-specific
// every 200 ms, general every 800 ms. The hardware watchdog stops the radio if
// these stop (this process dying without a word).
//
// Which DDC: Hermes-class boards (ANAN-10/100, Hermes II) receive on DDC0;
// Angelia and later (ANAN-200D, 7000DLE, 8000DLE, G2) on DDC2, as piHPSDR
// (their DDC0/1 are kept for PureSignal and diversity).
//
// Filters: Orion MkII and Saturn (7000DLE, 8000DLE, G2) have receive band-pass
// filters per ADC and no Alex attenuators; ADC1, unused, gets its bypass and
// full attenuation. Older boards (ANAN-10/100/200D) have the Alex high-pass
// filters, and on ANT1-3 the receive path goes through the TX low-pass
// filters, set by the receive frequency. The antenna: ANT1-3 (--sdr-antenna).
//
// Transmitting (TxSink): the waveform at 192 kS/s (the DUC's fixed rate) to
// port 1029, 240 points of 24-bit I Q a packet. Paced by the radio's own
// clock, as piHPSDR: the radio sends 64 mic samples (48 kS/s) a packet from
// port 1026 while running, and each one is owed 4 TX points -- so its FIFO
// never drifts empty or full (no mic packets: paced by this PC's clock).
// MOX (high-priority byte 4 bit 1) is set while there's waveform, and held
// MOX_HANG_S through a gap (zeros sent) so the T/R relay doesn't chatter.
// I then Q, as the protocol says: unlike hpsdr1.h's protocol 1 radios (which
// needed them swapped), an ANAN-7000DLE MkII sent Q, I came out mirrored (the
// waterfall ID read backwards on air; its receive side is the right way round).
// The PA: off unless asked for (--hpsdr-pa: general packet byte 58, the
// Alex T/R relay bits, both ADCs fully attenuated while keyed). With it off
// the T/R relay stays at RX: no RF reaches the antenna jacks. Drive: --tx-gain
// (dB, 0 = the most) sets the drive level, linear in amplitude (as piHPSDR),
// so the TX gain's dB are the output power's; 0 dB is MAX_DRIVE (~30 W), not
// full drive -- far beyond what an OFDM signal should get from a 100 W PA. While
// keyed the TX low-pass filter follows the TX frequency, and on Orion MkII /
// Saturn ADC1's input is grounded (piHPSDR's ALEX1 "GND on TX").
//
// Gain: the 0-31 dB ADC step attenuator, gain 31 = no attenuation (as
// hpsdr1.h's non-HL2 boards). Samples scaled to 16-bit full scale, as hpsdr1.h
// (a weak signal at -90 dBFS of 24 bits sits under the sync search's reach).
// Lost packets are filled with silence of the same length (the sequence
// numbers say how many), so the timeline stays continuous.
#pragma once
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#if defined(__linux__)
#include <pthread.h>
#endif
#include <vector>

#include "avm_log.h"
#include "sdr.h"

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace hpsdr2 {

const int GENERAL_PORT = 1024, RX_SPECIFIC_PORT = 1025, TX_SPECIFIC_PORT = 1026, HIGH_PRIORITY_PORT = 1027;
const int TX_IQ_PORT = 1029;
const int STATUS_FROM_RADIO = 1025, MIC_FROM_RADIO = 1026, DDC0_FROM_RADIO = 1035;
const double TX_RATE = 192000.0;
const int TX_POINTS = 240;              // per TX IQ packet
const double TX_LEAD_S = 0.2;           // waveform queued at most this far ahead
const double MOX_HANG_S = 0.5;          // MOX held this long through a gap
// the drive level at 0 dB TX gain (of 255): ~30 W average from a 7000DLE MkII
// with AVM's signal (measured: 30 W at drive 81, 15 W at 58, 50 W at 108 on a
// lower HF band; less on 10 m) -- headroom for the OFDM peaks of a 100 W PA
const int MAX_DRIVE = 81;
const double CLOCK_HZ = 122.88e6;
const double RATES[] = {48000, 96000, 192000, 384000, 768000, 1536000};

// board ids (discovery byte 11)
enum { ATLAS = 0, HERMES = 1, HERMES2 = 2, ANGELIA = 3, ORION = 4, ORION2 = 5, HERMES_LITE = 6, SATURN = 10 };

inline std::string board_name(int id) {
    switch (id) {
    case ATLAS: return "Atlas";
    case HERMES: return "Hermes";
    case HERMES2: return "Hermes II";
    case ANGELIA: return "Angelia";
    case ORION: return "Orion";
    case ORION2: return "Orion MkII";
    case HERMES_LITE: return "Hermes Lite";
    case SATURN: return "Saturn";
    default: return "board " + std::to_string(id);
    }
}

// the filter-board (Alex) bits (piHPSDR's alex.h)
namespace alex {
const uint32_t TX_ANTENNA_1 = 0x01000000, TX_RELAY = 0x08000000;
const uint32_t GND_ON_TX = 0x00000100;      // Orion MkII / Saturn Alex1: ADC1's input grounded while keyed
const uint32_t LPF_30_20 = 0x00100000, LPF_60_40 = 0x00200000, LPF_80 = 0x00400000, LPF_160 = 0x00800000,
               LPF_6_BYPASS = 0x20000000, LPF_12_10 = 0x40000000, LPF_17_15 = 0x80000000;
const uint32_t HPF_13 = 0x02, HPF_20 = 0x04, PREAMP_6M = 0x08, HPF_9_5 = 0x10, HPF_6_5 = 0x20, HPF_1_5 = 0x40,
               HPF_BYPASS = 0x1000;
// Orion MkII / Saturn receive band-pass filters
const uint32_t BPF_20_15 = 0x02, BPF_12_10 = 0x04, BPF_6_PRE = 0x08, BPF_40_30 = 0x10, BPF_80_60 = 0x20,
               BPF_160 = 0x40, BPF_BYPASS = 0x1000;

inline uint32_t lpf(double f) {
    return f > 35.6e6 ? LPF_6_BYPASS : f > 24e6 ? LPF_12_10 : f > 16.5e6 ? LPF_17_15 : f > 8e6 ? LPF_30_20
         : f > 5e6 ? LPF_60_40 : f > 2.5e6 ? LPF_80 : LPF_160;
}
inline uint32_t hpf(double f) {
    return f < 1.8e6 ? HPF_BYPASS : f < 6.5e6 ? HPF_1_5 : f < 9.5e6 ? HPF_6_5 : f < 13e6 ? HPF_9_5
         : f < 20e6 ? HPF_13 : f < 50e6 ? HPF_20 : PREAMP_6M;
}
// (f 0: the bypass)
inline uint32_t bpf(double f) {
    return f < 1.5e6 ? BPF_BYPASS : f < 2.1e6 ? BPF_160 : f < 5.5e6 ? BPF_80_60 : f < 11e6 ? BPF_40_30
         : f < 22e6 ? BPF_20_15 : f < 35e6 ? BPF_12_10 : BPF_6_PRE;
}
}  // namespace alex

// ---------------------------------------------------------------- the radio
class Radio {
public:
    using IqFn = std::function<void(const std::complex<float>* p, size_t n, bool fresh)>;
    std::string error, ip, board;
    int board_id = -1, firmware = 0;

    // the process's radio at uri, opened on first use (shared while anyone holds it)
    static std::shared_ptr<Radio> get(const std::string& uri, std::string* err) {
        static std::mutex reg_mu;
        static std::weak_ptr<Radio> current;
        std::lock_guard<std::mutex> g(reg_mu);
        if (auto r = current.lock()) {
            std::string host = strip(uri);
            if (host.empty() || host == r->ip) return r;
            *err = "HPSDR " + r->ip + " is already open here -- one HPSDR radio at a time";
            return nullptr;
        }
        auto r = std::shared_ptr<Radio>(new Radio);
        if (!r->open(uri)) { *err = r->error; return nullptr; }
        current = r;
        return r;
    }
    ~Radio() { close(); }

    // Orion MkII / Saturn: band-pass RX filters, two ADCs, two Alex words
    bool orion2() const { return board_id == ORION2 || board_id == SATURN; }
    // the DDC a receiver uses: DDC2 from Angelia on, DDC0 before
    int ddc() const { return board_id == ANGELIA || board_id == ORION || orion2() ? 2 : 0; }
    int adcs() const { return board_id == ANGELIA || board_id == ORION || orion2() ? 2 : 1; }

    // the receiver: its rate, frequency, IQ callback
    void attach_rx(double rate, double freq, IqFn fn) {
        {
            std::lock_guard<std::mutex> g(mu_);
            rx_rate_ = rate;
            rx_freq_ = freq;
            rx_fn_ = std::move(fn);
            rx_on_ = true;
        }
        rx_specific();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        high_priority();                   // run, at the frequency
    }
    void detach_rx() {
        {
            std::lock_guard<std::mutex> g(mu_);
            rx_on_ = false;
            rx_fn_ = nullptr;
        }
        rx_specific();
        high_priority();                   // stopped
    }
    void set_rx_freq(double hz) {
        { std::lock_guard<std::mutex> g(mu_); rx_freq_ = hz; }
        high_priority();
    }
    void set_rx_gain(double db) { rx_gain_ = db; high_priority(); }
    void set_antenna(int ant) { antenna_ = ant < 1 || ant > 3 ? 1 : ant; }
    int antenna() const { return antenna_; }
    int attenuation() const { return (int)std::lround(std::max(0.0, std::min(31.0, 31.0 - rx_gain_.load()))); }
    long long packets() const { return packets_; }
    bool running() const { return !stop_ && !failed_; }

    // the transmitter: frequency, PA on, its antenna (1-3)
    void attach_tx(double freq, bool pa, int ant) {
        {
            std::lock_guard<std::mutex> g(mu_);
            tx_freq_ = freq;
            tx_q_.clear();
            tx_on_ = true;
            keyed_ = false;
            owed_ = 0;
        }
        pa_ = pa;
        tx_ant_ = ant < 1 || ant > 3 ? 1 : ant;
        general();                         // the PA enable
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        tx_specific();
        high_priority();                   // run (unkeyed: MOX comes with the waveform)
    }
    void detach_tx() {
        {
            std::lock_guard<std::mutex> g(mu_);
            tx_on_ = false;
            keyed_ = false;
            tx_q_.clear();
        }
        high_priority();                   // unkeyed, at once
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        high_priority();
        general();                         // PA off again
    }
    void set_drive(int d) { drive_ = std::max(0, std::min(255, d)); high_priority(); }
    int drive() const { return drive_; }
    bool pa() const { return pa_; }
    int tx_antenna() const { return tx_ant_; }
    // queued; returns how many fitted (TX_LEAD_S waiting at most)
    size_t tx_push(const std::complex<float>* x, size_t n) {
        std::lock_guard<std::mutex> g(mu_);
        size_t cap = (size_t)(TX_LEAD_S * TX_RATE);
        size_t k = std::min(n, cap > tx_q_.size() ? cap - tx_q_.size() : 0);
        tx_q_.insert(tx_q_.end(), x, x + k);
        return k;
    }
    size_t tx_queued() { std::lock_guard<std::mutex> g(mu_); return tx_q_.size(); }
    long long underruns() const { return underruns_; }
    long long mic_packets() const { return mic_packets_; }
    long long heard() const { return heard_; }     // packets of any kind from the radio

private:
#if defined(_WIN32)
    SOCKET S() const { return (SOCKET)sock_; }
#else
    int S() const { return (int)sock_; }
#endif
    long long sock_ = -1;
    sockaddr_in to_{};
    std::thread th_;
    std::atomic<bool> stop_{false}, failed_{false};
    std::mutex mu_;      // the receiver's settings
    std::mutex send_mu_; // the socket's sends and the sequence numbers
    uint32_t seq_gen_ = 0, seq_rx_ = 0, seq_tx_ = 0, seq_hp_ = 0, seq_iq_ = 0;
    // (under mu_)
    bool rx_on_ = false, tx_on_ = false, keyed_ = false;
    double rx_rate_ = 192000, rx_freq_ = 0, tx_freq_ = 0;
    double owed_ = 0;                  // TX points owed to the radio (its mic clock)
    std::chrono::steady_clock::time_point last_real_{};    // the last waveform point sent
    IqFn rx_fn_;
    std::deque<std::complex<float>> tx_q_;
    std::atomic<bool> pa_{false};
    std::atomic<int> tx_ant_{1}, drive_{0};
    std::atomic<long long> underruns_{0}, mic_packets_{0}, heard_{0};
    std::atomic<double> rx_gain_{31};
    std::atomic<int> antenna_{1};
    std::atomic<long long> packets_{0};

    static std::string strip(const std::string& uri) {
        std::string s = uri.rfind("ip:", 0) == 0 ? uri.substr(3) : uri;
        size_t c = s.find(':');
        return c == std::string::npos ? s : s.substr(0, c);
    }

    // a UDP socket, and the radio at uri ("", "A.B.C.D" or "ip:A.B.C.D"; empty:
    // the first that answers discovery) found and free; then started
    bool open(const std::string& uri) {
#if defined(_WIN32)
        WSADATA w;
        WSAStartup(MAKEWORD(2, 2), &w);
#endif
        sock_ = (long long)socket(AF_INET, SOCK_DGRAM, 0);
        int one = 1;
        setsockopt(S(), SOL_SOCKET, SO_BROADCAST, (const char*)&one, sizeof one);
        int big = 4 << 20;
        setsockopt(S(), SOL_SOCKET, SO_RCVBUF, (const char*)&big, sizeof big);
        sockaddr_in any{};
        any.sin_family = AF_INET;
        if (bind(S(), (const sockaddr*)&any, sizeof any) != 0) { error = "HPSDR: no UDP socket"; close_socket(); return false; }
        bool busy = false;
        if (!discover(strip(uri), &busy)) { close_socket(); return false; }
        if (busy) { error = "HPSDR " + ip + " is in use by another program -- close it first"; close_socket(); return false; }
        avm_logf("HPSDR %s at %s: protocol 2, firmware %d.%d\n", board.c_str(), ip.c_str(), firmware / 10, firmware % 10);
        // piHPSDR's start-up order, and its pauses
        general();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));     // "let FPGA digest the port numbers"
        rx_specific();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        tx_specific();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        high_priority();                   // (not running yet: no receiver)
        th_ = std::thread([this, sink = log_sink()] {
            log_sink() = sink;
#if defined(__linux__)
            pthread_setname_np(pthread_self(), "hpsdr2");
#endif
            run();
        });
        return true;
    }

    void close() {
        if (sock_ == -1) return;
        stop_ = true;
        if (th_.joinable()) th_.join();
        {
            std::lock_guard<std::mutex> g(mu_);
            rx_on_ = tx_on_ = keyed_ = false;
            rx_fn_ = nullptr;
            tx_q_.clear();
        }
        general();                         // PA off
        for (int i = 0; i < 3; ++i) {      // stopped now (the watchdog would, anyway)
            high_priority();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        close_socket();
    }

    void close_socket() {
        if (sock_ == -1) return;
#if defined(_WIN32)
        closesocket((SOCKET)sock_);
        WSACleanup();
#else
        ::close((int)sock_);
#endif
        sock_ = -1;
    }

    bool discover(const std::string& host, bool* busy) {
        unsigned char pkt[60] = {0, 0, 0, 0, 0x02};
        sockaddr_in d{};
        d.sin_family = AF_INET;
        d.sin_port = htons(GENERAL_PORT);
        if (!host.empty()) {
            d.sin_addr.s_addr = inet_addr(host.c_str());
            sendto(S(), (const char*)pkt, sizeof pkt, 0, (const sockaddr*)&d, sizeof d);
        }
        d.sin_addr.s_addr = htonl(INADDR_BROADCAST);
        sendto(S(), (const char*)pkt, sizeof pkt, 0, (const sockaddr*)&d, sizeof d);
        bool found = false;
        auto t_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(800);
        while (std::chrono::steady_clock::now() < t_end) {
            if (!readable(50)) continue;
            unsigned char b[1500];
            sockaddr_in from{};
            socklen_t fl = sizeof from;
            int n = (int)recvfrom(S(), (char*)b, sizeof b, 0, (sockaddr*)&from, &fl);
            if (n < 14 || ntohs(from.sin_port) != GENERAL_PORT || b[0] || b[1] || b[2] || b[3] || (b[4] != 2 && b[4] != 3))
                continue;
            std::string a = inet_ntoa(from.sin_addr);
            if (!host.empty() && a != host && found) continue;      // the one asked for, if it answers
            to_ = from;
            ip = a;
            *busy = b[4] == 3;
            board_id = b[11];
            firmware = b[13];
            board = board_name(board_id);
            found = true;
            if (host.empty() || a == host) break;
        }
        if (found) return true;
        error = "HPSDR: no protocol 2 radio answered on the network" + (host.empty() ? std::string() : " at " + host) +
                " -- check it's on and connected";
        return false;
    }

    bool readable(int ms) {
        fd_set fs;
        FD_ZERO(&fs);
        FD_SET(S(), &fs);
        timeval tv{ms / 1000, (ms % 1000) * 1000};
        return select((int)sock_ + 1, &fs, nullptr, nullptr, &tv) > 0;
    }

    static void be32(unsigned char* p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
    static void be16(unsigned char* p, unsigned v) { p[0] = (v >> 8) & 0xFF; p[1] = v & 0xFF; }

    void send(unsigned char* b, size_t n, uint32_t& seq, int port) {
        std::lock_guard<std::mutex> g(send_mu_);
        if (sock_ == -1) return;
        be32(b, seq++);
        sockaddr_in d = to_;
        d.sin_port = htons(port);
        sendto(S(), (const char*)b, (int)n, 0, (const sockaddr*)&d, sizeof d);
    }

    void general() {
        unsigned char b[60] = {};
        b[37] = 0x08;                      // frequencies as phase words
        b[38] = 0x01;                      // hardware watchdog on
        b[58] = pa_ && tx_on_now() ? 0x01 : 0x00;     // PA: only when asked for, and transmitting
        b[59] = orion2() ? 0x03 : 0x01;    // filter board words: Alex0 (and Alex1)
        send(b, sizeof b, seq_gen_, GENERAL_PORT);
    }

    bool tx_on_now() { std::lock_guard<std::mutex> g(mu_); return tx_on_; }

    void rx_specific() {
        unsigned char b[1444] = {};
        double rate;
        bool on;
        {
            std::lock_guard<std::mutex> g(mu_);
            rate = rx_rate_;
            on = rx_on_;
        }
        const int k = ddc();
        b[4] = (unsigned char)adcs();
        if (on) b[7] = (unsigned char)(1 << k);          // the DDC on
        b[17 + 6 * k] = 0;                               // its ADC: ADC0
        be16(b + 18 + 6 * k, (unsigned)(rate / 1000));   // kS/s
        b[22 + 6 * k] = 24;                              // bits per sample
        send(b, sizeof b, seq_rx_, RX_SPECIFIC_PORT);
    }

    void tx_specific() {
        unsigned char b[60] = {};
        b[4] = 1;                          // one DAC
        b[58] = 31;                        // ADC1, ADC0 attenuation during TX: full
        b[59] = 31;
        send(b, sizeof b, seq_tx_, TX_SPECIFIC_PORT);
    }

    // run while a receiver or the transmitter is on (it streams only then);
    // MOX while keyed (see send_iq)
    void high_priority() {
        double rxf, txf;
        bool run, rx, tx, mox;
        {
            std::lock_guard<std::mutex> g(mu_);
            rx = rx_on_;
            tx = tx_on_;
            mox = keyed_;
            rxf = rx ? rx_freq_ : tx_freq_;    // (an unused side follows the other)
            txf = tx ? tx_freq_ : rx_freq_;
            run = rx || tx;
        }
        const bool pa = pa_ && tx;
        unsigned char b[1444] = {};
        b[4] = (run ? 0x01 : 0x00) | (mox ? 0x02 : 0x00);   // bit 0 run, bit 1 MOX
        const uint32_t rxph = (uint32_t)std::llround(rxf * 4294967296.0 / CLOCK_HZ);
        const uint32_t txph = (uint32_t)std::llround(txf * 4294967296.0 / CLOCK_HZ);
        be32(b + 9, rxph);                 // DDC0 (BRICK-style boards switch filters from it)
        if (ddc() == 2) be32(b + 17, rxph);    // DDC2
        be32(b + 329, txph);               // DUC
        b[345] = tx ? (unsigned char)drive_.load() : 0;     // TX drive
        const uint32_t rx_ant = alex::TX_ANTENNA_1 << (antenna_ - 1);
        const uint32_t tx_ant = alex::TX_ANTENNA_1 << (tx_ant_ - 1);
        // Alex0: the antenna relays carry the RX antenna, the TX one while keyed
        uint32_t alex0 = mox || !rx ? tx_ant : rx_ant, alex1 = 0;
        if (orion2()) {
            // the RX band-pass by the receive frequency, the TX low-pass by the TX one
            alex0 |= alex::bpf(rxf) | alex::lpf(txf);
            alex1 = alex::bpf(0) | tx_ant | alex::lpf(txf);     // ADC1: unused, bypassed
            if (pa) alex1 |= alex::TX_RELAY;
            if (mox) alex1 |= alex::GND_ON_TX;
        } else {
            // older boards: the RX path goes through the TX low-pass on ANT1-3,
            // so it follows the RX frequency until keyed
            alex0 |= alex::hpf(rxf) | alex::lpf(mox ? txf : rxf);
        }
        if (mox && pa) alex0 |= alex::TX_RELAY;
        be32(b + 1432, alex0);
        be32(b + 1428, alex1);
        b[1442] = 31;                      // ADC1: unused, full attenuation
        b[1443] = (unsigned char)(mox && pa ? 31 : attenuation());     // ADC0 (full while the PA's keyed)
        send(b, sizeof b, seq_hp_, HIGH_PRIORITY_PORT);
    }

    // one TX IQ packet: the queue's next 240 points (zeros when short). MOX
    // while there's waveform, held MOX_HANG_S through a gap; a change goes
    // out at once in a high-priority packet
    void send_iq(std::chrono::steady_clock::time_point now) {
        std::complex<float> pts[TX_POINTS] = {};
        size_t got = 0;
        bool change = false, keyed;
        {
            std::lock_guard<std::mutex> g(mu_);
            if (!tx_on_) return;
            got = std::min(tx_q_.size(), (size_t)TX_POINTS);
            for (size_t i = 0; i < got; ++i) pts[i] = tx_q_[i];
            tx_q_.erase(tx_q_.begin(), tx_q_.begin() + got);
            if (got) last_real_ = now;
            if (keyed_ && got < (size_t)TX_POINTS) ++underruns_;
            bool want = got > 0 || (keyed_ && now - last_real_ < std::chrono::duration<double>(MOX_HANG_S));
            change = want != keyed_;
            keyed_ = want;
            keyed = keyed_;
        }
        if (change) high_priority();
        if (!keyed) return;                // (unkeyed: nothing to send)
        unsigned char b[4 + 6 * TX_POINTS] = {};
        for (int i = 0; i < TX_POINTS; ++i) {
            // I then Q (see the top)
            int32_t iv = (int32_t)std::lround(std::max(-1.0f, std::min(1.0f, pts[i].real())) * 8388607.0f);
            int32_t qv = (int32_t)std::lround(std::max(-1.0f, std::min(1.0f, pts[i].imag())) * 8388607.0f);
            unsigned char* o = b + 4 + 6 * i;
            o[0] = (unsigned char)(iv >> 16); o[1] = (unsigned char)(iv >> 8); o[2] = (unsigned char)iv;
            o[3] = (unsigned char)(qv >> 16); o[4] = (unsigned char)(qv >> 8); o[5] = (unsigned char)qv;
        }
        send(b, sizeof b, seq_iq_, TX_IQ_PORT);
    }

    void run() {
        const float scale = 1.0f / 32768.0f;      // 16-bit full scale (see the top)
        auto now = std::chrono::steady_clock::now();
        auto last_data = now, last_push = now, last_overload = now - std::chrono::seconds(10);
        auto last_hp = now, last_spec = now, last_gen = now, last_mic = now, last_pace = now, last_any = now;
        bool have_seq = false, fresh = true, rx_was = false;
        uint32_t last_seq = 0;
        long long gaps = 0;
        std::vector<std::complex<float>> batch;
        batch.reserve(8192);
        unsigned char b[2048];
        while (!stop_) {
            now = std::chrono::steady_clock::now();
            // the repeats (and the watchdog's food)
            if (now - last_hp >= std::chrono::milliseconds(100)) { high_priority(); last_hp = now; }
            if (now - last_spec >= std::chrono::milliseconds(200)) { rx_specific(); tx_specific(); last_spec = now; }
            if (now - last_gen >= std::chrono::milliseconds(800)) { general(); last_gen = now; }
            bool rx, tx;
            double rate;
            {
                std::lock_guard<std::mutex> g(mu_);
                rx = rx_on_;
                tx = tx_on_;
                rate = rx_rate_;
                if (!tx) owed_ = 0;
            }
            // TX pacing without mic packets (none for 200 ms): this PC's clock
            if (tx && now - last_mic > std::chrono::milliseconds(200)) {
                double owe;
                {
                    std::lock_guard<std::mutex> g(mu_);
                    owed_ += std::chrono::duration<double>(now - last_pace).count() * TX_RATE;
                    owe = owed_;
                }
                for (; owe >= TX_POINTS; owe -= TX_POINTS) send_iq(now);
                std::lock_guard<std::mutex> g(mu_);
                owed_ = std::min(owe, 4.0 * TX_POINTS);
            }
            last_pace = now;
            if (tx && heard_ > 0 && now - last_any > std::chrono::seconds(2)) {
                avm_logf("ERROR: HPSDR %s %s stopped responding (nothing for 2 s) -- TX stopped\n", board.c_str(), ip.c_str());
                break;
            }
            if (rx && !rx_was) { fresh = true; have_seq = false; batch.clear(); last_data = now; }
            rx_was = rx;
            if (!readable(10)) {
                if (rx && packets_ && now - last_data > std::chrono::seconds(2)) {
                    avm_logf("ERROR: HPSDR %s %s stopped sending IQ (nothing for 2 s) -- RX stopped\n",
                             board.c_str(), ip.c_str());
                    break;
                }
                continue;
            }
            while (readable(0)) {
                sockaddr_in from{};
                socklen_t fl = sizeof from;
                int n = (int)recvfrom(S(), (char*)b, sizeof b, 0, (sockaddr*)&from, &fl);
                if (n <= 0 || from.sin_addr.s_addr != to_.sin_addr.s_addr) continue;
                const int port = ntohs(from.sin_port);
                last_any = now;
                ++heard_;
                if (port == MIC_FROM_RADIO) {
                    // 64 mic samples at 48 kS/s: 256 TX points owed at 192 kS/s
                    ++mic_packets_;
                    last_mic = now;
                    if (!tx) continue;
                    double owe;
                    {
                        std::lock_guard<std::mutex> g(mu_);
                        owed_ += 4.0 * 64;
                        owe = owed_;
                    }
                    for (; owe >= TX_POINTS; owe -= TX_POINTS) send_iq(now);
                    std::lock_guard<std::mutex> g(mu_);
                    owed_ = owe;
                    continue;
                }
                if (port == STATUS_FROM_RADIO) {
                    if (n > 5 && (b[5] & 0x01) && now - last_overload > std::chrono::seconds(5)) {
                        last_overload = now;
                        avm_logf("HPSDR: ADC overload -- lower the RX gain (more attenuation)\n");
                    }
                    continue;
                }
                if (port != DDC0_FROM_RADIO + ddc() || n < 16) continue;
                const int pts = b[14] << 8 | b[15];
                if (pts <= 0 || n < 16 + 6 * pts) continue;
                ++packets_;
                last_data = now;
                if (!rx) continue;
                uint32_t seq = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
                if (have_seq && seq != last_seq + 1) {
                    uint32_t missing = seq - last_seq - 1;
                    if (missing > 0 && missing < 1000) {
                        gaps += missing;
                        avm_logf("[hpsdr] %u packet(s) lost on the network -- filled with silence\n", missing);
                        batch.insert(batch.end(), (size_t)missing * pts, std::complex<float>(0, 0));
                    }
                }
                have_seq = true;
                last_seq = seq;
                for (int i = 0; i < pts; ++i) {
                    const unsigned char* s = b + 16 + 6 * i;
                    int32_t iv = (int32_t)((uint32_t)s[0] << 24 | (uint32_t)s[1] << 16 | (uint32_t)s[2] << 8) >> 8;
                    int32_t qv = (int32_t)((uint32_t)s[3] << 24 | (uint32_t)s[4] << 16 | (uint32_t)s[5] << 8) >> 8;
                    batch.emplace_back(iv * scale, qv * scale);
                }
                if (batch.size() >= 16384) break;
            }
            // handed over every ~20 ms, not per packet (as hpsdr1.h: each hand-over
            // wakes the receiver for a decode attempt)
            if (!batch.empty() && (batch.size() >= (size_t)(rate / 50) || now - last_push > std::chrono::milliseconds(20))) {
                last_push = now;
                std::lock_guard<std::mutex> g(mu_);
                if (rx_on_ && rx_fn_) rx_fn_(batch.data(), batch.size(), fresh);
                fresh = false;
                batch.clear();
            }
        }
        if (gaps) avm_logf("HPSDR: %lld packet(s) lost on the network in all\n", gaps);
        failed_ = true;
        std::lock_guard<std::mutex> g(mu_);
        if (rx_on_ && rx_fn_) rx_fn_(nullptr, 0, false);    // (the receiver: the radio stopped)
        tx_on_ = keyed_ = false;
        tx_q_.clear();
    }
};

// ---------------------------------------------------------------- receiving
class RxSource : public sdr::RadioIn {
public:
    // want_rate: the lowest rate wanted (the smallest of 48-1536 kS/s at or above is used);
    // antenna: "ANT1".."ANT3" or "1".."3" ("": ANT1)
    bool open(const std::string& uri, double freq_hz, double want_rate, double gain_db, const std::string& antenna,
              const std::string& gain_file, const std::string& freq_offset_file) {
        freq_ = freq_hz;
        rate = RATES[5];
        for (double r : RATES)
            if (r >= want_rate) { rate = r; break; }
        radio_ = Radio::get(uri, &error);
        if (!radio_) return false;
        radio_->set_antenna(parse_antenna(antenna));
        radio_->set_rx_gain(gain_db);
        radio_->attach_rx(rate, freq_, [this](const std::complex<float>* p, size_t n, bool) {
            // (the radio's thread, under its lock)
            std::lock_guard<std::mutex> g(mu_);
            if (!p) failed_ = true;
            else { q_.insert(q_.end(), p, p + n); got_ = true; }
            cv_.notify_all();
        });
        attached_ = true;
        {
            std::unique_lock<std::mutex> lk(mu_);
            cv_.wait_for(lk, std::chrono::seconds(3), [this] { return got_ || failed_; });
        }
        if (!got_) {
            error = "HPSDR " + radio_->board + " " + radio_->ip + " sent no IQ within 3 s";
            close();
            return false;
        }
        avm_logf("HPSDR RX active: %s at %s (protocol 2, DDC%d) freq=%.4fMHz rate=%g kS/s ANT%d attenuator %d dB\n",
                 radio_->board.c_str(), radio_->ip.c_str(), radio_->ddc(), freq_ / 1e6, rate / 1e3, radio_->antenna(),
                 radio_->attenuation());
        if (!gain_file.empty()) gain_watch_.reset(new sdr::FileWatcher(gain_file, [this](double db) { set_gain(db); }));
        if (!freq_offset_file.empty())
            offset_watch_.reset(new sdr::FileWatcher(freq_offset_file, [this](double hz) { set_freq_offset(hz); }));
        return true;
    }

    long read(std::vector<std::complex<float>>& out) override {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait_for(lk, std::chrono::milliseconds(500), [this] { return !q_.empty() || failed_ || stop_; });
        if (q_.empty()) {
            out.clear();
            return failed_ || stop_ ? -1 : 0;
        }
        out.swap(q_);
        q_.clear();
        return (long)out.size();
    }

    void set_gain(double db) override {
        if (!radio_) return;
        radio_->set_rx_gain(db);
        avm_logf("HPSDR attenuator %d dB\n", radio_->attenuation());
    }
    void set_freq_offset(double hz) override {
        if (hz == offset_ || !radio_) return;
        offset_ = hz;
        radio_->set_rx_freq(freq_ + hz);
        avm_logf("RX frequency offset %+.0f kHz\n", hz / 1e3);
    }

    void close() {
        if (closed_) return;
        closed_ = true;
        gain_watch_.reset();
        offset_watch_.reset();
        stop_ = true;
        cv_.notify_all();
        if (radio_ && attached_) radio_->detach_rx();
        radio_.reset();         // (the last user closes the radio)
    }
    ~RxSource() override { close(); }

    static int parse_antenna(std::string s) {
        for (auto& c : s) c = (char)std::toupper((unsigned char)c);
        if (s.rfind("ANT", 0) == 0) s = s.substr(3);
        return s == "2" ? 2 : s == "3" ? 3 : 1;
    }

private:
    std::shared_ptr<Radio> radio_;
    double freq_ = 0, offset_ = 0;
    std::mutex mu_;
    std::condition_variable cv_;
    std::vector<std::complex<float>> q_;
    std::atomic<bool> stop_{false};
    bool got_ = false, failed_ = false, closed_ = false, attached_ = false;
    std::unique_ptr<sdr::FileWatcher> gain_watch_, offset_watch_;
};

// ---------------------------------------------------------------- transmitting
class TxSink {
public:
    double rate = TX_RATE;
    std::string error;

    // pa: the ANAN's PA on (off: no RF at the antenna jacks); antenna "ANT1".."ANT3"
    bool open(const std::string& uri, double freq_hz, double gain_db, const std::string& gain_file, bool pa,
              const std::string& antenna) {
        set_gain(gain_db);
        radio_ = Radio::get(uri, &error);
        if (!radio_) return false;
        radio_->set_drive(drive_);
        radio_->attach_tx(freq_hz, pa, RxSource::parse_antenna(antenna));
        attached_ = true;
        long long p0 = radio_->heard();
        for (int i = 0; i < 150 && radio_->heard() == p0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (radio_->heard() == p0) {
            error = "HPSDR " + radio_->ip + " sent nothing back -- is it on?";
            close();
            return false;
        }
        u0_ = radio_->underruns();
        avm_logf("HPSDR TX: %s at %s (protocol 2), %.4f MHz, 192 kS/s, drive %d/255 (at most %d, ~30 W), ANT%d, PA %s%s\n",
                 radio_->board.c_str(), radio_->ip.c_str(), freq_hz / 1e6, drive_, MAX_DRIVE, radio_->tx_antenna(),
                 pa ? "ON" : "off", pa ? "" : " (no RF at the antenna jacks)");
        if (!radio_->mic_packets())
            avm_logf("HPSDR TX: no mic packets from the radio yet -- paced by this PC's clock until they come\n");
        if (!gain_file.empty()) watch_.reset(new sdr::FileWatcher(gain_file, [this](double g) {
            set_gain(g);
            avm_logf("HPSDR TX drive %d/255\n", drive_);
        }));
        return true;
    }

    int drive() const { return drive_; }
    // the gain: the drive level, linear in amplitude (0 dB = MAX_DRIVE; see the top)
    void set_gain(double db) {
        db = std::min(0.0, db);
        drive_ = (int)std::lround(std::max(0.0, std::min((double)MAX_DRIVE, MAX_DRIVE * std::pow(10.0, db / 20.0))));
        if (radio_) radio_->set_drive(drive_);
    }

    // queued for the radio; blocks while more than TX_LEAD_S is waiting
    void write(const std::complex<float>* x, size_t n) {
        for (size_t i = 0; i < n && !closed_ && radio_->running();) {
            size_t k = radio_->tx_push(x + i, n - i);
            i += k;
            if (!k) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    // false once the radio has stopped (nothing back from it)
    bool ok() const { return radio_ && radio_->running(); }

    // everything queued sent
    void drain() {
        for (int i = 0; i < 400 && radio_ && radio_->running() && radio_->tx_queued(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    void close() {
        if (closed_) return;
        closed_ = true;
        watch_.reset();
        if (radio_ && attached_) {
            radio_->detach_tx();
            avm_logf("HPSDR TX: unkeyed, %lld underrun packet(s)\n", radio_->underruns() - u0_);
        }
        radio_.reset();         // (the last user closes the radio)
    }
    ~TxSink() { close(); }

private:
    std::shared_ptr<Radio> radio_;
    int drive_ = 0;
    bool closed_ = false, attached_ = false;
    long long u0_ = 0;
    std::unique_ptr<sdr::FileWatcher> watch_;
};

}  // namespace hpsdr2
