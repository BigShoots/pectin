#pragma once
#include "extension.hpp"
#include "queue.hpp"
#include <algorithm>
#include <atomic>
#include <cassert>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <vector>

// A card and its controller at register level, and the driver's side of the
// queue on top of them. Addresses are pointers. Time is virtual.
namespace model {

using namespace pectin::sdhci;

constexpr unsigned sector = 512;

struct Machine {
    std::recursive_mutex mutex;
    std::atomic<uint64_t> time{0};

    // Controller
    uint32_t raised = 0, status_mask = ~0u, signal_mask = 0, argument = 0, block = 0, response = 0;
    uint32_t host_control = 0, config = 0, control = 0, queue_status = 0, status_enable = 0, signal_enable = 0;
    uint32_t completed = 0, list_low = 0, list_high = 0, address = 0, poll_timer = 0x1000;
    std::vector<uint8_t> input, output;

    // Card
    struct Task {
        bool active;
        uint64_t lba;
        uint32_t blocks;
        bool write;
        const cq::Piece *pieces;
    } tasks[cq::slots]{};
    uint32_t inside = 0;                    // tasks the card still knows
    bool queue_mode = false, removed = false;
    uint8_t general[2 * card::page]{}, power[card::page]{}, performance[card::page]{};
    std::vector<uint8_t> media;

    // Faults
    uint32_t stuck = 0;                     // slots that never finish
    int fail_in = -1;                       // the task after this many ends with an error
    uint32_t error = 0x00200000;            // data CRC
    bool deaf = false;                      // stops answering when the error happens
    bool halts = true, aborts = true, leaves = true;
    unsigned most_reads = 0, most_writes = 0, finished = 0, last_slot = 0;
    bool out_of_order = false;

    explicit Machine(unsigned sectors = 8192) : media(size_t(sectors) * sector) {
        const auto put = [&](unsigned at, uint32_t v, unsigned n) { while (n--) general[at++] = uint8_t(v), v >>= 8; };
        put(2, 112, 2);
        general[4] = 2;
        put(16, 1, 2), put(56, 64, 2), general[58] = 1, put(60, 1 << 18, 4);
        put(64, 2, 2), general[106] = 1, put(108, 2 << 18, 4);
        power[card::power_status] = 0x10;
        performance[card::cache_support] = 1;
        performance[card::queue_depth] = 31;
    }

    // The controller latches the queue's event for as long as it lasts.
    void latch() { if (queue_status & status_enable) raised |= cq::queue_event; }
    uint32_t interrupt() const {
        uint32_t v = raised;
        if (v & 0xffff0000) v |= 0x8000;
        return v & status_mask;
    }
    bool line() const { return interrupt() & signal_mask; }

    uint32_t rd32(uint32_t at) {
        std::lock_guard lock(mutex);
        latch();
        switch (at) {
        case command::response: return response;
        case command::response + 4: case command::response + 8: case command::response + 12: return 0;
        case command::present: return 0;
        case command::interrupt: return interrupt();
        case command::data: {
            assert(input.size() >= 4);
            uint32_t v;
            memcpy(&v, input.data(), 4);
            input.erase(input.begin(), input.begin() + 4);
            if (input.empty()) raised |= command::finished;
            return v;
        }
        case cq::host_control: return host_control;
        case cq::config: return config;
        case cq::control: return control;
        case cq::status: return queue_status & status_enable;
        case cq::completed: return completed;
        case cq::error_task: return 0;
        default: assert(!"register"); return 0;
        }
    }

    void wr32(uint32_t at, uint32_t v) {
        std::lock_guard lock(mutex);
        switch (at) {
        case command::block: block = v; break;
        case command::argument: argument = v; break;
        case command::issue: run(v); break;
        case command::data:
            output.insert(output.end(), reinterpret_cast<uint8_t *>(&v), reinterpret_cast<uint8_t *>(&v) + 4);
            if (output.size() == card::page) written();
            break;
        case command::interrupt: raised &= ~v; break;
        case cq::status_mask: status_mask = v; break;
        case cq::signal_mask: signal_mask = v; break;
        case cq::host_control: host_control = v; break;
        case cq::config:
            // Nothing else may change while the queue is on.
            assert(!(config & cq::enabled) || !(v & cq::enabled) || v == config);
            config = v;
            if (!(v & cq::enabled)) {
                poll_timer = 0x1000;
                for (auto &t : tasks) t.active = false;
            }
            break;
        case cq::control:
            control = v & cq::halted && !halts ? control : v & cq::halted;
            assert(!(v & cq::clear_all) || control & cq::halted || !halts);
            if (v & cq::clear_all && control & cq::halted)
                for (auto &t : tasks) t.active = false;
            break;
        case cq::status: queue_status &= ~v; break;
        case cq::status_enable: status_enable = v; break;
        case cq::signal_enable: signal_enable = v; break;
        case cq::coalescing: assert(!v); break;
        case cq::list_low: assert(!(v & 1023)); list_low = v; break;
        case cq::list_high: list_high = v; break;
        case cq::doorbell: ring(v); break;
        case cq::completed: completed &= ~v; break;
        case cq::poll_timer: assert(config & cq::enabled); poll_timer = v; break;
        case cq::card_address: address = v; break;
        default: assert(!"register");
        }
    }

    bool answers() const { return !removed && !deaf; }

    void run(uint32_t v) {
        const unsigned index = v >> 24 & 63;
        // Single commands wait until the queue is halted.
        assert(!(config & cq::enabled) || control & cq::halted || !halts);
        if (!answers()) { raised |= 0x00010000; return; }   // no response
        response = 0x900;
        raised |= command::complete;
        switch (index) {
        case 12: raised |= command::finished; break;
        case 13: break;
        case 43:
            assert((argument & 15) == 1 && queue_mode);
            if (!aborts) { raised = 0x00010000; return; }
            inside = 0;
            raised |= command::finished;
            break;
        case 48: {
            const auto *from = registers();
            const unsigned offset = argument >> 9 & 511, bytes = (argument & 511) + 1;
            assert(offset + bytes <= card::page);
            input.assign(card::page, 0xee);
            memcpy(input.data(), from + offset, bytes);
            raised |= command::readable;
            break;
        }
        case 49:
            assert((v & 0x10) == 0 && !(argument & 511) && !running());
            output.clear();
            raised |= command::writable;
            break;
        default: assert(!"command");
        }
    }

    bool running() const { return std::any_of(tasks, tasks + cq::slots, [](auto &t) { return t.active; }); }

    uint8_t *registers() {
        const unsigned function = argument >> 27 & 15, page = argument >> 18 & 255;
        assert(!(argument >> 31));
        if (function == 0) return general + page * card::page;
        assert(!page && (function == 1 || function == 2));
        return function == 1 ? power : performance;
    }

    virtual void changed(uint8_t *set, unsigned offset, uint8_t value) {
        set[offset] = value;
        if (set == performance && offset == card::queue_enable) {
            if (!value && !leaves) { set[offset] = 1; return; }
            assert(value || !inside);
            queue_mode = value;
        }
    }

    void written() {
        changed(registers(), argument >> 9 & 511, output[0]);
        raised |= command::finished;
    }

    void ring(uint32_t bits) {
        assert(config == (cq::enabled | cq::wide_tasks) && !(control & cq::halted) && queue_mode);
        assert(poll_timer == 0x4000 && address == 0x1234 && (host_control & 0x18) == 0x18 && block == 0x7200);
        const auto *list = reinterpret_cast<const cq::Slot *>(uint64_t(list_high) << 32 | list_low);
        for (unsigned i = 0; i < cq::slots; ++i) {
            if (!(bits >> i & 1)) continue;
            const auto &s = list[i];
            assert(!tasks[i].active && (s.task & 0xffff & ~0x1000) == 0x2f && s.link == 0x31 && !s.zero && !s.reserved);
            tasks[i] = {true, s.task >> 32, uint32_t(s.task >> 16 & 0xffff), !(s.task & 0x1000),
                        reinterpret_cast<const cq::Piece *>(uint64_t(s.high) << 32 | s.low)};
            inside |= 1u << i;
        }
        unsigned reads = 0, writes = 0;
        for (auto &t : tasks) if (t.active) ++(t.write ? writes : reads);
        most_reads = std::max(most_reads, reads);
        most_writes = std::max(most_writes, writes);
        assert(writes <= 1);
    }

    // Finish one task, as `pick` chooses.
    void step(unsigned pick) {
        std::lock_guard lock(mutex);
        if (removed || control & cq::halted || !(config & cq::enabled)) return;
        std::vector<unsigned> ready;
        for (unsigned i = 0; i < cq::slots; ++i) if (tasks[i].active && !(stuck >> i & 1)) ready.push_back(i);
        if (ready.empty()) return;
        const unsigned slot = ready[pick % ready.size()];
        auto &t = tasks[slot];
        if (!fail_in) {
            fail_in = -1;
            deaf = deaf_after;
            raised |= error;
            completed |= 1u << slot;   // must not be believed
            queue_status |= cq::task_done;
            return;
        }
        if (fail_in > 0) --fail_in;
        size_t at = t.lba * sector, left = size_t(t.blocks) * sector;
        for (const auto *p = t.pieces;; ++p) {
            assert((p->control & 0xffff & ~2u) == 0x21 && !p->zero);
            const size_t bytes = p->control >> 16 ? p->control >> 16 : 65536;
            auto *memory = reinterpret_cast<uint8_t *>(uint64_t(p->high) << 32 | p->low);
            assert(bytes <= left);
            if (t.write) memcpy(&media[at], memory, bytes);
            else memcpy(memory, &media[at], bytes);
            at += bytes;
            left -= bytes;
            if (p->control & 2) break;
        }
        assert(!left);
        t.active = false;
        inside &= ~(1u << slot);
        completed |= 1u << slot;
        queue_status |= cq::task_done;
        out_of_order |= slot < last_slot && finished;
        last_slot = slot;
        ++finished;
        latch();
    }
    bool deaf_after = false;

    void pull() {
        std::lock_guard lock(mutex);
        removed = true;
    }
};

struct Host {
    Machine &m;
    uint32_t address() const { return 0x12340000; }
    void reset() { std::lock_guard lock(m.mutex); m.raised = 0; m.input.clear(); }
    bool available(unsigned) { return true; }
    void inhibited(unsigned) {}
    void busy_expired(unsigned) {}
    void recover() { reset(); }
    uint32_t poll(command::Event event, uint64_t budget, unsigned) {
        const auto now = m.rd32(command::interrupt);
        if (now & (event | command::error)) return now;
        m.time += budget;
        return 0;
    }
    void receive(uint8_t *bytes, unsigned count) {
        for (unsigned i = 0; i < count; i += 4) {
            const uint32_t v = m.rd32(command::data);
            memcpy(bytes + i, &v, 4);
        }
    }
    void send(const uint8_t *bytes, unsigned count) {
        for (unsigned i = 0; i < count; i += 4) {
            uint32_t v;
            memcpy(&v, bytes + i, 4);
            m.wr32(command::data, v);
        }
    }
    bool command(unsigned index, uint32_t parameter, uint32_t flags, uint32_t *reply) {
        return command::execute(m, *this, {index, parameter, flags}, reply, nullptr);
    }
    bool data(command::Request request, uint32_t *reply, uint8_t *payload) {
        return command::execute(m, *this, request, reply, payload);
    }
    void (*quiet)(void *) = nullptr;
    void *context = nullptr;
    void single() { quiet(context); }
    template<class Ready>
    bool wait(uint64_t limit, Ready ready) {
        const uint64_t end = m.time + limit;
        while (!ready()) {
            if (m.time >= end) return false;
            m.time += 100;
        }
        return true;
    }
};

struct Work : queue::Request {
    uint8_t *memory = nullptr;
    std::atomic<unsigned> completions{0};
    uint64_t began = 0, ended = 0;
    void (*then)(void *, Work &) = nullptr;
    void *context = nullptr;
};

// What the driver does around the queue, with the parts that need the kernel
// replaced. `Threads` supplies the locks and the worker.
template<class Threads>
struct Port : Threads {
    static constexpr uint32_t task_blocks = 1024;
    Machine &m;
    Host host;
    card::Functions functions;
    alignas(1024) cq::Slot list[cq::slots]{};
    cq::Piece tables[cq::slots][128]{};
    cq::Event events{};
    bool listening = false;
    int activity = 0;
    unsigned stops = 0, restarts = 0, retries = 0, abandoned = 0;
    std::atomic<unsigned> completed{0};
    bool online = true, foreign = false;

    explicit Port(Machine &machine) : m(machine), host{machine} {
        host.context = this;
        host.quiet = [](void *p) { static_cast<Port *>(p)->unlisten(); };
    }
    uint64_t now() const { return m.time; }

    void unlisten() {
        std::lock_guard guard(this->irq);
        listening = false;
        cq::unlisten(m, 0);
    }
    void interrupt() {
        std::lock_guard guard(this->irq);
        std::lock_guard machine(m.mutex);
        m.latch();
        for (unsigned times = 0; m.line(); ++times) {
            assert(listening && times < 3);     // else it would never stop
            const auto event = cq::acknowledge(m, m.rd32(command::interrupt));
            events.done |= event.done;
            if (event.failed) {
                events.failed = true;
                cq::unlisten(m, 0);
                listening = false;
            }
            if (event.done || event.failed) this->signal();
        }
    }
    cq::Event take() {
        std::lock_guard guard(this->irq);
        const auto event = events;
        events = {};
        return event;
    }
    bool admits(const queue::Request &) const { return !foreign; }
    void active(bool on) {
        activity += on ? 1 : -1;
        assert(activity == on);
    }
    void start(unsigned slot, queue::Request &request) {
        auto &w = static_cast<Work &>(request);
        auto *at = w.memory + w.done * sector;
        const uint32_t bytes = w.running * sector, first = bytes > 1024 ? 1024 : bytes;
        const Segment segments[] = {{uint64_t(at), first}, {uint64_t(at) + first, bytes - first}};
        assert(describe(tables[slot], 128, segments, bytes > first ? 2 : 1, bytes));
        list[slot] = cq::task(w.lba + w.done, w.running, w.write, uint64_t(tables[slot]));
        m.wr32(cq::doorbell, 1u << slot);
    }
    void run() {
        cq::enable(m, uint64_t(list), host.address() >> 16);
        std::lock_guard guard(this->irq);
        events = {};
        listening = true;
        cq::listen(m, 0);
    }
    bool halt() {
        const bool ok = cq::halt(m, host, 500000);
        host.single();
        return ok;
    }
    void abandon() {
        ++abandoned;
        cq::abandon(m, host);
    }
    bool restart() {
        ++restarts;
        std::lock_guard lock(m.mutex);
        if (m.removed) return online = false;
        // Without power, the card forgets its settings and tasks.
        m.queue_mode = m.deaf = m.deaf_after = false;
        m.inside = 0;
        m.performance[card::queue_enable] = 0;
        return true;
    }
    bool stop() {
        ++stops;
        if (m.removed) {
            abandon();
            return false;
        }
        const bool answers = cq::abort(m, host);
        if (answers && card::turn(host, functions.performance, card::queue_enable, false)) return true;
        return restart();
    }
    bool retry(queue::Request &request) {
        auto &w = static_cast<Work &>(request);
        std::lock_guard lock(m.mutex);
        ++retries;
        if (m.removed) return false;
        assert(!m.queue_mode && !(m.config & cq::enabled) && !m.running() && !m.inside);
        auto *disk = &m.media[(w.lba + w.done) * sector], *memory = w.memory + w.done * sector;
        const size_t bytes = (w.blocks - w.done) * sector;
        if (w.write) memcpy(disk, memory, bytes);
        else memcpy(memory, disk, bytes);
        w.done = w.blocks;
        return true;
    }
    void complete(queue::Request &request) {
        auto &w = static_cast<Work &>(request);
        const auto then = w.then;
        w.ended = now();
        assert(w.finished);
        const auto before = w.completions++;   // its client may drop it from here on
        assert(!before);
        ++completed;
        if (then) then(w.context, w);
    }
    unsigned open(queue::Queue<Port> &q) {
        uint8_t buffer[2][card::page];
        const auto found = card::inspect(host, buffer);
        functions = found.functions;
        if (!found.tasks || !card::turn(host, functions.performance, card::queue_enable, true)) return 0;
        run();
        q.open(found.tasks);
        return found.tasks;
    }
};

} // namespace model
