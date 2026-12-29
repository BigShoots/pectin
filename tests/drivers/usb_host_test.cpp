#include "dwc2_host.hpp"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <vector>

using namespace pectin::usb::host;
using Bytes = std::vector<uint8_t>;

namespace {
Bytes pattern(size_t n, unsigned seed = 0) {
    Bytes b(n);
    for (size_t i = 0; i < n; ++i) b[i] = static_cast<uint8_t>(seed + i * 7 + i / 256);
    return b;
}

struct Request {
    Request *next{};
    uint64_t length{};
    uint64_t actual{};
    uint32_t timeout{};
    bool in{};
    uint8_t setup[8]{};
    Bytes data;
    int result = -1;
    unsigned finished{}, client{};
};

// An endpoint of a device: what it answers to each transaction.
enum class Answer { ack, nak, stall, silence, babble };
struct Endpoint {
    unsigned packet = 64;
    std::vector<Answer> script; // used up first, then `always`
    Answer always = Answer::nak;
    std::vector<Bytes> in;      // packets for the host
    Bytes out;                  // what the host sent
    std::vector<size_t> sizes;  // of its packets
    bool toggle{};
    unsigned tries{};
    std::vector<uint64_t> when; // frame of each try
};
struct Gadget {
    Speed speed = Speed::full;
    uint8_t address = 0;
    std::map<uint8_t, Endpoint> ep; // bit 7 for IN
    std::function<bool(const uint8_t *, Bytes &)> control; // false stalls
    // Control transfer under way
    uint8_t setup[8]{};
    Bytes reply, received;
    size_t sent{};
    bool refused{};
    unsigned setups{}, statuses{};
};

// The controller as seen from its registers, with a bus and a device on the other side. It checks what the manuals
// ask of the driver.
struct Bus {
    static constexpr uint32_t address = 0x3f000000;
    Bytes memory = Bytes(1 << 20);
    uint32_t data[0x1000 / 4]{};
    uint64_t time = 1000; // microseconds
    uint64_t frame_end = 0;
    uint32_t count = 0x3f00; // frames so far
    unsigned sofs{}, interrupts{}, depth{}, slept{}, used{};
    bool frozen{}; // no frames, and channels don't stop
    Gadget *gadget{};
    std::function<void()> handler;

    Bus() {
        at(reg::id) = 0x4f54280a;
        at(reg::hardware2) = 0x228ddd50; // read from a Raspberry Pi 500+
        at(reg::hardware3) = 0x0ff000e8;
        at(reg::hardware4) = 0x1ff00020;
        at(reg::reset) = bit::idle;
    }
    uint32_t &at(uint32_t offset) {
        assert(offset < sizeof data && !(offset & 3));
        return data[offset / 4];
    }
    uint32_t &ch(unsigned n, uint32_t field) { return at(reg::channel(n) + field); }

    uint32_t rd32(uint32_t offset) {
        if (offset == reg::channels) {
            uint32_t value = 0;
            for (unsigned n = 0; n < 8; ++n)
                if (ch(n, reg::ch_events) & ch(n, reg::ch_mask)) value |= 1u << n;
            return value;
        }
        if (offset == reg::events) {
            const bool port = at(reg::port) & (bit::connect_change | bit::enable_change | bit::overcurrent_change);
            return at(offset) | (port ? bit::port_event : 0) |
                   (rd32(reg::channels) & at(reg::channel_mask) ? bit::channel_event : 0);
        }
        if (offset == reg::frame) return (count & 0x3fff) | 100u << 16;
        return at(offset);
    }
    void wr32(uint32_t offset, uint32_t value) {
        auto &r = at(offset);
        if (offset == reg::reset) {
            if (value & bit::core_reset) {
                for (unsigned n = 0; n < 8; ++n) ch(n, reg::ch_control) = ch(n, reg::ch_events) = 0;
                at(reg::events) &= bit::host_mode;
                at(reg::port) = 0;
            }
            r = (value & ~(bit::core_reset | bit::flush_receive | bit::flush_transmit)) | bit::idle;
        } else if (offset == reg::usb) {
            assert(!(value & bit::force_host) || !(value & bit::force_device));
            if (value & bit::force_host) at(reg::events) |= bit::host_mode;
            r = value;
        } else if (offset == reg::events) {
            r &= ~value | bit::host_mode;
        } else if (offset == reg::port) {
            write_port(value);
        } else if (offset >= 0x500 && offset < 0x600 && (offset & 31) == reg::ch_events) {
            r &= ~value;
        } else if (offset >= 0x500 && offset < 0x600 && (offset & 31) == reg::ch_control) {
            write_channel((offset - 0x500) / 0x20, value);
        } else {
            if (offset >= 0x500 && offset < 0x600 && (offset & 31) != reg::ch_mask)
                assert(!(ch((offset - 0x500) / 0x20, reg::ch_control) & bit::ch_enable));
            r = value;
        }
    }
    void write_port(uint32_t value) {
        auto &r = at(reg::port);
        const uint32_t clears = bit::connect_change | bit::enable_change | bit::overcurrent_change;
        const uint32_t before = r;
        r &= ~(value & clears);
        if (value & bit::enabled && r & bit::enabled) r = (r & ~bit::enabled) | bit::enable_change;
        const uint32_t plain = bit::power | bit::port_reset | bit::resume;
        r = (r & ~plain) | (value & plain);
        if (value & bit::suspended) r |= bit::suspended;
        if (r & (bit::resume | bit::port_reset)) r &= ~bit::suspended;
        if (!(before & bit::power) && r & bit::power && gadget) r |= bit::connected | bit::connect_change;
        if (r & bit::port_reset) {
            r &= ~bit::enabled;
            if (gadget) gadget->address = 0;
        }
        if (before & bit::port_reset && !(r & bit::port_reset) && gadget) {
            assert(slept >= 50);
            r = (r & ~(3u << 17)) | bit::enabled | bit::enable_change | uint32_t(gadget->speed) << 17;
            frame_end = time + 125;
        }
        if (!(before & bit::port_reset) && r & bit::port_reset) slept = 0;
    }
    void write_channel(unsigned n, uint32_t value) {
        auto &r = ch(n, reg::ch_control);
        if (value & bit::ch_disable) {
            assert(value & r & bit::ch_enable); // RM0090, 35.13.5
            r |= bit::ch_disable;
            return;
        }
        assert(!(r & bit::ch_enable));
        assert(!(ch(n, reg::ch_events)));
        r = value;
        if (!(value & bit::ch_enable)) return;
        const uint32_t size = ch(n, reg::ch_size), bytes = size & 0x7ffff, packets = (size >> 19) & 1023;
        const uint32_t most = value & 2047, type = (value >> 18) & 3, multi = (value >> 20) & 3;
        assert(most && multi && packets && !(size >> 31));
        if (value & bit::ch_in) assert(bytes == packets * most);
        else assert(packets == (bytes ? (bytes + most - 1) / most : 1));
        if (type & 1) assert(packets <= multi);
        const uint32_t at_memory = ch(n, reg::ch_dma) - address;
        assert(at_memory <= memory.size() && bytes <= memory.size() - at_memory && !(at_memory & 3));
        assert(at(reg::port) & bit::enabled);
        ++used;
    }

    void barrier() {}
    void lock() { assert(!depth++); }
    void unlock() { assert(!--depth); }
    uint64_t now() { return time; }
    void delay(unsigned us) {
        assert(!depth);
        for (unsigned i = 0; i < us; ++i) step();
    }
    void sleep(unsigned ms) {
        slept += ms;
        delay(ms * 1000);
    }

    bool frames() { return at(reg::port) & bit::enabled && !(at(reg::port) & bit::suspended) && !frozen; }
    uint32_t frame_us() { return ((at(reg::port) >> 17) & 3) ? 1000 : 125; }

    // One microsecond, with one transaction of a channel at most.
    void step() {
        ++time;
        if (frames()) {
            if (time >= frame_end) {
                frame_end = time + frame_us();
                ++count;
                at(reg::events) |= bit::start_of_frame;
                if (at(reg::mask) & bit::start_of_frame) ++sofs;
            }
            transact();
        }
        if (!frozen)
            for (unsigned n = 0; n < 8; ++n)
                if (ch(n, reg::ch_control) & bit::ch_disable) halt(n, 0);
        deliver();
    }
    void deliver() {
        if (depth || !(at(reg::ahb) & bit::interrupts) || !(rd32(reg::events) & at(reg::mask)) || !handler) return;
        ++interrupts;
        handler();
        assert(!(rd32(reg::events) & at(reg::mask) & ~bit::start_of_frame));
    }
    void halt(unsigned n, uint32_t why) {
        ch(n, reg::ch_control) &= ~(bit::ch_enable | bit::ch_disable);
        ch(n, reg::ch_events) |= why | bit::ch_halted;
    }
    unsigned next{};
    void transact() {
        for (unsigned pass = 0; pass < 2; ++pass)
            for (unsigned i = 0; i < 8; ++i) {
                const unsigned n = (next + i) % 8;
                const uint32_t c = ch(n, reg::ch_control);
                const bool periodic = (c >> 18) & 1;
                if (!(c & bit::ch_enable) || periodic != !pass) continue;
                if (periodic && ((c & bit::ch_odd) != 0) != ((count & 1) != 0)) continue;
                next = n + 1;
                transaction(n);
                return;
            }
    }
    void moved(unsigned n, uint32_t bytes) {
        auto &size = ch(n, reg::ch_size);
        const uint32_t pid = (size >> 29) & 3;
        size = ((size - bytes) & 0x7ffff) | (((size >> 19) & 1023) - 1) << 19 | (pid == 0 ? 2u : 0u) << 29;
        ch(n, reg::ch_dma) += bytes;
        ch(n, reg::ch_events) |= bit::ch_ack;
    }
    void transaction(unsigned n) {
        const uint32_t c = ch(n, reg::ch_control), size = ch(n, reg::ch_size);
        const bool in = c & bit::ch_in;
        const unsigned type = (c >> 18) & 3, most = c & 2047, number = (c >> 11) & 15, pid = (size >> 29) & 3;
        const unsigned left = size & 0x7ffff, packets = (size >> 19) & 1023;
        uint8_t *at_memory = memory.data() + (ch(n, reg::ch_dma) - address);
        auto error = [&](uint32_t why) {
            ch(n, reg::ch_events) |= why;
            halt(n, why);
        };
        if (!gadget || gadget->address != ((c >> 22) & 127)) return error(bit::ch_error);
        auto &g = *gadget;
        assert(((c & bit::ch_low_speed) != 0) == (g.speed == Speed::low));
        Answer answer = Answer::ack;
        auto found = g.ep.find(uint8_t(number | (in ? 0x80 : 0)));
        Endpoint *e = found == g.ep.end() ? nullptr : &found->second;
        if (e) {
            ++e->tries;
            e->when.push_back(count);
            if (!e->script.empty()) {
                answer = e->script.front();
                e->script.erase(e->script.begin());
            } else if (in && number && e->in.empty()) {
                answer = e->always;
            }
        }
        // A setup packet can't be refused.
        if (answer == Answer::silence) return error(bit::ch_error);
        if (answer == Answer::babble) return error(bit::ch_babble);
        if (answer == Answer::stall) return error(bit::ch_stall);
        if (answer == Answer::nak) {
            ch(n, reg::ch_events) |= bit::ch_nak;
            // The controller repeats IN by itself, except for interrupt endpoints.
            if (type == 3 || !in) halt(n, bit::ch_nak);
            return;
        }
        if (!number) {
            assert(type == 0);
            if (pid == 3) {
                assert(!in && left == 8);
                std::memcpy(g.setup, at_memory, 8);
                ++g.setups;
                g.reply.clear();
                g.received.clear();
                g.sent = 0;
                const bool to_host = g.setup[0] & 0x80;
                g.refused = g.control && to_host && !g.control(g.setup, g.reply);
                moved(n, 8);
                return halt(n, bit::ch_done);
            }
            if (g.refused) return error(bit::ch_stall);
            const unsigned length = g.setup[6] | g.setup[7] << 8;
            const bool to_host = g.setup[0] & 0x80, status = in != to_host || !length;
            if (status) {
                assert(pid == 2 && (in || !left));
                if (!to_host && g.control && !g.control(g.setup, g.received)) return error(bit::ch_stall);
                ++g.statuses;
                moved(n, 0);
                return halt(n, bit::ch_done);
            }
            const size_t so_far = in ? g.sent : g.received.size();
            assert(pid == ((so_far / most) & 1 ? 0u : 2u));
            if (in) {
                const size_t bytes = std::min<size_t>({most, g.reply.size() - g.sent, length - g.sent});
                std::memcpy(at_memory, g.reply.data() + g.sent, bytes);
                g.sent += bytes;
                moved(n, uint32_t(bytes));
                if (bytes < most || packets == 1) halt(n, bit::ch_done);
            } else {
                const unsigned bytes = std::min(most, left);
                g.received.insert(g.received.end(), at_memory, at_memory + bytes);
                moved(n, bytes);
                if (packets == 1) halt(n, bit::ch_done);
            }
            return;
        }
        assert(e && most == e->packet);
        if (in) {
            const Bytes packet = e->in.front();
            if ((pid == 2) != e->toggle) {
                // The host has this packet already: it answers, and the device goes on.
                e->in.erase(e->in.begin());
                e->toggle = !e->toggle;
                return error(bit::ch_toggle);
            }
            assert(packet.size() <= most);
            std::memcpy(at_memory, packet.data(), packet.size());
            e->in.erase(e->in.begin());
            e->toggle = !e->toggle;
            moved(n, uint32_t(packet.size()));
            if (packet.size() < most || packets == 1) halt(n, bit::ch_done);
        } else {
            const unsigned bytes = std::min(most, left);
            assert((pid == 2) == e->toggle);
            e->out.insert(e->out.end(), at_memory, at_memory + bytes);
            e->sizes.push_back(bytes);
            e->toggle = !e->toggle;
            moved(n, bytes);
            if (packets == 1) halt(n, bit::ch_done);
        }
    }

    void plug(Gadget &g) {
        gadget = &g;
        if (at(reg::port) & bit::power) at(reg::port) |= bit::connected | bit::connect_change;
    }
    void unplug() {
        gadget = nullptr;
        auto &r = at(reg::port);
        if (r & bit::enabled) r |= bit::enable_change;
        r &= ~(bit::connected | bit::enabled | bit::suspended);
        at(reg::events) |= bit::disconnected;
    }
};

struct Client {
    std::vector<Request *> order;
    void load(Request &r, uint32_t offset, uint8_t *to, uint32_t length) {
        assert(offset + length <= r.data.size());
        std::memcpy(to, r.data.data() + offset, length);
    }
    void store(Request &r, uint32_t offset, const uint8_t *from, uint32_t length) {
        assert(offset + length <= r.data.size());
        std::memcpy(r.data.data() + offset, from, length);
    }
    void finish(Request &r, Result result) {
        assert(!r.finished++);
        r.result = static_cast<int>(result);
        order.push_back(&r);
    }
};

using Core = Host<Bus, Client, Request>;

struct Rig {
    Bus bus;
    Client client;
    Core host{bus, client, probe(bus)};
    bool wake{};
    uint64_t alarm{};
    unsigned works{};
    uint32_t memory{};
    std::vector<std::unique_ptr<Core::Pipe>> pipes;

    Rig() {
        bus.handler = [this] { wake |= host.interrupt(); };
        assert(host.start());
    }
    void work() {
        wake = false;
        ++works;
        const uint32_t ms = host.work();
        alarm = ms ? bus.time + uint64_t(ms) * 1000 : 0;
    }
    void run(uint64_t us) {
        for (const uint64_t end = bus.time + us; bus.time < end;) {
            bus.delay(1);
            if (wake || (alarm && bus.time >= alarm)) work();
        }
    }
    void connect(Gadget &g) {
        bus.plug(g);
        run(10);
        assert(host.take_change() && host.port().connected);
        assert(host.reset(50));
        work();
        assert(host.port().enabled && host.port().speed == g.speed);
        g.address = 5;
    }
    Core::Pipe &open(uint8_t number, Type type, unsigned packet, uint32_t interval = 0, unsigned burst = 1) {
        Target t{5, uint8_t(number & 15), (number & 0x80) != 0, type, bus.gadget->speed, uint16_t(packet),
                 uint8_t(burst), interval};
        pipes.push_back(std::make_unique<Core::Pipe>());
        assert(host.open(*pipes.back(), t, Memory{bus.memory.data() + memory, Bus::address + memory}));
        memory += t.memory_bytes();
        assert(memory <= bus.memory.size());
        return *pipes.back();
    }
    void submit(Core::Pipe &p, Request &r) {
        assert(host.submit(p, r));
        work();
    }
    void finish(Request &r, uint64_t most = 1000000) {
        for (const uint64_t end = bus.time + most; !r.finished; run(1)) assert(bus.time < end);
    }
};

Request bulk(Bytes data, uint32_t timeout = 0) {
    Request r;
    r.length = data.size();
    r.data = std::move(data);
    r.timeout = timeout;
    return r;
}
Request control(uint8_t type, uint8_t request, uint16_t value, Bytes data) {
    Request r = bulk(std::move(data), 5000);
    r.in = type & 0x80;
    const uint8_t setup[8] = {type, request, uint8_t(value), uint8_t(value >> 8), 0, 0, uint8_t(r.length),
                              uint8_t(r.length >> 8)};
    std::memcpy(r.setup, setup, 8);
    return r;
}
bool is(const Request &r, Result result) { return r.finished == 1 && r.result == int(result); }
std::vector<Bytes> packets(const Bytes &data, size_t most) {
    std::vector<Bytes> list;
    for (size_t i = 0; i < data.size(); i += most)
        list.emplace_back(data.begin() + long(i), data.begin() + long(std::min(i + most, data.size())));
    return list;
}
constexpr Speed speeds[] = {Speed::low, Speed::full, Speed::high};

void test_control() {
    for (auto speed : speeds) {
        Rig rig;
        Gadget g{.speed = speed};
        const Bytes descriptor = pattern(200);
        Bytes got;
        g.control = [&](const uint8_t *s, Bytes &data) {
            if (s[1] == 6) data = descriptor;
            else if (s[1] == 9) got = data;
            else return s[1] == 5;
            return true;
        };
        rig.connect(g);
        const unsigned packet = speed == Speed::low ? 8 : 64;
        auto &pipe = rig.open(0, Type::control, packet);
        auto all = control(0x80, 6, 0x200, Bytes(200)), less = control(0x80, 6, 0x200, Bytes(1000));
        auto exact = control(0x80, 6, 0x200, Bytes(packet)), none = control(0, 5, 3, {});
        auto out = control(0, 9, 0, pattern(3000, 9)), refused = control(0x80, 7, 0, Bytes(4)), last = none;
        auto refused_out = control(0, 1, 0, Bytes(4));
        for (auto *r : {&all, &less, &exact, &none, &out, &refused, &refused_out, &last}) rig.submit(pipe, *r);
        rig.finish(last);
        assert(is(all, Result::done) && all.data == descriptor);
        assert(is(less, Result::done) && less.actual == 200);
        assert(std::equal(descriptor.begin(), descriptor.end(), less.data.begin()));
        assert(is(exact, Result::done) && exact.actual == packet);
        assert(is(none, Result::done) && is(out, Result::done) && got == out.data && out.actual == 3000);
        // A refused request doesn't stop the ones after it.
        assert(is(refused, Result::stalled) && is(refused_out, Result::stalled) && is(last, Result::done));
        assert(rig.client.order.size() == 8 && g.setups == 8 && pipe.idle());
    }
}

void test_bulk() {
    for (auto speed : {Speed::full, Speed::high}) {
        Rig rig;
        Gadget g{.speed = speed};
        const unsigned packet = speed == Speed::high ? 512 : 64;
        g.ep[2].packet = g.ep[0x81].packet = packet;
        rig.connect(g);
        auto &out = rig.open(2, Type::bulk, packet), &in = rig.open(0x81, Type::bulk, packet);
        // Sizes around a packet and a slot, and the empty one
        const size_t slot = out.where().capacity();
        Bytes sent;
        for (size_t size : {size_t(1), size_t(packet), packet * 2 + 5ul, slot - 1, slot, slot + 1, slot * 3 + 7}) {
            auto a = bulk(pattern(size, 1)), b = bulk(Bytes(size)), c = bulk(Bytes(size + packet));
            sent.insert(sent.end(), a.data.begin(), a.data.end());
            for (auto &p : packets(a.data, packet)) g.ep[0x81].in.push_back(p);
            for (auto &p : packets(a.data, packet)) g.ep[0x81].in.push_back(p);
            if (size % packet == 0) g.ep[0x81].in.push_back({}); // ends the third request
            rig.submit(out, a);
            rig.submit(in, b);
            rig.submit(in, c);
            rig.finish(c);
            rig.finish(a);
            assert(is(a, Result::done) && a.actual == size && is(b, Result::done) && b.data == a.data);
            assert(is(c, Result::done) && c.actual == size && std::equal(a.data.begin(), a.data.end(), c.data.begin()));
            assert(g.ep[0x81].in.empty());
        }
        assert(g.ep[2].out == sent);
        auto empty = bulk({});
        rig.submit(out, empty);
        rig.finish(empty);
        assert(is(empty, Result::done) && g.ep[2].sizes.back() == 0);
    }
}

// An early short packet ends its request, and nothing of it is asked for again.
void test_short() {
    Rig rig;
    Gadget g{.speed = Speed::high};
    auto &e = g.ep[0x81];
    e.packet = 512;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 512);
    auto a = bulk(Bytes(200000)), b = bulk(Bytes(512)), c = bulk(Bytes(100));
    for (auto *r : {&a, &b, &c}) rig.submit(in, *r);
    e.in = {pattern(512), pattern(20), pattern(512, 3), pattern(100, 4)};
    rig.finish(c);
    assert(a.actual == 532 && b.data == pattern(512, 3) && c.data == pattern(100, 4));
    assert(is(a, Result::done) && is(b, Result::done) && is(c, Result::done));

    // More than was asked for
    auto d = bulk(Bytes(100));
    e.in = {pattern(200)};
    rig.submit(in, d);
    rig.finish(d);
    assert(is(d, Result::overrun) && d.actual == 100 && d.data == pattern(100));
}

void test_halt() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81], &o = g.ep[2];
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 64), &out = rig.open(2, Type::bulk, 64);
    auto a = bulk(Bytes(64)), b = bulk(Bytes(64)), c = bulk(Bytes(64)), other = bulk(pattern(64));
    e.in = {pattern(64)};
    e.always = Answer::stall;
    for (auto *r : {&a, &b, &c}) rig.submit(in, *r);
    rig.finish(b);
    assert(is(a, Result::done) && is(b, Result::stalled));
    const unsigned tries = e.tries;
    rig.submit(out, other); // other endpoints go on
    rig.run(20000);
    assert(e.tries == tries && !c.finished && is(other, Result::done));
    rig.host.clear_halt(in);
    assert(is(c, Result::aborted));
    e.toggle = false; // as CLEAR_FEATURE(ENDPOINT_HALT) does
    e.always = Answer::nak;
    e.in = {pattern(64, 5), pattern(10, 6)};
    auto d = bulk(Bytes(128));
    rig.submit(in, d);
    rig.finish(d);
    assert(is(d, Result::done) && d.actual == 74);

    // Three errors in a row end a request, fewer don't, and answers in between start the count again.
    o.script = {Answer::silence, Answer::silence, Answer::ack, Answer::silence, Answer::nak,
                Answer::silence, Answer::silence, Answer::ack};
    auto f = bulk(pattern(128, 8)), h = bulk(pattern(64));
    const size_t before = o.out.size();
    rig.submit(out, f);
    rig.finish(f);
    assert(is(f, Result::done) && Bytes(o.out.begin() + long(before), o.out.end()) == f.data);
    o.script = {Answer::silence, Answer::silence, Answer::silence};
    rig.submit(out, h);
    rig.finish(h);
    assert(is(h, Result::no_response) && o.script.empty());
    rig.host.clear_halt(out);
    o.toggle = false;
    o.script = {Answer::babble};
    auto i = bulk(Bytes(64));
    rig.submit(out, i);
    rig.finish(i);
    assert(is(i, Result::overrun));
}

// The acknowledgement of a packet got lost, so the device sends it again.
void test_toggle() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    e.packet = 8;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::interrupt, 8, 8);
    auto a = bulk(Bytes(8)), b = bulk(Bytes(8));
    e.in = {pattern(8, 1)};
    rig.submit(in, a);
    rig.finish(a);
    e.toggle = false;
    e.in = {pattern(8, 1), pattern(8, 2)};
    rig.submit(in, b);
    rig.finish(b);
    assert(is(b, Result::done) && b.data == pattern(8, 2));
}

void test_interrupt() {
    for (auto speed : speeds) {
        Rig rig;
        Gadget g{.speed = speed};
        auto &e = g.ep[0x81];
        e.packet = 8;
        rig.connect(g);
        const uint32_t unit = speed == Speed::high ? 1 : 8;
        auto &in = rig.open(0x81, Type::interrupt, 8, 64); // every 8 ms
        auto a = bulk(Bytes(8)), b = bulk(Bytes(8));
        rig.submit(in, a);
        rig.submit(in, b);
        rig.run(1000);
        const unsigned sofs = rig.bus.sofs, interrupts = rig.bus.interrupts;
        e.when.clear();
        rig.run(400000);
        // It asks every 8 ms, and the frames in between cause few interrupts.
        assert(e.when.size() >= 48 && e.when.size() <= 51);
        for (size_t i = 1; i < e.when.size(); ++i) assert(e.when[i] - e.when[i - 1] == 64 / unit);
        assert(rig.bus.sofs - sofs < 50 * (1000 / (125 * unit) + 4));
        assert(rig.bus.interrupts - interrupts < 50 * (1000 / (125 * unit) + 6));
        e.in = {pattern(8, 1), pattern(3, 2)};
        rig.finish(b);
        assert(is(a, Result::done) && a.data == pattern(8, 1) && is(b, Result::done) && b.actual == 3);
        // Nothing asked for, nothing sent
        e.when.clear();
        const unsigned quiet = rig.bus.interrupts;
        rig.run(200000);
        assert(e.when.empty() && rig.bus.interrupts - quiet <= 1);
    }
    // Up to three packets in a microframe
    Rig rig;
    Gadget g{.speed = Speed::high};
    auto &e = g.ep[0x83];
    e.packet = 1024;
    rig.connect(g);
    auto &in = rig.open(0x83, Type::interrupt, 1024, 1, 3);
    auto a = bulk(Bytes(3 * 1024 + 700));
    const Bytes data = pattern(3 * 1024 + 700);
    e.in = packets(data, 1024);
    rig.submit(in, a);
    rig.finish(a);
    assert(is(a, Result::done) && a.data == data && e.when[0] == e.when[2] && e.when[3] > e.when[2]);
}

// A device that refuses data doesn't flood the CPU, and gets it once it is ready.
void test_refusal() {
    Rig rig;
    Gadget g;
    auto &o = g.ep[2];
    rig.connect(g);
    auto &out = rig.open(2, Type::bulk, 64);
    auto a = bulk(pattern(640));
    o.script.assign(100, Answer::nak);
    const unsigned interrupts = rig.bus.interrupts;
    const uint64_t start = rig.bus.time;
    rig.submit(out, a);
    rig.finish(a);
    assert(is(a, Result::done) && o.out == a.data);
    assert(rig.bus.time - start > 25000 && rig.bus.interrupts - interrupts < 200);
}

void test_timeout() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 64);
    auto a = bulk(Bytes(256), 50), b = bulk(Bytes(64), 100), c = bulk(Bytes(64));
    for (auto *r : {&a, &b, &c}) rig.submit(in, *r);
    e.in = {pattern(64)}; // the first one gets some data
    const uint64_t start = rig.bus.time;
    rig.finish(a);
    assert(is(a, Result::timeout) && a.actual == 64 && std::equal(a.data.begin(), a.data.begin() + 64, pattern(64).begin()));
    assert(rig.bus.time - start >= 49000 && rig.bus.time - start < 53000);
    // The next one's time starts now.
    rig.finish(b);
    assert(is(b, Result::timeout) && rig.bus.time - start >= 149000 && rig.bus.time - start < 156000);
    // The endpoint isn't halted, and the toggle is still right.
    e.in = {pattern(64, 2)};
    rig.finish(c);
    assert(is(c, Result::done) && c.data == pattern(64, 2));

    auto silent = control(0x80, 6, 0, Bytes(18));
    auto &control_pipe = rig.open(0, Type::control, 64);
    g.ep[0x80].script.assign(100000, Answer::nak);
    silent.timeout = 20;
    rig.submit(control_pipe, silent);
    rig.finish(silent);
    assert(is(silent, Result::timeout));
}

void test_abort() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 64), &periodic = rig.open(0x82, Type::interrupt, 8, 64);
    g.ep[0x82].packet = 8;
    std::vector<Request> r(6, bulk(Bytes(12800)));
    for (unsigned i = 0; i < 6; ++i) {
        r[i].client = i % 2;
        rig.submit(in, r[i]);
    }
    e.in = {pattern(64)};
    rig.run(500);
    // Only one client's. The first stays and keeps what it has.
    rig.host.abort(in, Result::aborted, [](const Request &q) { return q.client == 1; });
    rig.work();
    for (unsigned i = 0; i < 6; ++i) assert(i % 2 ? is(r[i], Result::aborted) : !r[i].finished);
    e.in = {pattern(64, 1), pattern(5, 2), pattern(6, 3), pattern(7, 4)};
    rig.finish(r[4]);
    assert(r[0].actual == 133 && r[2].actual == 6 && r[4].actual == 7);
    const Bytes one = pattern(64), two = pattern(64, 1);
    assert(std::equal(one.begin(), one.end(), r[0].data.begin()));
    assert(std::equal(two.begin(), two.end(), r[0].data.begin() + 64));

    auto a = bulk(Bytes(8)), b = bulk(Bytes(64));
    rig.submit(periodic, a);
    rig.submit(in, b);
    rig.run(100);
    rig.host.close(periodic);
    rig.host.close(in);
    assert(is(a, Result::aborted) && is(b, Result::aborted));
    const unsigned used = rig.bus.used;
    rig.run(50000);
    assert(rig.bus.used == used);
}

void test_unplug() {
    Rig rig;
    Gadget g{.speed = Speed::high};
    g.ep[0x81].packet = g.ep[2].packet = 512;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::bulk, 512), &out = rig.open(2, Type::bulk, 512);
    auto a = bulk(Bytes(512)), b = bulk(pattern(500000)), c = bulk(Bytes(1));
    rig.submit(in, a);
    rig.submit(out, b);
    rig.run(300);
    const uint64_t before = rig.host.microframes();
    rig.bus.unplug();
    rig.run(1000);
    assert(is(a, Result::no_response) && is(b, Result::no_response) && rig.host.take_change());
    assert(!rig.host.port().connected && !rig.host.port().enabled && !rig.host.submit(in, c));
    assert(!rig.host.reset(50));
    rig.host.close(in);
    rig.host.close(out);
    rig.pipes.clear();

    // Time goes on without a device, and with another one of a different speed.
    const uint64_t gone = rig.host.microframes();
    assert(gone > before && gone - before < 8000);
    Gadget next{.speed = Speed::low};
    next.ep[0x81].packet = 8;
    rig.connect(next);
    const uint64_t back = rig.host.microframes();
    assert(back >= gone && back - gone < 8000);
    auto &mouse = rig.open(0x81, Type::interrupt, 8, 64);
    auto d = bulk(Bytes(8));
    next.ep[0x81].in = {pattern(4)};
    rig.submit(mouse, d);
    rig.finish(d);
    assert(is(d, Result::done) && d.actual == 4);
    assert(rig.host.microframes() >= back);

    // Gone and back so fast that nobody looked in between
    rig.bus.unplug();
    rig.bus.plug(next);
    rig.run(100);
    assert(rig.host.take_change() && rig.host.port().connected && !rig.host.port().enabled);

    // A channel that never stops, since there are no frames. The next reset starts the controller again.
    assert(rig.host.reset(50));
    next.address = 5;
    auto e = bulk(Bytes(8));
    rig.submit(mouse, e);
    rig.bus.frozen = true;
    rig.host.abort(mouse, Result::aborted, [](const Request &) { return true; });
    assert(is(e, Result::aborted));
    rig.bus.frozen = false;
    assert(rig.host.reset(50));
    next.address = 5;
    next.ep[0x81].toggle = false;
    rig.host.clear_halt(mouse);
    auto f = bulk(Bytes(8));
    next.ep[0x81].in = {pattern(8)};
    rig.submit(mouse, f);
    rig.finish(f);
    assert(is(f, Result::done));
}

// A keyboard with a serial port and a drive: everything at once, more endpoints than channels.
void test_together() {
    Rig rig;
    Gadget g;
    for (uint8_t n : {0x81, 0x82, 0x83, 0x84, 4}) g.ep[n];
    rig.connect(g);
    std::vector<std::unique_ptr<Request>> requests;
    const auto add = [&](Core::Pipe &p, Request r) -> Request & {
        requests.push_back(std::make_unique<Request>(std::move(r)));
        rig.submit(p, *requests.back());
        return *requests.back();
    };
    auto &keys = rig.open(0x81, Type::interrupt, 64, 64), &note = rig.open(0x82, Type::interrupt, 64, 128);
    auto &serial = rig.open(0x83, Type::bulk, 64), &drive = rig.open(0x84, Type::bulk, 64);
    auto &write = rig.open(4, Type::bulk, 64), &zero = rig.open(0, Type::control, 64);
    g.control = [](const uint8_t *, Bytes &data) { return data = pattern(18), true; };
    auto &key = add(keys, bulk(Bytes(64)));
    add(note, bulk(Bytes(64)));
    add(serial, bulk(Bytes(64)));
    auto &read = add(drive, bulk(Bytes(20000)));
    auto &written = add(write, bulk(pattern(20000, 7)));
    auto &asked = add(zero, control(0x80, 6, 0x100, Bytes(18)));
    const Bytes disk = pattern(20000, 3);
    g.ep[0x84].in = packets(disk, 64);
    g.ep[0x81].in = {pattern(16, 1)};
    rig.finish(asked);
    rig.finish(key);
    rig.finish(read);
    rig.finish(written);
    assert(asked.data == pattern(18) && key.actual == 16 && read.data == disk && g.ep[4].out == written.data);
}

void test_suspend() {
    Rig rig;
    Gadget g;
    auto &e = g.ep[0x81];
    e.packet = 8;
    rig.connect(g);
    auto &in = rig.open(0x81, Type::interrupt, 8, 64);
    auto a = bulk(Bytes(8), 100);
    rig.submit(in, a);
    rig.run(2000);
    rig.host.pause(in, true);
    rig.host.suspend();
    assert(rig.host.port().suspended);
    const unsigned interrupts = rig.bus.interrupts;
    rig.run(500000); // a paused request has all the time
    assert(!a.finished && rig.bus.interrupts == interrupts);
    const uint64_t before = rig.host.microframes();
    assert(rig.host.resume());
    rig.host.pause(in, false);
    rig.work();
    assert(!rig.host.port().suspended && rig.host.microframes() >= before);
    e.in = {pattern(8)};
    rig.finish(a);
    assert(is(a, Result::done));
}

void test_time() {
    for (auto speed : {Speed::full, Speed::high}) {
        Rig rig;
        Gadget g{.speed = speed};
        rig.connect(g);
        uint64_t last = rig.host.microframes();
        const uint64_t first = last, start = rig.bus.time;
        for (unsigned wait : {1u, 125u, 900u, 1000u, 50000u, 7000000u, 100u, 20000000u}) {
            rig.bus.delay(wait); // far longer than the controller's counter lasts
            const uint64_t now = rig.host.microframes();
            assert(now >= last);
            last = now;
            const int64_t off = int64_t(now - first) - int64_t((rig.bus.time - start) / 125);
            assert(off >= -8 && off <= 8);
        }
    }
}

void test_hardware() {
    Bus bus;
    const auto hw = probe(bus);
    assert(hw.usable && hw.channels == 8 && hw.fifo_words == 4080);
    assert(hw.receive_words + hw.transmit_words + hw.periodic_words <= hw.dma_words());
    bus.at(reg::hardware2) |= 1u << 5; // one device, no hub
    assert(!probe(bus).usable);
    bus.at(reg::id) = 0;
    assert(!probe(bus).usable);
}
} // namespace

int main() {
    test_hardware();
    test_control();
    test_bulk();
    test_short();
    test_halt();
    test_toggle();
    test_interrupt();
    test_refusal();
    test_timeout();
    test_abort();
    test_unplug();
    test_together();
    test_suspend();
    test_time();
    std::puts("USB host controller: ok");
}
