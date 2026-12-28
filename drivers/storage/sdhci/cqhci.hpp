#pragma once
#include "command.hpp"
#include "transfer.hpp"

// The command queue block of the controller (eMMC 5.1, annex B). It takes
// tasks from memory, hands them to the card and reports which are done.
namespace pectin::sdhci::cq {

constexpr unsigned slots = 32;

enum Register : uint32_t {
    config = 0x208, control = 0x20c, status = 0x210, status_enable = 0x214, signal_enable = 0x218,
    coalescing = 0x21c, list_low = 0x220, list_high = 0x224, doorbell = 0x228, completed = 0x22c,
    poll_timer = 0x240, card_address = 0x244, error_task = 0x254
};
constexpr uint32_t enabled = 1, wide_tasks = 0x100, direct_commands = 0x1000;    // config
constexpr uint32_t halted = 1, clear_all = 0x100;                               // control
constexpr uint32_t task_done = 2, failures = 0x34;                              // status

// The controller's own registers, as far as the queue needs them.
constexpr uint32_t host_control = 0x28, status_mask = 0x34, signal_mask = 0x38;
constexpr uint32_t queue_event = 0x4000, error_events = 0xffff8000, buffer_filled = 0x800;

// One entry of the task list, which starts on a 1 KiB boundary. The second
// half points to the task's transfer descriptors.
struct Slot {
    uint64_t task, reserved;
    uint32_t link, low, high, zero;
};
static_assert(sizeof(Slot) == 32);

// 64-bit addresses make a transfer descriptor 128 bits long here. The ADMA2
// ones for single transfers have 96.
struct Piece {
    uint32_t control, low, high, zero = 0;
};
static_assert(sizeof(Piece) == 16);

constexpr Slot task(uint64_t lba, uint32_t blocks, bool write, uint64_t pieces) noexcept {
    constexpr uint64_t valid_task = 0x2f, input = 0x1000;   // with an interrupt at the end
    constexpr uint32_t valid_link = 0x31;
    return {valid_task | (write ? 0 : input) | uint64_t(blocks) << 16 | lba << 32, 0,
            valid_link, uint32_t(pieces), uint32_t(pieces >> 32), 0};
}

// Start taking tasks. The card is already in queue mode.
template<class IO>
void enable(IO &io, uint64_t list, uint32_t relative_address) noexcept {
    const auto idle = (io.rd32(config) & ~(enabled | direct_commands)) | wide_tasks;
    io.wr32(config, io.rd32(config) & ~enabled);   // the rest can't change while it's on
    io.wr32(config, idle);
    io.wr32(list_low, uint32_t(list));
    io.wr32(list_high, uint32_t(list >> 32));
    io.wr32(card_address, relative_address);
    io.wr32(signal_enable, 0);
    io.wr32(coalescing, 0);
    io.wr32(completed, ~0u);
    io.wr32(status, ~0u);
    io.wr32(config, idle | enabled);
    if (io.rd32(control) & halted) io.wr32(control, 0);

    for (unsigned i = 0; i < 1024 && io.rd32(command::present) & buffer_filled; ++i) (void)io.rd32(command::data);
    io.wr32(host_control, io.rd32(host_control) | 0x18);   // 64-bit ADMA2
    io.wr32(command::block, 0x7200);
    // How the controller asks the card which tasks are ready. It forgets this
    // whenever the queue is off. The default can hang when a card is pulled.
    io.wr32(poll_timer, 0x4000);
}

// Report finished tasks and errors. `others` stay enabled next to them.
template<class IO>
void listen(IO &io, uint32_t others) noexcept {
    io.wr32(command::interrupt, ~others);
    io.wr32(status_mask, queue_event | error_events | others);
    io.wr32(status_enable, task_done | failures);
    io.wr32(signal_enable, task_done | failures);
    io.wr32(signal_mask, queue_event | error_events | others);
}

// Back to the events of single commands.
template<class IO>
void unlisten(IO &io, uint32_t others) noexcept {
    io.wr32(signal_mask, others);
    io.wr32(signal_enable, 0);
    io.wr32(status, ~0u);
    io.wr32(command::interrupt, ~others);
    io.wr32(status_mask, ~0u);
}

struct Event {
    uint32_t done;
    bool failed;
};

// Acknowledge what the queue reports, in the interrupt handler. When something
// failed, the tasks that finished with it aren't trusted.
template<class IO>
Event acknowledge(IO &io, uint32_t raised) noexcept {
    // The controller's own bit goes first. Were it last, it could take the
    // event of a task with it that finished in between.
    raised &= queue_event | error_events;
    if (raised) io.wr32(command::interrupt, raised);
    const auto queue = io.rd32(status);
    if (queue) io.wr32(status, queue);
    uint32_t done = 0;
    if (queue & task_done) {
        done = io.rd32(completed);
        io.wr32(completed, done);
    }
    const bool failed = raised & error_events || queue & failures;
    return {failed ? 0 : done, failed};
}

// Let the controller finish its command, so that the driver can send its own.
template<class IO, class Host>
bool halt(IO &io, Host &host, uint64_t limit) noexcept {
    io.wr32(control, io.rd32(control) | halted);
    return host.wait(limit, [&] { return io.rd32(control) & halted; });
}

// The card accepts commands and has finished writing.
template<class Host>
bool settled(Host &host, uint64_t limit) noexcept {
    return host.wait(limit, [&] {
        uint32_t reply[4]{};
        return host.command(13, host.address(), command::short_reply, reply) && (reply[0] & 0x1f00) == 0x900;
    });
}

// The controller won't touch memory any more. Its tasks are gone.
template<class IO, class Host>
void disable(IO &io, Host &host) noexcept {
    io.wr32(control, io.rd32(control) | clear_all);
    (void)host.wait(20000, [&] { return !(io.rd32(control) & clear_all); });
    io.wr32(config, io.rd32(config) & ~enabled);
    host.reset();
}

// The card is gone or about to go, so there is no point in asking it.
template<class IO, class Host>
void abandon(IO &io, Host &host) noexcept {
    host.single();
    (void)halt(io, host, 20000);
    disable(io, host);
}

// Drop every task, in the card too. Returns whether the card answers again.
template<class IO, class Host>
bool abort(IO &io, Host &host) noexcept {
    constexpr uint32_t abort_all = 1;
    if (!halt(io, host, 500000)) io.wr32(control, 0);
    host.single();
    host.reset();
    (void)host.command(12, 0, command::busy_reply, nullptr);
    const bool idle = settled(host, command::block_timeout);
    const bool dropped = idle && host.command(43, abort_all, command::busy_reply, nullptr);
    disable(io, host);
    return dropped && settled(host, command::block_timeout);
}

} // namespace pectin::sdhci::cq
