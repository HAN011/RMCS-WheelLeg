#pragma once

#include <array>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include <librmcs/board/rmcs_board_ultra.hpp>

namespace librmcs::board {

// No SDK session is opened. A DM reply is possible only after a matching request.
struct OfflineBoard {
    using Callback = RmcsBoardUltra::Callback;
    using Spec = Callback::Spec;
    using View = Callback::View;
    Callback& cb;
    const bool passive = std::getenv("R4_TEST_PASSIVE") != nullptr;
    const bool half_rate = std::getenv("R4_TEST_SYNC500") != nullptr;
    const bool staggered = std::getenv("R4_TEST_STAGGERED") != nullptr;
    const bool alternate = staggered || std::getenv("R4_TEST_ALTERNATE") != nullptr;
    static inline unsigned slots = 0;
    unsigned tick = 0;
    bool tx_check = false;
    unsigned batches = 0;

    OfflineBoard(const EthercatOptions& options, Callback& callback) : cb(callback) {
        if (options.interface != "offline_only")
            std::abort();
        static unsigned attempts = 0;
        if (++attempts == 2)
            throw std::runtime_error("Synthetic retry");
        std::fprintf(stderr, "OfflineBoard opened\n");
    }

    struct Builder {
        OfflineBoard& board;
        unsigned frames = 0;
        bool polled = false;

        void can_transmit(const Spec::Can& bus, const View::Can& data) {
            const auto& can = Spec::kCans;
            if (data.can_data.size() != 8 || data.is_extended_can_id || data.is_remote_transmission)
                std::abort();
            if (polled)
                std::abort();
            if (bus == can.kCan3) {
                if (data.can_id != 0x141 || data.can_data[0] != std::byte{0x9c})
                    std::abort();
                for (auto byte : data.can_data.subspan(1))
                    if (byte != std::byte{0})
                        std::abort();
                polled = true;
                board.heading_reply();
                return;
            }
            unsigned n = frames++;
            if (board.alternate) {
                if (slots % 2)
                    n = 2 * (n + 1);
                else if (n > 0)
                    n = 2 * n - 1;
            }
            if (n == 0) {
                if (bus != can.kCan0 || data.can_id != 0x200)
                    std::abort();
                for (auto byte : data.can_data)
                    if (byte != std::byte{0})
                        std::abort();
                return;
            }
            const unsigned id = n % 2 == 1 ? 1 : 2;
            if (n > 4 || bus != (n <= 2 ? can.kCan1 : can.kCan2) || data.can_id != id)
                std::abort();
            for (unsigned i = 0; i < 8; ++i)
                if (data.can_data[i] != (i < 7 ? std::byte{0xff} : std::byte{0xfd}))
                    std::abort();

            std::array<std::byte, 8> bytes{};
            bytes[0] = std::byte(id);
            bytes[1] = std::byte(120 + n);
            // Inject wrong device IDs, remote, extended and short frames before each valid reply.
            board.cb.can_receive_callback(bus, {.can_id = 3 - id, .can_data = bytes});
            board.cb.can_receive_callback(bus, {.can_id = id, .can_data = bytes, .is_extended_can_id = true});
            board.cb.can_receive_callback(bus, {.can_id = id, .can_data = bytes, .is_remote_transmission = true});
            board.cb.can_receive_callback(bus, {.can_id = id, .can_data = std::span{bytes}.first<7>()});
            // Drop a different joint for 60 ms in each of four disjoint windows.
            if (board.tick < n * 100 || board.tick >= n * 100 + 60)
                board.cb.can_receive_callback(bus, {.can_id = id, .can_data = bytes});
        }

        ~Builder() {
            const unsigned expected = board.alternate ? (slots % 2 == 0 ? 3U : 2U)
                                      : board.half_rate && board.tick % 2 == 0 ? 1U : 5U;
            if (frames != expected || polled != (!board.alternate || slots % 2 == 1))
                std::abort();
            ++slots;
            if (board.staggered && slots % 2)
                board.tx_check = true;  // Second link check in the same control cycle.
            else
                ++board.batches;
        }
    };

    Builder start_transmit() {
        if (passive || tick == 0 || tick >= 900 || batches + 1 != tick)
            std::abort();
        return Builder{*this};
    }

    void heading_reply() {
        const auto& bus = Spec::kCans.kCan3;
        std::array<std::byte, 8> bytes{std::byte{0x9c}};
        cb.can_receive_callback(bus, {.can_id = 0x142, .can_data = bytes});
        cb.can_receive_callback(bus, {.can_id = 0x141, .can_data = std::span{bytes}.first<7>()});
        bytes[0] = std::byte{0x9a};
        cb.can_receive_callback(bus, {.can_id = 0x141, .can_data = bytes});
        if (tick >= 600 && tick < 660)
            return;
        bytes[0] = std::byte{0x9c};
        bytes[6] = std::byte{0x34};
        bytes[7] = std::byte{0x12};
        cb.can_receive_callback(bus, {.can_id = 0x141, .can_data = bytes});
    }

    bool connected() {
        // Advance time on the feedback partner only. The command partner rechecks the link.
        if (tx_check) {
            tx_check = false;
            return true;
        }
        if (!passive && batches != tick)
            std::abort();
        if (++tick >= 900)
            return false;
        tx_check = !passive;
        const auto& can = Spec::kCans;
        std::array<std::byte, 8> bytes{};
        cb.can_receive_callback(can.kCan0, {.can_id = 0x201, .can_data = bytes});
        if (tick < 500 || tick >= 560)
            cb.can_receive_callback(can.kCan0, {.can_id = 0x202, .can_data = bytes});
        if (passive)
            heading_reply();  // A separate broadcaster in the receive-only test.
        if (tick == 1)
            cb.gyroscope_receive_callback({1, 2, 3, 0}); // No board timebase yet.
        cb.accelerometer_receive_callback({0, 0, -5461, tick * 4000});
        cb.gyroscope_receive_callback({1, 2, 3, tick * 4000 + 1});
        cb.gyroscope_receive_callback({1, 2, 3, tick * 4000 + 2000});
        return true;
    }
};

} // namespace librmcs::board
