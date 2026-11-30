#pragma once
#include <cstddef>
#include <cstdint>

#pragma pack(push, 1)
struct PIDSample {
    uint32_t sequence;
    uint8_t motor_id; // 0 = left, 1 = right
    int16_t error;
    int16_t derivative;
    int16_t integral;
};
#pragma pack(pop)

struct RingBuffer {
    static constexpr size_t capacity = 256;
    PIDSample samples[capacity];
    size_t next = 0;   // Slot for the next write
    size_t count = 0;  // Number of valid samples

    void push(const PIDSample& sample) {
        samples[next] = sample;
        next = (next + 1) % capacity;  // Wrap to zero
        if (count < capacity) ++count;
    }

    size_t drain(PIDSample* destination, size_t max_count) {
        const size_t drained = count < max_count ? count : max_count;
        size_t oldest = (next + capacity - count) % capacity;
        for (size_t i = 0; i < drained; ++i) {
            destination[i] = samples[oldest];
            oldest = (oldest + 1) % capacity;
        }
        count -= drained;
        return drained;
    }

    // TODO: Track overwritten samples so telemetry clients can detect gaps.
};

static_assert(sizeof(PIDSample) == 11, "Sample size mismatch");

