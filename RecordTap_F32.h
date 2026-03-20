// RecordTap_F32.h — Lightweight recording tap for F32 audio pipeline
//
// Embedded ring buffer in RAM1 (cached, fast ISR access).
// Dynamically allocated via new — max 2 concurrent taps.
// Lock-free SPSC: ISR writes head, loop writes tail.

#ifndef RECORDTAP_F32_H
#define RECORDTAP_F32_H

#include <string.h>

class RecordTap_F32 {
public:
    static constexpr int BLOCK_SIZE  = 128;
    static constexpr int QUEUE_SIZE  = 225;  // ~600ms buffer at 48kHz

    bool begin() {
        head = 0;
        tail = 0;
        dropCount = 0;
        highWater = 0;
        totalCaptured = 0;
        active = true;
        return true;
    }

    void end() {
        active = false;
    }

    bool isActive() const { return active; }

    // Called from ISR (module update) — convert F32→I16, store in ring slot
    void capture(const float* data, int len) {
        if (!active) return;
        int next = (head + 1) % QUEUE_SIZE;
        if (next == tail) {
            dropCount++;
            return;
        }

        int16_t* dst = ring[head];
        int n = (len > BLOCK_SIZE) ? BLOCK_SIZE : len;
        for (int i = 0; i < n; i++) {
            float s = data[i] * 32768.0f;
            if (s > 32767.0f)  s = 32767.0f;
            if (s < -32768.0f) s = -32768.0f;
            dst[i] = (int16_t)s;
        }
        lengths[head] = n;
        head = next;
        totalCaptured++;

        int fill = (head - tail + QUEUE_SIZE) % QUEUE_SIZE;
        if (fill > highWater) highWater = fill;
    }

    int available() const {
        return (head - tail + QUEUE_SIZE) % QUEUE_SIZE;
    }

    const int16_t* readBuffer() const {
        return ring[tail];
    }

    int readLength() const {
        return lengths[tail];
    }

    void freeBuffer() {
        if (tail != head) {
            tail = (tail + 1) % QUEUE_SIZE;
        }
    }

    // Diagnostics
    volatile uint32_t dropCount = 0;
    volatile int      highWater = 0;
    volatile uint32_t totalCaptured = 0;

private:
    int16_t  ring[QUEUE_SIZE][BLOCK_SIZE];
    int      lengths[QUEUE_SIZE];
    volatile int  head = 0;
    volatile int  tail = 0;
    volatile bool active = false;
};

#endif // RECORDTAP_F32_H
