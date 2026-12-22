/* Knob and key input to the phone -> the phone's screen answering it, in one
 * `timing input` line every IL_WINDOW_US while input happens.
 *
 * All times are CLOCK_MONOTONIC in microseconds (il_now_us, ap_monotonic_ns,
 * dsp_now_us and rgb_route.c's now_us are the same clock).
 *
 * A sample starts at the first input while no sample is open; inputs that come
 * while one is open (a burst of knob steps) are folded into it and start
 * nothing. It is answered on the receive side by
 *   - "first": the first main-screen frame that arrives after it, and
 *   - "stamped": the first one whose sender time (the frame header's NTP time,
 *     put on our clock with ap_ntp's offset) is after it,
 * and closes when both are answered or after IL_EXPIRE_US ("none": the phone
 * sent nothing, e.g. a static screen). Each answer then waits for the first
 * flip of a picture that arrived no earlier than the answering frame.
 *
 * Threads: il_input (cicplay's input thread), il_frame (the screen thread),
 * il_flip (rgb_route.c's flip thread), il_tick / il_end (cicplay's worker).
 * One mutex; il_frame and il_flip read a flag first and return at once when
 * nothing waits, so with no input (or logging off: il_input then opens
 * nothing) a frame or flip costs one load. */
#ifndef INPUT_LATENCY_H
#define INPUT_LATENCY_H

#include <stdint.h>

#define IL_WINDOW_US 5000000ull      /* one line per window with activity */
#define IL_EXPIRE_US 8000000ull      /* a sample with no answering frame this long: "none" */
#define IL_FLIP_EXPIRE_US 2000000ull /* an answering frame not flipped this long after it arrived: "no flip" */

/* Non-zero while a sample waits for a frame / a flip (read without the lock). */
extern volatile int il_rx_wait;
extern volatile int il_flip_wait;

uint64_t il_now_us(void);

/* An input that was sent to the phone; at_us: when the car gave it to us
 * (cicplay_input). Only while logging is on at INFO. */
void il_input(uint64_t at_us);

/* A main-screen frame's body has arrived at arrival_us. synced: the phone's
 * clock is known (ap_ntp); sender_us: then the frame's sender time on our
 * clock. Call only while il_rx_wait. */
void il_frame(uint64_t arrival_us, int synced, int64_t sender_us);

/* A picture was flipped at flip_us whose access unit reached video_frame at
 * arrival_us. Called at every flip whose arrival is known (counts the flips). */
void il_flip(uint64_t flip_us, uint64_t arrival_us);

/* cicplay's worker, a few times a second while the session is active:
 * expiries, and the line once the window is IL_WINDOW_US old. */
void il_tick(uint64_t now_us);

/* The session is no longer active: logs what the window has, drops open
 * samples (not counted) and starts afresh. */
void il_end(uint64_t now_us);

#endif
