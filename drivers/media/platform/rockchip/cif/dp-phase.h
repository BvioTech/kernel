/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _RKCIF_DP_PHASE_H
#define _RKCIF_DP_PHASE_H

/*
 * VLA11 LT7911EXC at 2.5 Gbit/s per lane.  Only the three taps tested
 * on this path are candidates.  Counters qualify the receiver, never a
 * userspace buffer.  The normal CSI and CIF error paths remain in charge.
 */
#define DP_PHASE_BURST		32
#define DP_PHASE_VERIFY		4
#define DP_PHASE_REARM		120
#define DP_PHASE_TIMEOUT_MS	250

struct dp_phase_state {
	u8 tap;
	u8 fallback;
	u8 rejected;
	u8 errors;
	u8 bad_frames;
	u8 clean_frames;
	bool trial;
	bool resumed;
	bool settling;
	bool pending;
	bool exhausted;
};

static inline void dp_phase_begin(struct dp_phase_state *s, u8 tap)
{
	*s = (struct dp_phase_state) { .tap = tap, .fallback = tap };
}

/* Count IRQ observations, not the number of bits in an error status. */
static inline bool dp_phase_error(struct dp_phase_state *s)
{
	if (s->exhausted || s->pending)
		return false;

	s->clean_frames = 0;
	if (++s->errors >= DP_PHASE_BURST)
		s->pending = true;
	return s->pending;
}

static inline bool dp_phase_frame(struct dp_phase_state *s, bool valid)
{
	if (s->exhausted || s->pending)
		return false;

	/* A CIF fault need not indicate a DMA end. It must neither trigger
	 * a phase change on its own nor erase a concurrent CSI error burst.
	 */
	if (!valid) {
		s->clean_frames = 0;
		return false;
	}

	/* The first DMA end can belong to a frame straddling a tap change. */
	if (s->settling) {
		s->settling = false;
		s->clean_frames = 0;
		s->bad_frames = 0;
	} else if (s->errors) {
		if (++s->bad_frames >= 2)
			s->pending = true;
		s->clean_frames = 0;
	} else {
		s->bad_frames = 0;
		if (s->clean_frames < DP_PHASE_REARM)
			s->clean_frames++;
		if (s->trial && s->clean_frames == DP_PHASE_VERIFY) {
			s->trial = false;
			s->fallback = s->tap;
		}
		if (s->clean_frames == DP_PHASE_REARM)
			s->rejected = 0;
	}
	s->errors = 0;
	return s->pending;
}

/* Called only for a persistent fault. Do not revisit a failed candidate
 * until a full run of clean frames has rearmed tracking.
 */
static inline int dp_phase_next(const struct dp_phase_state *s)
{
	static const u8 order[] = { 1, 0, 2 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(order); ++i)
		if (order[i] != s->tap && !(s->rejected & (1U << order[i])))
			return order[i];
	return -1;
}

static inline void dp_phase_changed(struct dp_phase_state *s, u8 tap)
{
	s->rejected |= 1U << s->tap;
	s->tap = tap;
	s->pending = false;
	s->settling = true;
	s->trial = true;
	s->resumed = false;
	s->bad_frames = 0;
	s->errors = 0;
	s->clean_frames = 0;
}

/* RK3576 CSI2HOST_PHY_STATE[14:11] report RxActiveHS on lanes 3..0.
 * On VLA11, bit 8 (RxClkActiveHS) can stay low during valid packets.
 * Do not make that separate instantaneous clock signal a link gate.
 */
static inline bool dp_phase_lanes_active(unsigned int state)
{
	const unsigned int data_hs = 0xfU << 11;

	return (state & data_hs) == data_hs;
}

/* All four data lanes must be stopped with no high-speed packet in
 * progress. STOPSTATE alone is not an indication of a live source.
 */
static inline bool dp_phase_lanes_stopped(unsigned int state)
{
	const unsigned int stop = 0xfU << 4;
	const unsigned int data_hs = 0xfU << 11;

	return (state & (stop | data_hs)) == stop;
}

/* An idle or disconnected receiver reporting zero errors proves nothing.
 * Require high-speed traffic in both halves of a full 60 Hz frame window.
 */
static inline bool dp_phase_window_ok(unsigned int first, unsigned int second,
				      unsigned int err1, unsigned int err2)
{
	return first >= 2 && second >= 2 && !err1 && !err2;
}

#endif
