/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __DW_DSI2_VLA11_ESD_POLICY_H__
#define __DW_DSI2_VLA11_ESD_POLICY_H__

/*
 * Process-context policy for the JN backend. No sleeping, I/O or jiffies in
 * this file. All timestamps are monotonic milliseconds. Poll owns the state
 * until it hands a request to the atomic worker via esd_modeset_pending.
 */
enum jn_fault {
	JN_OK, JN_PANEL, JN_TIMEOUT, JN_COUNT, JN_HOST, JN_ZERO, JN_RX, JN_FINAL,
};

struct jn_recovery {
	u32 generation, power_seq;
	u64 next_sample, previous_sample, first_zero, quiet_until;
	u64 cooldown, history[3], zero_due, rx_due, first_count;
	enum jn_fault suspect, pending;
	unsigned int good, zeros, zero_tries, rx_tries, feedback, quiet_ms;
	bool armed, qualified, latched_count, followup, stopped;
	bool count_burst, rebuilt;
};

static inline bool jn_valid_header(u32 header)
{
	return (header & 0xffff00ff) == 0x21;
}

static inline void jn_new_session(struct jn_recovery *s, u32 gen, u32 power,
				  u64 now)
{
	/* Never carry a read-clear event or a delayed write across user modes.
	 * Rate limits belong to the host and survive external modesets.
	 */
	struct jn_recovery fresh = {
		.generation = gen, .power_seq = power,
		.cooldown = s->cooldown, .next_sample = now,
		.history = { s->history[0], s->history[1], s->history[2] },
	};

	*s = fresh;
}

static inline void jn_note(struct jn_recovery *s, enum jn_fault reason,
			   u64 now, bool burst)
{
	unsigned int delay = burst || (s->history[2] &&
			now < s->history[2] + 10000) ? 2000 : 1500;

	if (delay > s->quiet_ms)
		s->quiet_ms = delay;
	s->quiet_until = now + s->quiet_ms;
	if (reason > s->pending &&
	    !(reason == JN_ZERO && s->pending >= JN_COUNT))
		s->pending = reason;
}

/* A transient valid 05 is evidence on its own. Incomplete reads never
 * count towards an all-zero run. RX errors suspend all further reads.
 */
static inline void jn_sample(struct jn_recovery *s, enum jn_fault fault,
			     unsigned int count, u64 now)
{
	bool gap = s->previous_sample && now - s->previous_sample > 1000;
	bool confirm = !gap && s->suspect == fault &&
		       now >= s->previous_sample + 120 &&
		       now < s->previous_sample + 950;

	s->previous_sample = now;
	s->next_sample = now + 300;
	if (gap) {
		s->good = 0;
		s->latched_count = false;
		if (s->quiet_ms)
			s->quiet_until = now + s->quiet_ms;
	}
	if (gap || fault != JN_ZERO) {
		s->zeros = 0;
		if (s->pending == JN_ZERO)
			s->pending = JN_OK;
	}
	s->suspect = JN_OK;

	if (fault == JN_COUNT && !s->qualified) {
		if (!s->latched_count) {
			s->first_count = now;
			s->count_burst = false;
		}
		s->count_burst |= count >= 4;
		s->latched_count = true;
		fault = JN_OK;
	}
	if (fault == JN_OK) {
		if (s->good < 3)
			s->good++;
		if (s->good >= 3 && now >= s->cooldown) {
			s->armed = true;
			s->qualified = true;
			s->zero_tries = 0;
			s->rx_tries = 0;
			s->zero_due = 0;
			s->rx_due = 0;
			if (!s->quiet_ms && !s->pending)
				s->feedback = 0;
			if (s->latched_count && now - s->first_count <= 5000)
				jn_note(s, JN_COUNT, now, s->count_burst);
			s->latched_count = false;
		}
		return;
	}

	s->latched_count = false;
	if (s->quiet_ms)
		s->quiet_until = now + s->quiet_ms;
	if (fault == JN_ZERO) {
		if (!s->zeros)
			s->first_zero = now;
		if (s->zeros < 4)
			s->zeros++;
		if (s->zeros >= 4 && now - s->first_zero >= 800)
			jn_note(s, JN_ZERO, now, false);
	} else if (fault == JN_RX) {
		jn_note(s, JN_RX, now, false);
	}

	if (s->armed || (s->qualified && s->feedback < 3 &&
			(s->followup || fault == JN_COUNT))) {
		if (fault == JN_COUNT) {
			jn_note(s, fault, now, count >= 4);
		} else if (fault != JN_RX) {
			if (confirm)
				jn_note(s, fault == JN_ZERO ? JN_PANEL : fault, now, false);
			else
				s->next_sample = now + 150;
			s->suspect = fault;
		}
	}
	s->good = 0;
}

static inline void jn_host_event(struct jn_recovery *s, u64 now)
{
	if (s->armed || ((s->qualified || s->rebuilt) && s->feedback < 3))
		jn_note(s, JN_HOST, now, true);
}

static inline enum jn_fault jn_due(const struct jn_recovery *s, u64 now)
{
	if (s->stopped || now < s->cooldown ||
	    (s->history[0] && now < s->history[0] + 10000))
		return JN_OK;
	if (s->pending == JN_RX && now < s->rx_due)
		return JN_OK;
	if (s->pending == JN_ZERO && (now < s->zero_due ||
	    now - s->previous_sample > 1000))
		return JN_OK;
	if (s->pending)
		return s->pending;
	if (s->armed && s->good >= 3 && s->quiet_ms &&
	    now - s->previous_sample <= 1000 && now >= s->quiet_until)
		return JN_FINAL;

	return JN_OK;
}

/* This handover is allowed only after our own successful DRM commit. */
static inline void jn_committed(struct jn_recovery *s, enum jn_fault reason,
				u32 generation, u64 now)
{
	static const unsigned int retry_ms[] = { 2000, 5000, 10000 };

	s->generation = generation;
	s->rebuilt = true;
	s->history[0] = s->history[1];
	s->history[1] = s->history[2];
	s->history[2] = now;
	s->cooldown = now + 1050;
	s->next_sample = now + 300;
	if (reason == JN_ZERO) {
		s->zero_due = now + retry_ms[s->zero_tries];
		if (s->zero_tries < 2)
			s->zero_tries++;
	}
	if (reason == JN_RX && ++s->rx_tries >= 2)
		s->rx_due = now + 10000;
	/* A final rebuild does not grant a new budget for its own side
	 * effects. Allow the initial rebuild plus two cooldown follow-ups.
	 * Clear the budget only after a healthy, quiet re-arm.
	 */
	if (reason != JN_FINAL && s->feedback < 3)
		s->feedback++;
	s->followup = s->armed && reason != JN_ZERO && reason != JN_FINAL;
	s->armed = false;
	s->good = 0;
	s->zeros = 0;
	s->latched_count = false;
	s->suspect = JN_OK;
	s->pending = JN_OK;
	if (reason == JN_FINAL)
		s->quiet_ms = 0;
	s->quiet_until = now + s->quiet_ms;
}

#endif
