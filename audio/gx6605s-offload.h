/* SPDX-License-Identifier: GPL-2.0 */
/*
 * NationalChip GX6605S: the audio decoder's output played by the I2S block
 * straight from the decoder's PCM ring (compress offload). Provided by
 * gx6605s-i2s, used by gx6605s-adec.
 *
 * The ring is planar: channel 0 at ring + offset, channel 1 at ring +
 * stride + offset, one 32-bit big-endian word per sample. Frames are
 * queued by offset and length; while none is queued (underrun, pause) the
 * I2S plays a short zeroed area instead, so the HDMI link keeps its clock.
 * Opening the offload path takes the card's PCM device (it is busy while
 * offload plays): its hw_params set the I2S clocks and the HDMI audio.
 */
#ifndef _GX6605S_OFFLOAD_H
#define _GX6605S_OFFLOAD_H

#include <linux/types.h>

struct gxi_offload_cfg {
	unsigned int rate;		/* Hz */
	dma_addr_t ring;
	u32 stride;			/* bytes from channel 0 to channel 1 */
	u32 bits;			/* sample field: 0x0c s16 in a word, 0x03 Q31 */
	u32 silence;			/* offset of >= silence_words zeroed words */
	u32 silence_words;
	/* interrupt context: the oldest queued frame has been played */
	void (*played)(void *data);
	void *data;
};

int gxi_offload_start(const struct gxi_offload_cfg *cfg);
void gxi_offload_stop(void);
/* queue a frame (offsets as above); -ENOSPC when the queue is full */
int gxi_offload_queue(u32 offset, u32 words);
void gxi_offload_pause(bool pause);
/* frames (samples per channel) played since start, the playing one included */
u64 gxi_offload_played(void);

#endif
