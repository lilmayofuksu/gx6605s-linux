/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * GX6605S audio decoder (OR1200 MCU + vendor codec firmware): /dev/gxadec.
 *
 * write() takes an audio elementary stream: MPEG audio (MP1/MP2/MP3,
 * MPEG-1/2/2.5) by default, AC-3, E-AC-3 or AAC after GXADEC_SET_CODEC;
 * read() returns the decoded PCM as interleaved signed 16-bit native-endian
 * stereo (mono comes out as two identical channels, multichannel streams are
 * downmixed by the firmware, Lo/Ro). A read stops short where the sample
 * rate changes, so GXADEC_GET_INFO before each read always describes the
 * samples that read returns.
 *
 * Timing: GXADEC_GET_INFO also describes the decoded frame the next read()
 * starts in ("head" frame): where it started in the input (head_pos, in
 * bytes written since open/reset/codec change), its PCM size and how much of
 * it was read already. Reading at most head_len - head_off bytes at a time
 * keeps every read inside one frame, so a player can give each frame the
 * PTS of the PES packet it started in.
 */
#ifndef _UAPI_GX6605S_ADEC_H
#define _UAPI_GX6605S_ADEC_H

#include <linux/ioctl.h>
#include <linux/types.h>

enum gxadec_state {
	GXADEC_IDLE,		/* waiting for input */
	GXADEC_DECODING,
	GXADEC_NEED_DATA,	/* in the middle of a frame, needs more input */
	GXADEC_DONE,		/* EOS drained: read() returns 0 when empty */
	GXADEC_FAILED,		/* MCU timeout: GXADEC_RESET to recover */
};

enum gxadec_codec {
	GXADEC_CODEC_MPEG,	/* MPEG-1/2/2.5 audio layer I/II/III (the default) */
	GXADEC_CODEC_AC3,	/* Dolby Digital (AC-3) */
	GXADEC_CODEC_AAC_ADTS,	/* MPEG-2/4 AAC in ADTS frames */
	GXADEC_CODEC_AAC_LATM,	/* MPEG-4 AAC in LOAS/LATM (DVB) */
	GXADEC_CODEC_EAC3,	/* Dolby Digital Plus (E-AC-3), independent substream 0 */
};

struct gxadec_info {
	__u32 rate;		/* Hz of the next PCM read() returns (0: none yet) */
	__u32 channels;		/* channels of the next PCM read() returns */
	__u32 bitrate;		/* of the last decoded frame, bit/s */
	__u32 frames;		/* frames decoded since open/reset */
	__u32 errors;		/* frames the firmware reported as bad */
	__u32 es_level;		/* input bytes queued, not decoded yet */
	__u32 pcm_level;	/* bytes ready for read() */
	__u32 state;		/* enum gxadec_state */
	__u64 es_total;		/* input bytes consumed by the decoder */
	__u64 pcm_total;	/* bytes returned by read() */
	__u32 codec;		/* enum gxadec_codec */
	__u32 head_off;		/* bytes of the head frame already read */
	__u64 head_pos;		/* input offset where the head frame starts (if none: where the next one will) */
	__u32 head_len;		/* bytes of PCM of the head frame (0: none decoded yet) */
	__u32 reserved;
};

/*
 * The same decoders as an ALSA compress-offload device (card "GX6605S
 * Offload", playback to HDMI): SND_AUDIOCODEC_MP3 (any MPEG audio layer),
 * SND_AUDIOCODEC_AAC (format MP4ADTS, MP4LATM or MP4LOAS), and
 * SND_AUDIOCODEC_BESPOKE with snd_codec.profile:
 */
#define GXADEC_BESPOKE_AC3	1
#define GXADEC_BESPOKE_EAC3	2

#define GXADEC_IOC_MAGIC	'G'
#define GXADEC_GET_INFO		_IOR(GXADEC_IOC_MAGIC, 1, struct gxadec_info)
/* no more input: decode what is queued, then read() returns 0 */
#define GXADEC_EOS		_IO(GXADEC_IOC_MAGIC, 2)
/* drop all queued input and output, restart the decoder (seek, channel change) */
#define GXADEC_RESET		_IO(GXADEC_IOC_MAGIC, 3)
/* switch codec (enum gxadec_codec, by value): loads its firmware, drops queued data */
#define GXADEC_SET_CODEC	_IO(GXADEC_IOC_MAGIC, 4)

#endif
