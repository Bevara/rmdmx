/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / RealMedia demultiplexer filter.
 *
 *  RealMedia (.rm, .ra, .rma) is a chunk file: ".RMF", then PROP (file
 *  properties), MDPR (one per stream), CONT (title, author...), DATA (the
 *  packets) and INDX. Each chunk starts with a four-character id, a 32-bit
 *  size and a 16-bit version, all big-endian. An audio MDPR carries a
 *  RealAudio stream header (".ra" 0xFD, version 4 or 5) that names the codec
 *  with a fourcc; a DATA packet is a 12-byte header (13 in version 1) with
 *  its stream number and a timestamp in milliseconds, then the payload.
 *
 *  A demultiplexer, not a decoder: it finds the first RealAudio stream whose
 *  codec has a decoder in this player and emits it on one pid, leaving the
 *  decoding to the chain link that claims the codec. Only "dnet" is handled
 *  today: AC-3 with every pair of bytes swapped, which RealAudio used for its
 *  5.1 and high bit rate streams. The bytes are put back in order and sent
 *  unframed, so the AC-3 reframer of liba52 cuts the frames and a52dec
 *  decodes them. Cook, ATRAC3 ("atrc"), Sipro, RealAudio AAC ("raac",
 *  "racp") and the 14.4/28.8 speech codecs are recognised and refused with a
 *  message, as are video streams. Those codecs also interleave their frames
 *  across packets ("Int4", "genr", "sipr"); "dnet" streams do not ("Int0").
 *
 *  Packets are dispatched as they are read, not all at once, so that a long
 *  file is not pushed into the pid buffer in one call.
 */

#include <gpac/filters.h>
#include <gpac/constants.h>
#include <string.h>

#define RM_CHUNK_HEADER   10  /* id, size, version */
#define RM_DATA_HEADER    18  /* + packet count, next DATA header */
#define RM_FOURCC(a, b, c, d) (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))

typedef struct
{
	GF_FilterPid *ipid, *opid;
	Bool hdr_done;
	u32 pos, data_end;
	u32 stream;         /* stream number of the audio stream emitted */
	u32 rate, channels;
	u32 duration_ms, bitrate;
} GF_RMDMXCtx;

static u32 rm_rd32(const u8 *p) { return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | p[3]; }
static u32 rm_rd16(const u8 *p) { return ((u32)p[0] << 8) | p[1]; }

typedef struct
{
	u32 fourcc;
	u32 rate, channels;
} RMAudioInfo;

/* Reads a RealAudio stream header, the type-specific data of an audio MDPR.
 * Version 3 is the old 14.4 kbit/s header, whose codec is always "lpcJ". */
static Bool rm_read_ra_header(const u8 *p, u32 size, RMAudioInfo *info)
{
	u32 version, off;
	memset(info, 0, sizeof(*info));
	if ((size < 6) || memcmp(p, ".ra\xfd", 4))
		return GF_FALSE;
	version = rm_rd16(p + 4);
	if (version == 3)
	{
		info->fourcc = RM_FOURCC('l', 'p', 'c', 'J');
		info->rate = 8000;
		info->channels = 1;
		return GF_TRUE;
	}
	if ((version != 4) && (version != 5))
		return GF_FALSE;
	/* 6: unused, ".ra4"/".ra5", data size, version, header size, flavor,
	 * coded frame size, three unknown words, sub-packet height, frame size,
	 * sub-packet size, unknown; version 5 adds six bytes */
	off = 6 + 2 + 4 + 4 + 2 + 4 + 2 + 4 + 12 + 2 + 2 + 2 + 2;
	if (version == 5)
		off += 6;
	if (off + 8 > size)
		return GF_FALSE;
	info->rate = rm_rd16(p + off);
	/* then an unknown word and the sample size */
	info->channels = rm_rd16(p + off + 6);
	off += 8;
	if (version == 5)
	{
		/* interleaver id, then the fourcc, four bytes each */
		if (off + 8 > size)
			return GF_FALSE;
		info->fourcc = rm_rd32(p + off + 4);
	}
	else
	{
		/* interleaver id, then the fourcc, each as a byte-length string */
		u32 len;
		if (off + 1 > size)
			return GF_FALSE;
		len = p[off];
		off += 1 + len;
		if ((off + 1 > size) || (p[off] != 4) || (off + 5 > size))
			return GF_FALSE;
		info->fourcc = rm_rd32(p + off + 1);
	}
	return GF_TRUE;
}

static const char *rm_codec_name(u32 fourcc)
{
	switch (fourcc)
	{
	case RM_FOURCC('c', 'o', 'o', 'k'): return "Cook (RealAudio G2/8)";
	case RM_FOURCC('a', 't', 'r', 'c'): return "ATRAC3";
	case RM_FOURCC('s', 'i', 'p', 'r'): return "Sipro (RealAudio voice)";
	case RM_FOURCC('r', 'a', 'a', 'c'):
	case RM_FOURCC('r', 'a', 'c', 'p'): return "RealAudio AAC";
	case RM_FOURCC('2', '8', '_', '8'): return "RealAudio 28.8";
	case RM_FOURCC('l', 'p', 'c', 'J'): return "RealAudio 14.4";
	case RM_FOURCC('r', 'a', 'l', 'f'): return "RealAudio Lossless";
	default: return "an unknown codec";
	}
}

/* Walks the header chunks up to DATA: picks the stream, positions pos on the
 * first packet. */
static GF_Err rm_read_header(GF_RMDMXCtx *ctx, const u8 *data, u32 size)
{
	u32 pos, found = 0;
	if ((size < 18) || memcmp(data, ".RMF", 4))
	{
		GF_LOG(GF_LOG_ERROR, GF_LOG_CONTAINER, ("[RMDmx] Not a RealMedia file\n"));
		return GF_NON_COMPLIANT_BITSTREAM;
	}
	pos = rm_rd32(data + 4);
	while (pos + RM_CHUNK_HEADER <= size)
	{
		const u8 *c = data + pos;
		u32 csize = rm_rd32(c + 4);
		if (!memcmp(c, "MDPR", 4) && (csize >= 46) && (pos + csize <= size))
		{
			/* stream number, bit rates, packet sizes, start time, preroll,
			 * duration, then description, mime type and type-specific data */
			u32 off = RM_CHUNK_HEADER, stream, avg_br, dur, ts_len;
			RMAudioInfo info;
			stream = rm_rd16(c + off);
			avg_br = rm_rd32(c + off + 6);
			dur = rm_rd32(c + off + 26);
			off += 30;
			off += 1 + c[off];            /* description */
			if (off >= csize) goto next;
			off += 1 + c[off];            /* mime type */
			if (off + 4 > csize) goto next;
			ts_len = rm_rd32(c + off);
			off += 4;
			if (off + ts_len > csize) goto next;
			if (!rm_read_ra_header(c + off, ts_len, &info))
				goto next;
			if (found)
				goto next;
			if (info.fourcc != RM_FOURCC('d', 'n', 'e', 't'))
			{
				GF_LOG(GF_LOG_WARNING, GF_LOG_CONTAINER, ("[RMDmx] Audio stream %u is %s, which this player does not decode: skipped\n", stream, rm_codec_name(info.fourcc)));
				goto next;
			}
			if (!info.rate || !info.channels)
				goto next;
			ctx->stream = stream;
			ctx->rate = info.rate;
			ctx->channels = info.channels;
			ctx->duration_ms = dur;
			ctx->bitrate = avg_br;
			found = 1;
		}
		else if (!memcmp(c, "DATA", 4))
		{
			if (!found)
			{
				GF_LOG(GF_LOG_ERROR, GF_LOG_CONTAINER, ("[RMDmx] No audio stream with a codec this player decodes\n"));
				return GF_NOT_SUPPORTED;
			}
			ctx->pos = pos + RM_DATA_HEADER;
			ctx->data_end = (csize >= RM_DATA_HEADER) && (pos + csize <= size) ? pos + csize : size;
			return GF_OK;
		}
next:
		if (csize < RM_CHUNK_HEADER)
			break;
		pos += csize;
	}
	GF_LOG(GF_LOG_ERROR, GF_LOG_CONTAINER, ("[RMDmx] No DATA chunk\n"));
	return GF_NON_COMPLIANT_BITSTREAM;
}

static void rm_create_pid(GF_Filter *filter, GF_RMDMXCtx *ctx)
{
	ctx->opid = gf_filter_pid_new(filter);
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_AUDIO));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CODECID, &PROP_UINT(GF_CODECID_AC3));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_UNFRAMED, &PROP_BOOL(GF_TRUE));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_TIMESCALE, &PROP_UINT(1000));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_SAMPLE_RATE, &PROP_UINT(ctx->rate));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_NUM_CHANNELS, &PROP_UINT(ctx->channels));
	if (ctx->bitrate)
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_BITRATE, &PROP_UINT(ctx->bitrate));
	if (ctx->duration_ms)
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_DURATION, &PROP_FRAC64_INT(ctx->duration_ms, 1000));
}

/* Sends one payload, its bytes swapped back in pairs (an odd last byte, which
 * an AC-3 frame never has, is kept as is). */
static void rm_send(GF_RMDMXCtx *ctx, const u8 *p, u32 len, u32 ts)
{
	u8 *out;
	u32 i;
	GF_FilterPacket *pck = gf_filter_pck_new_alloc(ctx->opid, len, &out);
	if (!pck)
		return;
	for (i = 0; i + 1 < len; i += 2)
	{
		out[i] = p[i + 1];
		out[i + 1] = p[i];
	}
	if (len & 1)
		out[len - 1] = p[len - 1];
	gf_filter_pck_set_cts(pck, ts);
	gf_filter_pck_set_sap(pck, GF_FILTER_SAP_1);
	gf_filter_pck_send(pck);
}

static GF_Err rmdmx_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_RMDMXCtx *ctx = gf_filter_get_udta(filter);
	if (is_remove)
	{
		if (ctx->opid)
			gf_filter_pid_remove(ctx->opid);
		ctx->opid = NULL;
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;
	ctx->ipid = pid;
	gf_filter_pid_set_framing_mode(pid, GF_TRUE);
	/* The output pid is created once the header has named the codec. */
	return GF_OK;
}

static GF_Err rmdmx_process(GF_Filter *filter)
{
	GF_RMDMXCtx *ctx = gf_filter_get_udta(filter);
	GF_FilterPacket *pck;
	const u8 *data;
	u32 size;

	if (!ctx->ipid)
		return GF_OK;
	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck)
	{
		if (gf_filter_pid_is_eos(ctx->ipid))
		{
			if (ctx->opid)
				gf_filter_pid_set_eos(ctx->opid);
			return GF_EOS;
		}
		return GF_OK;
	}
	data = gf_filter_pck_get_data(pck, &size);
	if (!data)
	{
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_IO_ERR;
	}

	if (!ctx->hdr_done)
	{
		GF_Err e = rm_read_header(ctx, data, size);
		if (e)
		{
			gf_filter_pid_drop_packet(ctx->ipid);
			return e;
		}
		rm_create_pid(filter, ctx);
		ctx->hdr_done = GF_TRUE;
	}

	while (ctx->pos + 12 <= ctx->data_end)
	{
		const u8 *p = data + ctx->pos;
		u32 version = rm_rd16(p);
		u32 len = rm_rd16(p + 2);
		u32 stream = rm_rd16(p + 4);
		u32 ts = rm_rd32(p + 6);
		u32 hlen = version ? 13 : 12;

		if ((version > 1) || (len < hlen) || (ctx->pos + len > ctx->data_end))
			break;
		if (gf_filter_pid_would_block(ctx->opid))
			return GF_OK;
		if (stream == ctx->stream)
			rm_send(ctx, p + hlen, len - hlen, ts);
		ctx->pos += len;
	}

	gf_filter_pid_drop_packet(ctx->ipid);
	gf_filter_pid_set_eos(ctx->opid);
	return GF_EOS;
}

static const char *rmdmx_probe_data(const u8 *data, u32 size, GF_FilterProbeScore *score)
{
	if ((size >= 4) && !memcmp(data, ".RMF", 4))
	{
		*score = GF_FPROBE_SUPPORTED;
		return "application/vnd.rn-realmedia";
	}
	return NULL;
}

static const GF_FilterCapability RMDMXCaps[] = {
	CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
	CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_FILE_EXT, "ra|rm|rma"),
	CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_MIME, "audio/x-pn-realaudio|audio/vnd.rn-realaudio|application/vnd.rn-realmedia"),
	CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_AUDIO),
	CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_CODECID, GF_CODECID_AC3),
	/* declared, so that the resolver plans the path through the reframer */
	CAP_BOOL(GF_CAPS_OUTPUT, GF_PROP_PID_UNFRAMED, GF_TRUE),
};

GF_FilterRegister RMDMXRegister = {
	.name = "rmdmx",
	GF_FS_SET_DESCRIPTION("RealMedia demultiplexer")
	GF_FS_SET_HELP("This filter demultiplexes the audio of RealMedia files (.ra, .rm, .rma). RealAudio's AC-3 (\"dnet\") is emitted as AC-3 for liba52; Cook, ATRAC3, Sipro, RealAudio AAC and the 14.4/28.8 speech codecs have no decoder here and are skipped with a message.")
	.private_size = sizeof(GF_RMDMXCtx),
	SETCAPS(RMDMXCaps),
	.configure_pid = rmdmx_configure_pid,
	.process = rmdmx_process,
	.probe_data = rmdmx_probe_data,
	.hint_class_type = GF_FS_CLASS_DEMULTIPLEXER
};

const GF_FilterRegister * EMSCRIPTEN_KEEPALIVE rmdmx_register(GF_FilterSession *session)
{
	return &RMDMXRegister;
}

#include "filter_register.h"
__attribute__((constructor))
void register_rmdmx(void) {
    gf_filter_auto_register("rmdmx", rmdmx_register);
}
