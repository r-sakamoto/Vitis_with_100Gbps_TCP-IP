/*
 * Copyright (c) 2019, Systems Group, ETH Zurich
 * Copyright (c) 2016, Xilinx, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software
 * without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include "../toe.hpp"
#include "../toe_internals.hpp"

using namespace hls;

/** @ingroup tx_engine
 *
 */
struct tx_engine_meta //same as rxEngine
{
	ap_uint<32> seqNumb;
	ap_uint<32> ackNumb;
	ap_uint<16> window_size;
#if (WINDOW_SCALE)
	ap_uint<4>	win_shift = 0;
#endif
	ap_uint<16> length;
	ap_uint<1>	ack;
	ap_uint<1>	rst;
	ap_uint<1>	syn;
	ap_uint<1>	fin;
	// SACK (RFC 2018): on a SYN this flag requests the SACK-Permitted option;
	// on a pure ACK it appends one SACK block [sackStart, sackEnd)
	ap_uint<1>	sack;
	ap_uint<32>	sackStart;
	ap_uint<32>	sackEnd;
	//second SACK block (RFC 2018 multi-block, only valid with sack==1)
	ap_uint<1>	sack2;
	ap_uint<32>	sackStart2;
	ap_uint<32>	sackEnd2;
	// RFC 7323 timestamps: on a SYN this flag offers the option; on any other
	// segment it appends NOP NOP TS(10B) with TSval=local clock, TSecr below
	ap_uint<1>	ts;
	ap_uint<32>	tsEcr;
	// ECN (RFC 3168) header flags
	ap_uint<1>	ece;
	ap_uint<1>	cwr;
	// PSH: set on the last segment of an app write / when the unsent data drains
	ap_uint<1>	psh;
	tx_engine_meta() : length(0), sack(0), sack2(0), ts(0), ece(0), cwr(0), psh(0), seqNumb(0), ackNumb(0), window_size(0), ack(0), rst(0), syn(0), fin(0), sackStart(0), sackEnd(0), sackStart2(0), sackEnd2(0), tsEcr(0) {}
	tx_engine_meta(ap_uint<1> ack, ap_uint<1> rst, ap_uint<1> syn, ap_uint<1> fin)
			:seqNumb(0), ackNumb(0), window_size(0), length(0), ack(ack), rst(rst), syn(syn), fin(fin), sack(0), sack2(0), ts(0), ece(0), cwr(0), psh(0), sackStart(0), sackEnd(0), sackStart2(0), sackEnd2(0), tsEcr(0) {}
	tx_engine_meta(ap_uint<32> seqNumb, ap_uint<32> ackNumb, ap_uint<1> ack, ap_uint<1> rst, ap_uint<1> syn, ap_uint<1> fin)
			:seqNumb(seqNumb), ackNumb(ackNumb), window_size(0), length(0), ack(ack), rst(rst), syn(syn), fin(fin), sack(0), sack2(0), ts(0), ece(0), cwr(0), psh(0), sackStart(0), sackEnd(0), sackStart2(0), sackEnd2(0), tsEcr(0) {}
};

/** @ingroup tx_engine
 *
 */
struct twoTuple
{
	ap_uint<32> srcIp;
	ap_uint<32> dstIp;
	twoTuple()
		:srcIp(0), dstIp(0) {}
	twoTuple(ap_uint<32> srcIp, ap_uint<32> dstIp)
				:srcIp(srcIp), dstIp(dstIp) {}
};

/** @defgroup tx_engine TX Engine
 *  @ingroup tcp_module
 *  @image html tx_engine.png
 *  Explain the TX Engine
 *  The @ref tx_engine contains a state machine with a state for each Event Type.
 *  It then loads and generates the necessary metadata to construct the packet. If the packet
 *  contains any payload the data is retrieved from the Memory and put into the packet. The
 *  complete packet is then streamed out of the @ref tx_engine.
 */
template <int WIDTH>
void tx_engine(	stream<extendedEvent>&			eventEng2txEng_event,
				stream<rxSarReply>&				rxSar2txEng_upd_rsp,
				stream<txTxSarReply>&			txSar2txEng_upd_rsp,
				stream<net_axis<WIDTH> >&			txBufferReadData,
#if (TCP_NODELAY)
				stream<net_axis<WIDTH> >&			txApp2txEng_data_stream,
				stream<ap_uint<16> >&			txApp2txEng_wrDone, // NetRV patch 0003
#endif
				stream<fourTuple>&				sLookup2txEng_rev_rsp,
				stream<ap_uint<17> >&			txEng2rxSar_upd_req,
				stream<txTxSarQuery>&			txEng2txSar_upd_req,
				stream<txRetransmitTimerSet>&	txEng2timer_setRetransmitTimer,
				stream<ap_uint<16> >&			txEng2timer_setProbeTimer,
				stream<mmCmd>&					txBufferReadCmd,
				stream<ap_uint<16> >&			txEng2sLookup_rev_req,
				stream<net_axis<WIDTH> >&			ipTxData,
				stream<ap_uint<1> >&			readCountFifo,
				stream<rttEvent>&				txEng2rtt_event);
