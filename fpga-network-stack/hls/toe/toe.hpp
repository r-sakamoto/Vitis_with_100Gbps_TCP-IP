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
#ifndef TOE_HPP_INCLUDED
#define TOE_HPP_INCLUDED

#include "../axi_utils.hpp"
#include "../interfaces.hpp"

const uint16_t TCP_PROTOCOL = 0x06;

/*
 * Multiple local interfaces (IP addresses) on one TOE core.
 *
 * The core serves NUM_INTERFACES local IP addresses with one shared set of
 * session tables: the interface ID is part of the session lookup key, all
 * other state is per session as before. Session IDs are shared by all
 * interfaces (one ID space of MAX_SESSIONS).
 *
 * Towards the application the interface ID travels in the upper IF_ID_BITS
 * of every 16 bit session ID field:
 *     sessionID[15:14] = interface ID, sessionID[13:0] = session
 *  - outputs (notification, rxDataRspMeta, openConnRsp, txSpace): set by the core to
 *    the interface the session belongs to
 *  - inputs (rxDataReq, txDataReqMeta, closeConnReq): may carry it, the core
 *    only uses sessionID[13:0]; txDataRsp echoes the session ID as given
 *  - openConnReq selects the local interface with its own ifId field
 *  - listenPortReq carries the interface to listen on in its ifId field: a
 *    port is opened (and closed) for each interface on its own
 * A core that only uses interface 0 behaves exactly like the single IP core.
 */
#ifndef IF_ID_BITS
#define IF_ID_BITS 2
#define NUM_INTERFACES (1 << IF_ID_BITS)
#endif
#define SESSION_ID_BITS (16 - IF_ID_BITS)

// session part / interface part of an application session ID
inline ap_uint<16> appSessionId(ap_uint<16> id)
{
	return id(SESSION_ID_BITS-1, 0);
}
inline ap_uint<IF_ID_BITS> appInterfaceId(ap_uint<16> id)
{
	return id(15, SESSION_ID_BITS);
}
inline ap_uint<16> appSessionHandle(ap_uint<16> id, ap_uint<IF_ID_BITS> ifId)
{
	ap_uint<16> handle = id;
	handle(15, SESSION_ID_BITS) = ifId;
	return handle;
}

// Forward declarations.
struct rtlSessionUpdateRequest;
struct rtlSessionUpdateReply;
struct rtlSessionLookupReply;
struct rtlSessionLookupRequest;

struct ipTuple
{
	ap_uint<32>	ip_address;
	ap_uint<16>	ip_port;
	ap_uint<IF_ID_BITS>	ifId; //local interface the connection is opened from
};

// Request to listen on a port of one local interface.
// port[15] set: stop listening on port[14:0] of that interface.
struct listenRequest
{
	ap_uint<16>	port;
	ap_uint<IF_ID_BITS>	ifId;
	listenRequest()
		:port(0), ifId(0) {}
	listenRequest(ap_uint<16> port, ap_uint<IF_ID_BITS> ifId = 0)
		:port(port), ifId(ifId) {}
};

struct mmCmd
{
	ap_uint<23>	bbt;
	ap_uint<1>	type;
	ap_uint<6>	dsa;
	ap_uint<1>	eof;
	ap_uint<1>	drr;
	ap_uint<32>	saddr;
	ap_uint<4>	tag;
	ap_uint<4>	rsvd;
	mmCmd()
		:bbt(0), type(0), dsa(0), eof(0), drr(0), saddr(0), tag(0), rsvd(0) {}
	mmCmd(ap_uint<32> addr, ap_uint<16> len)
		:bbt(len), type(1), dsa(0), eof(1), drr(1), saddr(addr), tag(0), rsvd(0) {}
	/*mm_cmd(ap_uint<32> addr, ap_uint<16> len, ap_uint<1> last)
		:bbt(len), type(1), dsa(0), eof(last), drr(1), saddr(addr), tag(0), rsvd(0) {}*/
	/*mm_cmd(ap_uint<32> addr, ap_uint<16> len, ap_uint<4> dsa)
			:bbt(len), type(1), dsa(dsa), eof(1), drr(1), saddr(addr), tag(0), rsvd(0) {}*/
};

struct mmStatus
{
	ap_uint<4>	tag;
	ap_uint<1>	interr;
	ap_uint<1>	decerr;
	ap_uint<1>	slverr;
	ap_uint<1>	okay;
};

//TODO is this required??
struct mm_ibtt_status
{
	ap_uint<4>	tag;
	ap_uint<1>	interr;
	ap_uint<1>	decerr;
	ap_uint<1>	slverr;
	ap_uint<1>	okay;
	ap_uint<22>	brc_vd;
	ap_uint<1>	eop;
};

struct openStatus
{
	ap_uint<16>	sessionID;
	ap_uint<8>	success;
	ap_uint<32> ip;
	ap_uint<16> port;
	openStatus()
		:sessionID(0), success(0), ip(0), port(0) {}
	openStatus(ap_uint<16> id, ap_uint<8> success)
		:sessionID(id), success(success), ip(0), port(0) {}
	openStatus(ap_uint<16> id, ap_uint<8> success, ap_uint<32> ip, ap_uint<16> port)
		:sessionID(id), success(success), ip(ip), port(port) {}
};

struct appNotification
{
	ap_uint<16>			sessionID;
	ap_uint<16>			length;
	ap_uint<32>			ipAddress;
	ap_uint<16>			dstPort;
	bool				closed;
	appNotification()
		:sessionID(0), length(0), ipAddress(0), dstPort(0), closed(false) {}
	appNotification(ap_uint<16> id, ap_uint<16> len, ap_uint<32> addr, ap_uint<16> port)
				:sessionID(id), length(len), ipAddress(addr), dstPort(port), closed(false) {}
	appNotification(ap_uint<16> id, bool closed)
				:sessionID(id), length(0), ipAddress(0),  dstPort(0), closed(closed) {}
	appNotification(ap_uint<16> id, ap_uint<32> addr, ap_uint<16> port, bool closed)
				:sessionID(id), length(0), ipAddress(addr),  dstPort(port), closed(closed) {}
	appNotification(ap_uint<16> id, ap_uint<16> len, ap_uint<32> addr, ap_uint<16> port, bool closed)
			:sessionID(id), length(len), ipAddress(addr), dstPort(port), closed(closed) {}
};


struct appReadRequest
{
	ap_uint<16> sessionID;
	//ap_uint<16> address;
	ap_uint<16> length;
	appReadRequest()
		:sessionID(0), length(0) {}
	appReadRequest(ap_uint<16> id, ap_uint<16> len)
			:sessionID(id), length(len) {}
};

struct appTxMeta
{
	ap_uint<16> sessionID;
	ap_uint<16> length;
	appTxMeta()
		:sessionID(0), length(0) {}
	appTxMeta(ap_uint<16> id, ap_uint<16> len)
		:sessionID(id), length(len) {}
};

struct appTxRsp
{
	ap_uint<16>	sessionID;
	ap_uint<16> length;
	ap_uint<30> remaining_space;
	ap_uint<2>	error;
	appTxRsp()
		:sessionID(0), length(0), remaining_space(0), error(0) {}
	appTxRsp(ap_uint<16> id, ap_uint<16> len, ap_uint<30> rem_space, ap_uint<2> err)
		:sessionID(id), length(len), remaining_space(rem_space), error(err) {}
};

/* Send space of a session, for application-side credits. Given whenever the
 * TX application table takes an ACK update from tx_sar_table: when the connection is set up
 * (init = 1: ackd is then the first byte position the application writes) and for every ACK
 * the rx engine processes (ackd = first unacknowledged byte, window = min(congestion window,
 * peer window); TCP_NODELAY refuses a write beyond ackd + window). Positions are TX buffer
 * positions modulo 2^WINDOW_BITS, the buffer allows ackd + BUFFER_SIZE - 1. Lossy: a
 * notification is dropped when the application does not take it; each one is complete. */
struct appTxSpace
{
	ap_uint<16>	sessionID;
	ap_uint<32>	ackd;
	ap_uint<32>	window;
	ap_uint<1>	init;
	appTxSpace()
		:sessionID(0), ackd(0), window(0), init(0) {}
	appTxSpace(ap_uint<16> id, ap_uint<32> ackd, ap_uint<32> win, ap_uint<1> init)
		:sessionID(id), ackd(ackd), window(win), init(init) {}
};


template <int WIDTH>
void toe(	// Data & Memory Interface
			hls::stream<net_axis<WIDTH> >&						ipRxData,
			hls::stream<mmStatus>&						rxBufferWriteStatus,
			hls::stream<mmStatus>&						txBufferWriteStatus,
			hls::stream<net_axis<WIDTH> >&						rxBufferReadData,
			hls::stream<net_axis<WIDTH> >&						txBufferReadData,
			hls::stream<net_axis<WIDTH> >&						ipTxData,
			hls::stream<mmCmd>&							rxBufferWriteCmd,
			hls::stream<mmCmd>&							rxBufferReadCmd,
			hls::stream<mmCmd>&							txBufferWriteCmd,
			hls::stream<mmCmd>&							txBufferReadCmd,
			hls::stream<net_axis<WIDTH> >&						rxBufferWriteData,
			hls::stream<net_axis<WIDTH> >&						txBufferWriteData,
			// SmartCam Interface
			hls::stream<rtlSessionLookupReply>&			sessionLookup_rsp,
			hls::stream<rtlSessionUpdateReply>&			sessionUpdate_rsp,
			//hls::stream<ap_uint<14> >&					readFinSessionId,
			hls::stream<rtlSessionLookupRequest>&		sessionLookup_req,
			hls::stream<rtlSessionUpdateRequest>&		sessionUpdate_req,
			//hls::stream<rtlSessionUpdateRequest>&		sessionInsert_req,
			//hls::stream<rtlSessionUpdateRequest>&		sessionDelete_req,
			//hls::stream<ap_uint<14> >&					writeNewSessionId,
			// Application Interface
			hls::stream<listenRequest>&					listenPortReq,
			// This is disabled for the time being, due to complexity concerns
			//hls::stream<ap_uint<16> >&					appClosePortIn,
			hls::stream<appReadRequest>&					rxDataReq,
			hls::stream<ipTuple>&						openConnReq,
			hls::stream<ap_uint<16> >&					closeConnReq,
			hls::stream<appTxMeta>&						txDataReqMeta,
			hls::stream<net_axis<WIDTH> >&						txDataReq,

			hls::stream<bool>&							listenPortRsp,
			hls::stream<appNotification>&				notification,
			hls::stream<ap_uint<16> >&					rxDataRspMeta,
			hls::stream<net_axis<WIDTH> >&						rxDataRsp,
			hls::stream<openStatus>&						openConnRsp,
			hls::stream<appTxRsp>&						txDataRsp,
			hls::stream<appTxSpace>&					txSpace,
			//IP Address Input
			ap_uint<32*NUM_INTERFACES>				myIpAddress,
			//statistic
			ap_uint<16>&							regSessionCount);


#endif
